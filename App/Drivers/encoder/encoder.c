/* Task 2: Implement your encoder driver here (overflow-safe delta, velocity, health). */
#include "encoder.h"
#include "qei.h"
#include <math.h>
#include <limits.h>

bool Encoder_Init(Encoder_t *encoder, TIM_HandleTypeDef *htim)
{
    if (encoder == NULL || htim == NULL || htim->Instance == NULL) {
        return false;
    }

    encoder->htim = htim;

    QEI_Init(htim);

    encoder->previous_count = QEI_GetCount(htim);
    encoder->angle_deg = 0.0f;
    encoder->velocity_deg_s = 0.0f;
    encoder->initialized = true;

    return true;
}

bool Encoder_Update(Encoder_t *encoder, float dt_s)
{
    if (encoder == NULL || !encoder->initialized ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    uint16_t current_count = QEI_GetCount(encoder->htim);

    /* Handle 16-bit counter wraparound.
     * Assumes movement is less than 32768 counts per update.
     */
    uint16_t raw_delta = (uint16_t)(
        current_count - encoder->previous_count
    );

    int32_t delta_count = (raw_delta <= INT16_MAX)
        ? (int32_t)raw_delta
        : (int32_t)raw_delta - 65536;

    float delta_angle_deg =
        (float)delta_count * ENCODER_DEG_PER_COUNT;

    encoder->angle_deg += delta_angle_deg;
    encoder->velocity_deg_s = delta_angle_deg / dt_s;

    encoder->previous_count = current_count;

    return true;
}

void Encoder_Reset(Encoder_t *encoder)
{
    if (encoder == NULL || !encoder->initialized) {
        return;
    }

    encoder->previous_count = QEI_GetCount(encoder->htim);
    encoder->angle_deg = 0.0f;
    encoder->velocity_deg_s = 0.0f;
}

float Encoder_GetAngleDeg(const Encoder_t *encoder)
{
    if (encoder == NULL || !encoder->initialized) {
        return 0.0f;
    }

    return encoder->angle_deg;
}

float Encoder_GetVelocityDegS(const Encoder_t *encoder)
{
    if (encoder == NULL || !encoder->initialized) {
        return 0.0f;
    }

    return encoder->velocity_deg_s;
}