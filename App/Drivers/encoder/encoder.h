/* Task 2: Implement your rotary encoder driver here (overflow-safe delta, velocity, health). */
#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/** Encoder resolution in counts per revolution. */
#define ENCODER_COUNTS_PER_REV  4096.0f

/** Angular displacement per encoder count (degrees). */
#define ENCODER_DEG_PER_COUNT  (360.0f / ENCODER_COUNTS_PER_REV)

typedef struct {
    TIM_HandleTypeDef *htim;
    uint16_t previous_count;
    float angle_deg;
    float velocity_deg_s;
    bool initialized;
} Encoder_t;

/**
 * @brief Initialize encoder.
 * @return true if successful, false if input is invalid.
 */
bool Encoder_Init(Encoder_t *encoder, TIM_HandleTypeDef *htim);

/**
 * @brief Update encoder position and velocity.
 * @param dt_s Time interval in seconds (must be finite and positive).
 * @return true if successful, false if input is invalid.
 * @note Assumes movement is less than 32768 counts per update.
 */
bool Encoder_Update(Encoder_t *encoder, float dt_s);

/** Reset encoder position and velocity to zero. */
void Encoder_Reset(Encoder_t *encoder);

/** Get continuous angle in degrees. Returns 0 if invalid. */
float Encoder_GetAngleDeg(const Encoder_t *encoder);

/** Get angular velocity in degrees per second. Returns 0 if invalid. */
float Encoder_GetVelocityDegS(const Encoder_t *encoder);

#endif