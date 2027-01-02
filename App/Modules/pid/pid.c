#include "pid.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

static bool config_ok(const PID_Config_t *c)
{
    return isfinite(c->kp) && isfinite(c->ki) && isfinite(c->kd) &&
           isfinite(c->out_min) && isfinite(c->out_max) &&
           c->kp >= 0.0f && c->ki >= 0.0f && c->kd >= 0.0f &&
           c->out_min < c->out_max &&
           c->d_alpha > 0.0f && c->d_alpha <= 1.0f;
}

void PID_Reset(PID_State_t *state)
{
    if (state == NULL) {
        return;
    }
    *state = (PID_State_t){0};
}

float PID_Update(const PID_Config_t *config, PID_State_t *state,
                 float target_deg, float measurement_deg, float dt_s)
{
    if (config == NULL || state == NULL || !config_ok(config) ||
        !isfinite(target_deg) || !isfinite(measurement_deg) ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return 0.0f;
    }

    float error_deg = target_deg - measurement_deg;
    float p = config->kp * error_deg;

    float velocity = 0.0f;
    if (state->has_prev) {
        float raw = (measurement_deg - state->prev_measurement_deg) / dt_s;
        velocity = state->velocity_deg_s +
                   config->d_alpha * (raw - state->velocity_deg_s);
    }
    float d = -config->kd * velocity;

    float i = state->i_effort + config->ki * error_deg * dt_s;
    float unclamped = p + i + d;

    /* Anti-windup: do not integrate further into saturation */
    if ((unclamped > config->out_max && error_deg > 0.0f) ||
        (unclamped < config->out_min && error_deg < 0.0f)) {
        i = state->i_effort;
    }
    i = clampf(i, config->out_min, config->out_max);

    float output = p + i + d;
    if (!isfinite(output)) {
        return 0.0f;
    }

    state->p_effort = p;
    state->i_effort = i;
    state->d_effort = d;
    state->velocity_deg_s = velocity;
    state->prev_measurement_deg = measurement_deg;
    state->has_prev = 1;

    return clampf(output, config->out_min, config->out_max);
}
