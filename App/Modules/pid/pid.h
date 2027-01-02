#ifndef PID_H
#define PID_H

/** Tunable settings. Gains must be >= 0. */
typedef struct {
    float kp;       /** effort per deg. */
    float ki;       /** effort per (deg*s). */
    float kd;       /** effort per (deg/s). */
    float out_min;  /** Lowest effort, must be < out_max. */
    float out_max;  /** Highest effort. */
    float d_alpha;  /** D smoothing, 0 < d_alpha <= 1 (1 = none). */
} PID_Config_t;

/** Runtime state. Terms are exposed for telemetry. */
typedef struct {
    float p_effort;
    float i_effort;               /** Accumulated integral, in effort. */
    float d_effort;
    float prev_measurement_deg;
    float velocity_deg_s;         /** Filtered measurement rate. */
    int   has_prev;               /** 0 until the first valid update. */
} PID_State_t;

/** Clear the state. Call before first use. NULL is ignored. */
void PID_Reset(PID_State_t *state);

/**
 * @brief Run one control step.
 */
float PID_Update(const PID_Config_t *config, PID_State_t *state,
                 float target_deg, float measurement_deg, float dt_s);

#endif 
