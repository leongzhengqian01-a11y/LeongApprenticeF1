#include "app_main.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "telemetry.h"
#include "uart_tx.h"
#include "ema.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* LED pins */
#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1

/* Button pins */
#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1

/* Timing */
#define MOTION_PERIOD_MS  10U
#define SAFETY_PERIOD_MS  20U
#define BLINK_HALF_MS     250U
#define DEBOUNCE_MS       20U

/* Safety and motion limits */
#define OVERSPEED_LIMIT_DEG_S  100.0f
#define ARM_MAX_RATE_DPS        60.0f
#define ARM_SAFE_ANGLE           0.0f

static const float k_waypoints_deg[] = {
    0.0f, 45.0f, 80.0f, -80.0f
};

#define NUM_WAYPOINTS \
    (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static TIM_HandleTypeDef s_htim3 = { .Instance = TIM3 };

static Servo_t s_arm;
static Encoder_t s_encoder;
static Ema_t s_velocity_ema;

/* Latest encoder angle: written by TelemetryTask, read by MotionTask */
static volatile float s_encoder_angle_deg = 0.0f;

#define STALE_CMD_DELTA_DEG    10.0f
#define STALE_MOVE_DELTA_DEG    0.5f
#define STALE_TIMEOUT_MS      200U
static osThreadId_t s_motion_thread = NULL;

/* Safety event flags */
#define SAFETY_TRIP_FLAG       (1U << 0)
#define SAFETY_CLEAR_FLAG      (1U << 1)
#define SAFETY_OVERSPEED_FLAG  (1U << 2)

#define SAFETY_EVENT_MASK \
    (SAFETY_TRIP_FLAG | SAFETY_CLEAR_FLAG | SAFETY_OVERSPEED_FLAG)

/* Button debounce */
typedef struct {
    bool stable;
    bool last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(
    Debounce_t* db,
    bool initial,
    uint32_t now_ms
) {
    db->stable = initial;
    db->last_raw = initial;
    db->last_change_ms = now_ms;
}

static bool Debounce_Update(
    Debounce_t* db,
    bool raw,
    uint32_t now_ms
) {
    bool prev_stable = db->stable;

    if (raw != db->last_raw) {
        db->last_raw = raw;
        db->last_change_ms = now_ms;
    }
    else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }

    return (!prev_stable && db->stable);
}

/* MotionTask: sole owner of servo and red safety LED */
static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_tick = next_tick;
    uint32_t last_blink = next_tick;

    uint8_t step = 0U;

    bool limit_active = false;
    bool overspeed_active = false;
    bool safety_active = false;

    Debounce_t cycle_btn;
    Debounce_Init(&cycle_btn, false, next_tick);
    bool limit_seen = false;
    uint32_t limit_seen_ms = 0U;

        bool stale_active = false;
    bool mismatch = false;
    uint32_t mismatch_since_ms = 0U;
    float ref_angle_deg = 0.0f;
    float ref_cmd_deg = ARM_SAFE_ANGLE;

    for (;;) {
        uint32_t now = osKernelGetTickCount();

        float dt = (float)(now - last_tick) / 1000.0f;
        last_tick = now;

        /* Receive safety events */
                uint32_t events = osThreadFlagsWait(SAFETY_EVENT_MASK, osFlagsWaitAny, 0U);
        if ((events & osFlagsError) != 0U) {
            events = 0U;
        }

        if ((events & SAFETY_TRIP_FLAG) != 0U) {
            limit_active = true;
            step = 0U;
            Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS); /* immediate */
        }
        if ((events & SAFETY_CLEAR_FLAG) != 0U) {
            limit_active = false;
        }

        if (limit_active) {
            limit_seen = true;
            limit_seen_ms = now;
        }
        /* Ignore the fast motion caused by a limit retract for 500 ms */
        bool settling = limit_seen && ((now - limit_seen_ms) < 500U);

        if (((events & SAFETY_OVERSPEED_FLAG) != 0U) && !settling && !overspeed_active) {
            overspeed_active = true;
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE); /* ramp back */
        }

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        bool cycle_pressed = Debounce_Update(&cycle_btn, raw_cycle, now);

                if (cycle_pressed && !limit_active && events == 0U) {
            if (overspeed_active || stale_active) {
                overspeed_active = false;   /* first press only acknowledges */
                stale_active = false;
                mismatch = false;
                ref_angle_deg = s_encoder_angle_deg;
                ref_cmd_deg = prof.current;
            } else {
                step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
                Profiler_SetTarget(&prof, k_waypoints_deg[step]);
            }
        }

    

        float cmd_deg = Profiler_Update(&prof, dt);

                float angle_deg = s_encoder_angle_deg;

        if (fabsf(angle_deg - ref_angle_deg) > STALE_MOVE_DELTA_DEG) {
            ref_angle_deg = angle_deg;      /* encoder is alive */
            ref_cmd_deg = cmd_deg;
            mismatch = false;
        } else if (fabsf(cmd_deg - ref_cmd_deg) > STALE_CMD_DELTA_DEG) {
            if (!mismatch) {
                mismatch = true;
                mismatch_since_ms = now;
            } else if (!stale_active && (now - mismatch_since_ms) >= STALE_TIMEOUT_MS) {
                stale_active = true;
                step = 0U;
                Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
            }
        } else {
            mismatch = false;
        }

                safety_active = limit_active || overspeed_active || stale_active;
        if (safety_active) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        /* Only MotionTask controls the servo */
        Servo_SetAngle(&s_arm, cmd_deg);

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

/* TelemetryTask: encoder reading, EMA and overspeed detection */
static void TelemetryTask(void* arg) {
    (void)arg;

    uint8_t frame[TELEMETRY_FRAME_SIZE(3U)];
    float values[3];

    uint32_t last_tick = osKernelGetTickCount();

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float dt_s = (float)(now - last_tick) / 1000.0f;
        last_tick = now;

        if (Encoder_Update(&s_encoder, dt_s)) {
            values[0] = Encoder_GetAngleDeg(&s_encoder);
                        s_encoder_angle_deg = values[0];
            values[1] = Encoder_GetVelocityDegS(&s_encoder);

            (void)Ema_Update(&s_velocity_ema, values[1]);
            values[2] = Ema_GetOutputDegS(&s_velocity_ema);

            /* Report every cycle while too fast; MotionTask latches it */
            if (fabsf(values[2]) > OVERSPEED_LIMIT_DEG_S && s_motion_thread != NULL) {
                (void)osThreadFlagsSet(s_motion_thread, SAFETY_OVERSPEED_FLAG);
            }

            size_t frame_len = Telemetry_PackFrame(
                frame, sizeof(frame), now, values, 3U);

            if (frame_len > 0U) {
                UART_SendBytes(NULL, frame, (uint16_t)frame_len);
            }
        }

        (void)osDelay(10U);
    }
}

/* SafetyTask: limit-switch monitoring */
static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t next_tick = osKernelGetTickCount();

    Debounce_t limit_btn;
    Debounce_Init(&limit_btn, false, next_tick);

    bool limit_active = false;

    for (;;) {
        uint32_t now = osKernelGetTickCount();

        bool raw_limit =
            (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);

        (void)Debounce_Update(&limit_btn, raw_limit, now);

        if (limit_btn.stable && !limit_active) {
            limit_active = true;

            (void)osThreadFlagsSet(
                s_motion_thread,
                SAFETY_TRIP_FLAG
            );
        }
        else if (!limit_btn.stable && limit_active) {
            limit_active = false;

            (void)osThreadFlagsSet(
                s_motion_thread,
                SAFETY_CLEAR_FLAG
            );
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

/* Thread attributes */
static const osThreadAttr_t s_motion_attr = {
    .name = "MotionTask",
    .stack_size = 1024U,
    .priority = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name = "SafetyTask",
    .stack_size = 1024U,
    .priority = osPriorityAboveNormal,
};

static const osThreadAttr_t s_telemetry_attr = {
    .name = "TelemetryTask",
    .stack_size = 1024U,
    .priority = osPriorityBelowNormal,
};
/* Application initialisation */
void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);

    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    (void)Ema_Init(&s_velocity_ema, 0.2f);

    bool encoder_ok = Encoder_Init(&s_encoder, &s_htim3);

    /* Create MotionTask first so its handle is ready */
    s_motion_thread = osThreadNew(
        MotionTask,
        NULL,
        &s_motion_attr
    );

    (void)osThreadNew(
        SafetyTask,
        NULL,
        &s_safety_attr
    );

    if (encoder_ok) {
        (void)osThreadNew(
            TelemetryTask,
            NULL,
            &s_telemetry_attr
        );
    }
}