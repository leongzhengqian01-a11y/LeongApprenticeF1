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

#include <stdbool.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS  60.0f
#define ARM_SAFE_ANGLE     0.0f

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static TIM_HandleTypeDef s_htim3 = { .Instance = TIM3 };

static Servo_t s_arm;
static Encoder_t s_encoder;
static Ema_t s_velocity_ema;
static osThreadId_t      s_motion_thread = NULL;

#define SAFETY_TRIP_FLAG   (1U << 0)
#define SAFETY_CLEAR_FLAG  (1U << 1)
#define SAFETY_EVENT_MASK  (SAFETY_TRIP_FLAG | SAFETY_CLEAR_FLAG)

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

// Returns true on rising edge (unpressed -> pressed)
static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t next_tick  = osKernelGetTickCount();
    uint32_t last_tick  = next_tick;
    uint32_t last_blink = next_tick;

    uint8_t step = 0U;
    bool safety_active = false;

    Debounce_t cycle_btn;
    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float dt = (float)(now - last_tick) / 1000.0f;
        last_tick = now;

        /* Receive safety events */
        uint32_t events = osThreadFlagsWait(
            SAFETY_EVENT_MASK,
            osFlagsWaitAny,
            0U
        );

        bool safety_event_received = false;

        if ((events & osFlagsError) == 0U) {
            safety_event_received = true;

            if ((events & SAFETY_TRIP_FLAG) != 0U) {
                safety_active = true;
                step = 0U;

                /* Reset the old target */
                Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);
            }

            if ((events & SAFETY_CLEAR_FLAG) != 0U) {
                safety_active = false;
            }
        }

        /* Green LED blinking at 2 Hz */
        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        bool raw_cycle =
            (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);

        bool cycle_pressed = Debounce_Update(&cycle_btn, raw_cycle, now);

        if (cycle_pressed && !safety_active && !safety_event_received) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            Profiler_SetTarget(&prof, k_waypoints_deg[step]);
        }

        float cmd_deg = Profiler_Update(&prof, dt);

        /* Only MotionTask controls the servo */
        Servo_SetAngle(&s_arm, cmd_deg);

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

/*Reads encoder data and sends it to plotjuggler*/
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
            values[1] = Encoder_GetVelocityDegS(&s_encoder);
            
            (void)Ema_Update(&s_velocity_ema, 
                values[1]);
                values[2] = Ema_GetOutputDegS(&s_velocity_ema);

            size_t frame_len = Telemetry_PackFrame(
                frame,
                sizeof(frame),
                now,
                values,
                3U
            );

            if (frame_len > 0U) {
                UART_SendBytes(NULL, frame, (uint16_t)frame_len);
            }
        }

        (void)osDelay(10U);
    }
}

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

            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

            (void)osThreadFlagsSet(
                s_motion_thread,
                SAFETY_TRIP_FLAG
            );
        }
        else if (!limit_btn.stable && limit_active) {
            limit_active = false;

            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

            (void)osThreadFlagsSet(
                s_motion_thread,
                SAFETY_CLEAR_FLAG
            );
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

static const osThreadAttr_t s_telemetry_attr = {
    .name       = "TelemetryTask",
    .stack_size = 1024U,
    .priority   = osPriorityBelowNormal,
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);

    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    (void)Ema_Init(&s_velocity_ema, 0.2f);
    bool encoder_ok = Encoder_Init(&s_encoder, &s_htim3);

if (encoder_ok) {
    (void)osThreadNew(TelemetryTask, NULL, &s_telemetry_attr);
}

    s_motion_thread = osThreadNew(MotionTask, NULL, &s_motion_attr);
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}
