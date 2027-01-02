#include "app_main.h"
#include "cmd_parser.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "motor.h"
#include "pid.h"
#include "profiler.h"
#include "stm32f1xx_hal.h"
#include "telemetry.h"
#include "uart_rx.h"
#include "uart_tx.h"

#include <stdbool.h>
#include <stdint.h>

#define PERIOD_MS          10U
#define DT_S               0.01f
#define RETRACT_DEG_S      30.0f
#define TRIP_FLAG          (1U << 0)
#define CLEAR_FLAG         (1U << 1)
#define CHANNELS           6U

static const float k_waypoints_deg[] = { 0.0f, 45.0f, -45.0f };

static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static TIM_HandleTypeDef s_htim3 = { .Instance = TIM3 };
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };
static Motor_t s_motor;             /* ControlTask only */
static Encoder_t s_encoder;         /* ControlTask only */
static osMessageQueueId_t s_cmd_queue;
static osThreadId_t s_control_thread;

static void RxTask(void *arg)
{
    (void)arg;
    CmdParser_t parser = {0};
    uint8_t buf[32];
    Cmd_t cmd;

    for (;;) {
        uint16_t n = UART_ReceiveBytes(&s_huart1, buf, sizeof(buf), osWaitForever);
        for (uint16_t i = 0U; i < n; ++i) {
            if (CmdParser_Feed(&parser, buf[i], &cmd)) {
                (void)osMessageQueuePut(s_cmd_queue, &cmd, 0U, 0U);
            }
        }
        if (n == 0U) {
            (void)osDelay(10U);
        }
    }
}

static void ControlTask(void *arg)
{
    (void)arg;
    PID_Config_t cfg = {
        .kp = 0.02f, .ki = 0.0f, .kd = 0.002f,   /* starting values, not tuned */
        .out_min = -1.0f, .out_max = 1.0f, .d_alpha = 0.2f,
    };
    PID_State_t pid;
    PID_Reset(&pid);

    float target_deg = 0.0f;
    float rate_deg_s = 60.0f;       /* 0 = raw step */
    float setpoint_deg = 0.0f;
    Profiler_t prof;
    Profiler_Init(&prof, setpoint_deg, rate_deg_s);

    bool limit_active = false;
    bool limit_fault = false;       /* latched until button press */
    bool button_prev = false;
    uint8_t step = 0U;
    uint32_t count = 0U;
    uint32_t next_tick = osKernelGetTickCount();

    for (;;) {
        bool retarget = false;
        Cmd_t cmd;
        while (osMessageQueueGet(s_cmd_queue, &cmd, NULL, 0U) == osOK) {
            switch (cmd.type) {
            case CMD_KP: cfg.kp = cmd.value; break;
            case CMD_KI: cfg.ki = cmd.value; break;
            case CMD_KD: cfg.kd = cmd.value; break;
            case CMD_TARGET:
                if (!limit_fault) { target_deg = cmd.value; retarget = true; }
                break;
            case CMD_RATE: rate_deg_s = cmd.value; retarget = true; break;
            }
        }

        uint32_t flags = osThreadFlagsWait(TRIP_FLAG | CLEAR_FLAG, osFlagsWaitAny, 0U);
        if ((flags & osFlagsError) != 0U) {
            flags = 0U;
        }
        if ((flags & TRIP_FLAG) != 0U) {
            limit_active = true;
            limit_fault = true;
            target_deg = 0.0f;
            retarget = true;
        }
        if ((flags & CLEAR_FLAG) != 0U) {
            limit_active = false;
        }

        bool button = GPIOExt_ReadPin(GPIOB, GPIO_PIN_0) != 0U;
        if (button && !button_prev && !limit_active) {
            if (limit_fault) {
                limit_fault = false;        /* first press only acknowledges */
            } else {
                step = (uint8_t)((step + 1U) % 3U);
                target_deg = k_waypoints_deg[step];
            }
            retarget = true;
        }
        button_prev = button;

        bool sensor_ok = Encoder_Update(&s_encoder, DT_S);
        float angle_deg = Encoder_GetAngleDeg(&s_encoder);

        float rate = limit_fault ? RETRACT_DEG_S : rate_deg_s;
        if (retarget && rate > 0.0f) {
            Profiler_Init(&prof, setpoint_deg, rate);
            Profiler_SetTarget(&prof, target_deg);
        }
        setpoint_deg = (rate > 0.0f) ? Profiler_Update(&prof, DT_S) : target_deg;

        float effort = 0.0f;
        if (sensor_ok) {
            effort = PID_Update(&cfg, &pid, setpoint_deg, angle_deg, DT_S);
        } else {
            PID_Reset(&pid);
        }
        Motor_SetEffort(&s_motor, effort);

        if (limit_fault || !sensor_ok) {
            GPIOExt_SetPin(GPIOA, GPIO_PIN_1);
        } else {
            GPIOExt_ClearPin(GPIOA, GPIO_PIN_1);
        }
        if ((++count % 25U) == 0U) {
            GPIOExt_TogglePin(GPIOC, GPIO_PIN_13);
        }

        const float values[CHANNELS] = {
            setpoint_deg, angle_deg, effort,
            pid.p_effort, pid.i_effort, pid.d_effort,
        };
        uint8_t frame[TELEMETRY_FRAME_SIZE(CHANNELS)];
        size_t len = Telemetry_PackFrame(frame, sizeof(frame),
                                         osKernelGetTickCount(), values, CHANNELS);
        if (len > 0U) {
            UART_SendBytes(NULL, frame, (uint16_t)len);
        }

        next_tick += PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void *arg)
{
    (void)arg;
    bool active = false;
    uint8_t stable_count = 0U;

    for (;;) {
        bool raw = GPIOExt_ReadPin(GPIOB, GPIO_PIN_1) != 0U;
        stable_count = (raw != active) ? (uint8_t)(stable_count + 1U) : 0U;
        if (stable_count >= 2U) {
            active = raw;
            stable_count = 0U;
            (void)osThreadFlagsSet(s_control_thread, active ? TRIP_FLAG : CLEAR_FLAG);
        }
        (void)osDelay(PERIOD_MS);
    }
}

void App_Init(void)
{
    static const osThreadAttr_t control_attr = {
        .name = "Control", .stack_size = 2048U, .priority = osPriorityNormal };
    static const osThreadAttr_t safety_attr = {
        .name = "Safety", .stack_size = 1024U, .priority = osPriorityAboveNormal };
    static const osThreadAttr_t rx_attr = {
        .name = "Rx", .stack_size = 1024U, .priority = osPriorityBelowNormal };

    Motor_Init(&s_motor, &s_htim2, TIM_CHANNEL_1);
    GPIOExt_ClearPin(GPIOC, GPIO_PIN_13);
    GPIOExt_ClearPin(GPIOA, GPIO_PIN_1);
    (void)Encoder_Init(&s_encoder, &s_htim3);   /* failure: zero effort, red LED */

    s_cmd_queue = osMessageQueueNew(8U, sizeof(Cmd_t), NULL);
    if (s_cmd_queue == NULL) {
        GPIOExt_SetPin(GPIOA, GPIO_PIN_1);
        return;
    }
    s_control_thread = osThreadNew(ControlTask, NULL, &control_attr);
    (void)osThreadNew(SafetyTask, NULL, &safety_attr);
    (void)osThreadNew(RxTask, NULL, &rx_attr);
}
