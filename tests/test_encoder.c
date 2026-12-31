#include "encoder.h"
#include "mock_qei_sync.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static TIM_HandleTypeDef htim3 = { .Instance = TIM3 };

static void test_forward_movement(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    TestQEI_SetCount(TIM3, 100U);
    assert(Encoder_Update(&encoder, 1.0f));

    assert(fabsf(Encoder_GetAngleDeg(&encoder) -
                 (100.0f * ENCODER_DEG_PER_COUNT)) < 0.01f);

    printf("Forward movement: PASS\n");
}

static void test_backward_movement(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    TestQEI_SetCount(TIM3, 65436U);
    assert(Encoder_Update(&encoder, 1.0f));

    assert(fabsf(Encoder_GetAngleDeg(&encoder) -
                 (-100.0f * ENCODER_DEG_PER_COUNT)) < 0.01f);

    printf("Backward movement: PASS\n");
}

static void test_forward_wraparound(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    TestQEI_SetCount(TIM3, 65534U);
    Encoder_Reset(&encoder);

    TestQEI_SetCount(TIM3, 2U);
    assert(Encoder_Update(&encoder, 1.0f));

    assert(fabsf(Encoder_GetAngleDeg(&encoder) -
                 (4.0f * ENCODER_DEG_PER_COUNT)) < 0.01f);

    printf("Forward wraparound: PASS\n");
}

static void test_backward_wraparound(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    TestQEI_SetCount(TIM3, 2U);
    Encoder_Reset(&encoder);

    TestQEI_SetCount(TIM3, 65534U);
    assert(Encoder_Update(&encoder, 1.0f));

    assert(fabsf(Encoder_GetAngleDeg(&encoder) -
                 (-4.0f * ENCODER_DEG_PER_COUNT)) < 0.01f);

    printf("Backward wraparound: PASS\n");
}

static void test_velocity(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    TestQEI_SetCount(TIM3, 1024U);
    assert(Encoder_Update(&encoder, 0.5f));

    assert(fabsf(Encoder_GetVelocityDegS(&encoder) - 180.0f) < 0.01f);

    printf("Velocity calculation: PASS\n");
}

static void test_invalid_dt(void)
{
    Encoder_t encoder;

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim3));

    assert(!Encoder_Update(&encoder, 0.0f));
    assert(!Encoder_Update(&encoder, -1.0f));
    assert(!Encoder_Update(&encoder, NAN));
    assert(!Encoder_Update(&encoder, INFINITY));

    printf("Invalid dt: PASS\n");
}

int main(void)
{
    test_forward_movement();
    test_backward_movement();
    test_forward_wraparound();
    test_backward_wraparound();
    test_velocity();
    test_invalid_dt();

    printf("\nAll encoder tests passed.\n");

    return 0;
}