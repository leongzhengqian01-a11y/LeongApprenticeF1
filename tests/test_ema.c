#include "ema.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static int near(float a, float b)
{
    return fabsf(a - b) < 1e-3f;
}

static void test_convergence(void)
{
    Ema_t ema;
    assert(Ema_Init(&ema, 0.2f));
    assert(Ema_Update(&ema, 0.0f));
    for (int i = 0; i < 100; ++i) {
        assert(Ema_Update(&ema, 60.0f));
    }
    assert(near(Ema_GetOutputDegS(&ema), 60.0f));
}

static void test_step_response(void)
{
    Ema_t ema;
    assert(Ema_Init(&ema, 0.5f));
    assert(Ema_Update(&ema, 0.0f));

    assert(Ema_Update(&ema, 10.0f));
    assert(near(Ema_GetOutputDegS(&ema), 5.0f));
    assert(Ema_Update(&ema, 10.0f));
    assert(near(Ema_GetOutputDegS(&ema), 7.5f));
    assert(Ema_Update(&ema, 10.0f));
    assert(near(Ema_GetOutputDegS(&ema), 8.75f));
}

static void test_reset(void)
{
    Ema_t ema;
    assert(Ema_Init(&ema, 0.2f));
    assert(Ema_Update(&ema, 100.0f));

    Ema_Reset(&ema);
    assert(near(Ema_GetOutputDegS(&ema), 0.0f));

    /* First sample after reset sets the output directly */
    assert(Ema_Update(&ema, -30.0f));
    assert(near(Ema_GetOutputDegS(&ema), -30.0f));
}

static void test_invalid_input(void)
{
    Ema_t ema;
    assert(!Ema_Init(NULL, 0.2f));
    assert(!Ema_Init(&ema, 0.0f));
    assert(!Ema_Init(&ema, -0.1f));
    assert(!Ema_Init(&ema, 1.1f));
    assert(!Ema_Init(&ema, NAN));
    assert(!Ema_Init(&ema, INFINITY));

    assert(Ema_Init(&ema, 1.0f));
    assert(Ema_Update(&ema, 25.0f));
    assert(!Ema_Update(&ema, NAN));
    assert(!Ema_Update(&ema, INFINITY));
    assert(near(Ema_GetOutputDegS(&ema), 25.0f));
}


int main(void)
{
    test_convergence();
    test_step_response();
    test_reset();
    test_invalid_input();
    puts("OK");
    return 0;
}