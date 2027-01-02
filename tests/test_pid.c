#include "pid.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const PID_Config_t cfg = {
    .kp = 0.1f, .ki = 0.1f, .kd = 0.01f,
    .out_min = -1.0f, .out_max = 1.0f, .d_alpha = 1.0f,
};

static void test_bad_input(void)
{
    PID_State_t s;
    PID_Reset(&s);
    assert(PID_Update(&cfg, &s, 10.0f, 0.0f, 0.0f) == 0.0f);
    assert(PID_Update(&cfg, &s, 10.0f, 0.0f, -0.01f) == 0.0f);
    assert(PID_Update(&cfg, &s, NAN, 0.0f, 0.01f) == 0.0f);
    assert(s.has_prev == 0);    /* state untouched */
}

static void test_sign(void)
{
    PID_State_t s;
    PID_Reset(&s);
    assert(PID_Update(&cfg, &s, 1.0f, 0.0f, 0.01f) > 0.0f);
    PID_Reset(&s);
    assert(PID_Update(&cfg, &s, -1.0f, 0.0f, 0.01f) < 0.0f);
}

static void test_no_derivative_kick(void)
{
    PID_State_t s;
    PID_Reset(&s);
    (void)PID_Update(&cfg, &s, 0.0f, 0.0f, 0.01f);
    (void)PID_Update(&cfg, &s, 45.0f, 0.0f, 0.01f);
    assert(s.d_effort == 0.0f);
}

static void test_clamping(void)
{
    PID_State_t s;
    PID_Reset(&s);
    assert(PID_Update(&cfg, &s, 100.0f, 0.0f, 0.01f) == 1.0f);
    PID_Reset(&s);
    assert(PID_Update(&cfg, &s, -100.0f, 0.0f, 0.01f) == -1.0f);
}

static void test_anti_windup(void)
{
    PID_State_t s;
    PID_Reset(&s);
    for (int i = 0; i < 500; ++i) {
        (void)PID_Update(&cfg, &s, 100.0f, 0.0f, 0.01f);
    }
    assert(s.i_effort == 0.0f);     /* did not wind up */
    /* A small reverse error must take effect at once */
    assert(PID_Update(&cfg, &s, -1.0f, 0.0f, 0.01f) < 0.0f);
}

int main(void)
{
    test_bad_input();
    test_sign();
    test_no_derivative_kick();
    test_clamping();
    test_anti_windup();
    puts("OK");
    return 0;
}
