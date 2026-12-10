#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TOL 1e-5f

static float derivative(float t, float y)
{
    (void)t;
    return -y;
}

static float rk4_step(float t, float y, float dt)
{
    float k1 = derivative(t, y);
    float k2 = derivative(t + dt / 2.0f,
                          y + dt * k1 / 2.0f);
    float k3 = derivative(t + dt / 2.0f,
                          y + dt * k2 / 2.0f);
    float k4 = derivative(t + dt,
                          y + dt * k3);

    return y + dt / 6.0f *
        (k1 + 2.0f * k2 + 2.0f * k3 + k4);
}

static void test_zero_step(void)
{
    assert(rk4_step(0.0f, 1.0f, 0.0f) == 1.0f);
    puts("PASS: zero step");
}

static void test_single_step(void)
{
    float actual = rk4_step(0.0f, 1.0f, 0.1f);
    float expected = expf(-0.1f);

    assert(fabsf(actual - expected) < TOL);
    puts("PASS: single step");
}

static void test_multiple_steps(void)
{
    float y = 1.0f;
    float dt = 0.01f;

    for (int i = 0; i < 100; i++) {
        y = rk4_step(i * dt, y, dt);
    }

    assert(fabsf(y - expf(-1.0f)) < TOL);
    puts("PASS: multiple steps");
}

static void test_zero_initial_state(void)
{
    assert(rk4_step(0.0f, 0.0f, 0.01f) == 0.0f);
    puts("PASS: zero initial state");
}

int main(void)
{
    test_zero_step();
    test_single_step();
    test_multiple_steps();
    test_zero_initial_state();

    puts("All numerical reference tests passed.");
    return 0;
}
