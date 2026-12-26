#include "wheels.h"
#include "main.h"
#include "tim.h"      /* htim3 = encoder A, htim2 = encoder B */

static uint16_t prev_a, prev_b;

void Wheels_Init(Wheels *w)
{
    prev_a = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    prev_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    w->sum = 0;
    w->speed_cps = 0.0f;
}

void Wheels_Update(Wheels *w, float dt)
{
    uint16_t now_a = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t now_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    /* 16-bit difference, correct across the counter wrap. For a positive command
       encoder A counts up and encoder B counts down (control/p4-motor-test.csv),
       so A - B adds the two wheels. */
    int32_t d = (int32_t)(int16_t)(now_a - prev_a) - (int32_t)(int16_t)(now_b - prev_b);
    prev_a = now_a;
    prev_b = now_b;

    w->sum += d;

    float raw_cps = 0.5f * (float)d / dt;
    w->speed_cps += (dt / (WHEEL_SPEED_TAU_S + dt)) * (raw_cps - w->speed_cps);
}

void Wheels_ZeroTravel(Wheels *w)
{
    w->sum = 0;
}

int32_t Wheels_Travel(const Wheels *w)
{
    return w->sum / 2;
}
