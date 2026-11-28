/* motor_test.c - post-assembly motor + battery check (wheels in the air).
 *
 * Press B1 to run each step. Green LED = motors running. Press B1 during a step to
 * abort it (motors stop at once). After the last step it starts again at step 1.
 *
 * Output on USART2 (115200), one line every 200 ms while a step runs:
 *     step,t_ms,cmdA,cmdB,encA_cps,encB_cps,rpmA,rpmB
 * cps = encoder counts per second, rpm = wheel rpm (ENC_COUNTS_PER_REV counts/rev).
 * Lines starting with '#' are messages and step summaries.
 *
 * Uses only HAL_GetTick/HAL_Delay, the motor driver and the two encoder timers.
 * The IMU, PID and TIM6 tick are not used.
 */
#include "motor_test.h"
#include "main.h"
#include "motors.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define ENC_COUNTS_PER_REV   890      /* measured in Part 2 (hand-turn test)          */
#define SAMPLE_MS            200      /* one printed line per sample                   */
#define BTN_LOCKOUT_MS       300
#define RAMP_STEP_COUNTS     10       /* ramp: +10 PWM counts per sample (0 -> 400 in 8 s) */
#define RAMP_MAX_COUNTS      400
#define MOVE_THRESHOLD_CPS   50       /* "wheel is turning": > 50 counts/s (~3.4 rpm)  */

typedef enum { RUN_FIXED, RUN_RAMP } RunType;

typedef struct {
    const char *name;
    RunType     type;
    int16_t     cmd_a;      /* fixed: command; ramp: sign only (+1/-1/0) */
    int16_t     cmd_b;
    uint32_t    duration_ms;
} Step;

static const Step steps[] = {
    { "A forward  +300",          RUN_FIXED, +300,    0, 3000 },
    { "A reverse  -300",          RUN_FIXED, -300,    0, 3000 },
    { "B forward  +300",          RUN_FIXED,    0, +300, 3000 },
    { "B reverse  -300",          RUN_FIXED,    0, -300, 3000 },
    { "BOTH       +300",          RUN_FIXED, +300, +300, 3000 },
    { "BOTH ramp  0..+400",       RUN_RAMP,    +1,   +1, 8200 },
    { "BOTH FULL  +999",          RUN_FIXED, +999, +999, 2000 },
};
#define N_STEPS (sizeof(steps) / sizeof(steps[0]))

static char msg[128];

static void print(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, strlen(s), 50);
}

static uint8_t btn_down(void)
{
    return HAL_GPIO_ReadPin(BTN_ARM_GPIO_Port, BTN_ARM_Pin) == GPIO_PIN_SET;
}

/* Waits for a fresh press (released -> pressed), with a lockout against bounce. */
static void wait_for_press(void)
{
    while (btn_down()) { }                 /* let go first */
    HAL_Delay(BTN_LOCKOUT_MS);
    while (!btn_down()) { }
    HAL_Delay(BTN_LOCKOUT_MS);
}

static int32_t cps_to_rpm(int32_t cps)
{
    return (cps * 60) / ENC_COUNTS_PER_REV;
}

static void set_motors(int16_t a, int16_t b)
{
    Motor_A_Set(a);
    Motor_B_Set(b);
}

/* Runs one step. Returns 1 if it finished, 0 if aborted with B1. */
static uint8_t run_step(uint32_t idx, const Step *s)
{
    uint16_t prev_a = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);   /* motor A encoder */
    uint16_t prev_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);   /* motor B encoder (ARR 65535) */
    int32_t  sum_a = 0, sum_b = 0, n_avg = 0;                     /* averages over the last half */
    int16_t  start_a = -1, start_b = -1;                          /* ramp: PWM where each wheel starts */
    int16_t  cmd_a = 0, cmd_b = 0;
    uint8_t  released = !btn_down();

    HAL_GPIO_WritePin(LED_ARMED_GPIO_Port, LED_ARMED_Pin, GPIO_PIN_SET);

    uint32_t t0 = HAL_GetTick();
    uint32_t next = t0;
    for (uint32_t k = 0; ; k++) {
        if (s->type == RUN_FIXED) {
            cmd_a = s->cmd_a;
            cmd_b = s->cmd_b;
        } else {
            int16_t level = (int16_t)(k * RAMP_STEP_COUNTS);
            if (level > RAMP_MAX_COUNTS) level = RAMP_MAX_COUNTS;
            cmd_a = (int16_t)(s->cmd_a * level);
            cmd_b = (int16_t)(s->cmd_b * level);
        }
        set_motors(cmd_a, cmd_b);

        next += SAMPLE_MS;
        while ((int32_t)(HAL_GetTick() - next) < 0) {
            if (!btn_down()) released = 1;
            else if (released) {                       /* new press: abort */
                Motors_Stop();
                HAL_GPIO_WritePin(LED_ARMED_GPIO_Port, LED_ARMED_Pin, GPIO_PIN_RESET);
                print("# ABORTED with B1 - motors stopped\r\n");
                HAL_Delay(BTN_LOCKOUT_MS);
                return 0;
            }
        }

        /* 16-bit difference: correct across counter wrap for both timers. */
        uint16_t now_a = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
        uint16_t now_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
        int32_t cps_a = (int32_t)(int16_t)(now_a - prev_a) * (1000 / SAMPLE_MS);
        int32_t cps_b = (int32_t)(int16_t)(now_b - prev_b) * (1000 / SAMPLE_MS);
        prev_a = now_a;
        prev_b = now_b;

        uint32_t t = HAL_GetTick() - t0;
        snprintf(msg, sizeof msg, "%lu,%lu,%d,%d,%ld,%ld,%ld,%ld\r\n",
                 (unsigned long)(idx + 1), (unsigned long)t, cmd_a, cmd_b,
                 (long)cps_a, (long)cps_b, (long)cps_to_rpm(cps_a), (long)cps_to_rpm(cps_b));
        print(msg);

        if (s->type == RUN_RAMP) {
            if (start_a < 0 && cmd_a != 0 && (cps_a > MOVE_THRESHOLD_CPS || cps_a < -MOVE_THRESHOLD_CPS))
                start_a = (cmd_a < 0) ? (int16_t)-cmd_a : cmd_a;
            if (start_b < 0 && cmd_b != 0 && (cps_b > MOVE_THRESHOLD_CPS || cps_b < -MOVE_THRESHOLD_CPS))
                start_b = (cmd_b < 0) ? (int16_t)-cmd_b : cmd_b;
        }
        if (t >= s->duration_ms / 2) {          /* skip the spin-up, average the rest */
            sum_a += cps_a;
            sum_b += cps_b;
            n_avg++;
        }
        if (t >= s->duration_ms) break;
    }

    Motors_Stop();
    HAL_GPIO_WritePin(LED_ARMED_GPIO_Port, LED_ARMED_Pin, GPIO_PIN_RESET);

    if (n_avg == 0) n_avg = 1;
    int32_t avg_a = sum_a / n_avg, avg_b = sum_b / n_avg;
    snprintf(msg, sizeof msg, "# step %lu done: avg encA %ld cps (%ld rpm), encB %ld cps (%ld rpm)\r\n",
             (unsigned long)(idx + 1), (long)avg_a, (long)cps_to_rpm(avg_a),
             (long)avg_b, (long)cps_to_rpm(avg_b));
    print(msg);
    if (s->type == RUN_RAMP) {
        snprintf(msg, sizeof msg, "# ramp: A starts turning at %d counts, B at %d counts (-1 = never)\r\n",
                 start_a, start_b);
        print(msg);
    }
    return 1;
}

void Motor_Test_Run(void)
{
    Motors_Stop();
    print("\r\n# MOTOR TEST - wheels in the air, USB + battery. B1 = run next step / abort.\r\n");
    print("# step,t_ms,cmdA,cmdB,encA_cps,encB_cps,rpmA,rpmB\r\n");

    for (;;) {
        for (uint32_t i = 0; i < N_STEPS; i++) {
            snprintf(msg, sizeof msg, "# next: step %lu/%u  %s  -> press B1\r\n",
                     (unsigned long)(i + 1), (unsigned)N_STEPS, steps[i].name);
            print(msg);
            wait_for_press();
            snprintf(msg, sizeof msg, "# RUN step %lu: %s\r\n", (unsigned long)(i + 1), steps[i].name);
            print(msg);
            run_step(i, &steps[i]);
        }
        print("# all steps done - starting again at step 1\r\n");
    }
}
