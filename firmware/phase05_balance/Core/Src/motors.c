#include "motors.h"
#include "main.h"     /* pin macros: AIN1_Pin, AIN1_GPIO_Port, STBY_Pin, ... */
#include "tim.h"      /* declares htim1 */

/* ---- Sign convention -----------------------------------------------------
 * The two motors are mounted mirrored, so the same electrical command turns the
 * wheels in opposite directions relative to the robot. One motor is negated so
 * that a positive command means "robot forward" for both.
 *
 * An encoder count alone cannot set these signs, because it shows the product of
 * the drive and encoder polarities. The signs below were set by commanding each
 * motor on its own with the wheels off the ground and watching which way the
 * wheel turned, with the encoder counts logged alongside.
 *
 * Verified on the chassis 28 Nov 2026 (control/p4-motor-test.csv): at +300 on both
 * motors the wheels turn the same way by eye while encoder A reads +1199 counts/s
 * and encoder B -1188 counts/s, so encoder B's negative count is its own polarity,
 * not the motor's. Deadband from the same run: A turns from 60 counts, B from 50.
 * -------------------------------------------------------------------------*/
#define MOTOR_A_SIGN  (+1)
#define MOTOR_B_SIGN  (-1)

static void drive(int16_t speed, int8_t sign,
                  GPIO_TypeDef *port1, uint16_t in1,
                  GPIO_TypeDef *port2, uint16_t in2,
                  uint32_t channel)
{
    int32_t s = (int32_t)speed * (int32_t)sign;

    if (s >= 0) {
        HAL_GPIO_WritePin(port1, in1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port2, in2, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(port1, in1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, in2, GPIO_PIN_SET);
        s = -s;
    }

    if (s > PWM_MAX) s = PWM_MAX;
    __HAL_TIM_SET_COMPARE(&htim1, channel, (uint32_t)s);
}

void Motor_A_Set(int16_t speed)
{
    drive(speed, MOTOR_A_SIGN,
          AIN1_GPIO_Port, AIN1_Pin,
          AIN2_GPIO_Port, AIN2_Pin,
          TIM_CHANNEL_1);
}

void Motor_B_Set(int16_t speed)
{
    drive(speed, MOTOR_B_SIGN,
          BIN1_GPIO_Port, BIN1_Pin,
          BIN2_GPIO_Port, BIN2_Pin,
          TIM_CHANNEL_2);
}

void Motors_Stop(void)
{
    Motor_A_Set(0);
    Motor_B_Set(0);
}

void Motors_Enable(uint8_t on)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motors_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   /* PWMA — PE9  */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);   /* PWMB — PE11 */
    Motors_Stop();
    Motors_Enable(1);
}
