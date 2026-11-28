#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

/* Bench test for the assembled robot: wheels in the air, USB + battery.
   Steps through single-motor, both-motor, ramp and full-power runs, one per B1 press,
   and prints encoder speeds over USART2. Never returns. */
void Motor_Test_Run(void);

#endif
