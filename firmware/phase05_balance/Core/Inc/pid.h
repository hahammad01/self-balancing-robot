#ifndef PID_H
#define PID_H

/* PID for the tilt loop.
   Units: angle in deg, rate in deg/s, output in PWM counts (-PWM_MAX..+PWM_MAX).
   The derivative term uses the gyro rate directly (derivative on measurement), so
   there is no stored previous angle and no output kick when the loop is armed. */
typedef struct {
    float kp;          /* PWM counts per deg                       */
    float ki;          /* PWM counts per (deg x s)                 */
    float kd;          /* PWM counts per (deg/s)                   */
    float i_term;      /* accumulated integral term, PWM counts    */
    float i_limit;     /* |i_term| clamp, PWM counts (anti-windup) */
    float out_limit;   /* |output| clamp, PWM counts               */
} PID;

void  PID_Init(PID *pid, float kp, float ki, float kd, float i_limit, float out_limit);
void  PID_Reset(PID *pid);

/* One update over dt seconds. error = setpoint - angle.
   Returns the output, already clamped to +/-out_limit. */
float PID_Update(PID *pid, float setpoint, float angle, float rate, float dt);

#endif
