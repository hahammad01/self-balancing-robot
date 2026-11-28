#include "pid.h"

static float clampf(float x, float lim)
{
    if (x >  lim) return  lim;
    if (x < -lim) return -lim;
    return x;
}

void PID_Init(PID *pid, float kp, float ki, float kd, float i_limit, float out_limit)
{
    pid->kp        = kp;
    pid->ki        = ki;
    pid->kd        = kd;
    pid->i_limit   = i_limit;
    pid->out_limit = out_limit;
    PID_Reset(pid);
}

void PID_Reset(PID *pid)
{
    pid->i_term = 0.0f;
}

float PID_Update(PID *pid, float setpoint, float angle, float rate, float dt)
{
    float error = setpoint - angle;                         /* deg */

    float p = pid->kp * error;

    /* Integral kept as an output contribution, clamped so it can never ask for more
       than i_limit PWM counts however long the error lasts (anti-windup). */
    pid->i_term = clampf(pid->i_term + pid->ki * error * dt, pid->i_limit);

    /* d(error)/dt = -d(angle)/dt = -rate while the setpoint is constant. */
    float d = -pid->kd * rate;

    return clampf(p + pid->i_term + d, pid->out_limit);
}
