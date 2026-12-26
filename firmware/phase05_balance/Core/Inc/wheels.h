#ifndef WHEELS_H
#define WHEELS_H

#include <stdint.h>

/* Wheel travel and speed from the two encoders, averaged over both wheels.
   Positive = the direction the robot drives for a positive motor command.
   Travel in encoder counts (890 counts per wheel turn), speed in counts/s.
   The encoders measure the wheel relative to the robot body. */
typedef struct {
    int32_t sum;         /* encoder A - encoder B since the last zero, counts */
    float   speed_cps;   /* low-pass filtered mean wheel speed, counts/s      */
} Wheels;

/* Time constant of the speed filter. One count in one 5 ms tick is already
   100 counts/s (mean of two wheels), so the raw difference is too coarse to use. */
#define WHEEL_SPEED_TAU_S  0.015f

void    Wheels_Init(Wheels *w);               /* call once, encoders already started */
void    Wheels_Update(Wheels *w, float dt);   /* call every control pass             */
void    Wheels_ZeroTravel(Wheels *w);
int32_t Wheels_Travel(const Wheels *w);       /* counts, mean of both wheels         */

#endif
