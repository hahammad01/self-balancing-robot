#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>

/* Independent watchdog (IWDG). If the main loop stops calling Watchdog_Kick() for about
   0.1 s, the chip resets; the reset releases STBY and the motor driver goes to standby.
   Nominal 100 ms; the LSI oscillator is 17-47 kHz, so the real value is 68-188 ms. */
uint8_t Watchdog_CausedReset(void);   /* call once at start-up; clears the reset flags */
void    Watchdog_Start(void);         /* cannot be stopped again except by a reset     */
void    Watchdog_Kick(void);

#endif
