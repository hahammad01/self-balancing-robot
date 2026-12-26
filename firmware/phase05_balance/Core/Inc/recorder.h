#ifndef RECORDER_H
#define RECORDER_H

#include <stdint.h>

/* Records every control pass (200 Hz) to RAM while the robot is armed and prints the
   recording after it is disarmed. The serial link is too slow to send 200 lines/s live.
   Ring buffer: a run longer than REC_SAMPLES keeps the LAST 20 s, which includes the
   fall if there was one. */
#define REC_SAMPLES  4000U      /* 20 s at 200 Hz, 12 bytes each = 48 kB of the 128 kB RAM */

void    Rec_Start(void);        /* on arming: clears the buffer                  */
void    Rec_Push(float angle_deg, float rate_dps, float out_pwm, int32_t travel);
void    Rec_StartDump(void);    /* on disarming                                  */
void    Rec_CancelDump(void);
uint8_t Rec_Dumping(void);

/* Writes the next line of the recording into buf (size bytes) and returns 1,
   or returns 0 when there is nothing left to print. Call once per control pass. */
uint8_t Rec_NextLine(char *buf, uint32_t size);

#endif
