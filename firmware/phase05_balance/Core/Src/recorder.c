#include "recorder.h"
#include <stdio.h>

typedef struct {
    int16_t angle_cdeg;     /* 0.01 deg   */
    int16_t rate_ddps;      /* 0.1 deg/s  */
    int16_t out;            /* PWM counts */
    int32_t travel;         /* counts     */
} Sample;

static Sample   buf_s[REC_SAMPLES];
static uint32_t head;       /* next slot to write                 */
static uint32_t count;      /* valid samples, up to REC_SAMPLES   */
static uint32_t line;       /* dump: 0 = header, 1..count = data  */
static uint8_t  dumping;

static int16_t to_i16(float x)
{
    if (x >  32767.0f) x =  32767.0f;
    if (x < -32767.0f) x = -32767.0f;
    return (int16_t)(x + (x >= 0.0f ? 0.5f : -0.5f));
}

void Rec_Start(void)
{
    head = 0;
    count = 0;
    dumping = 0;
}

void Rec_Push(float angle_deg, float rate_dps, float out_pwm, int32_t travel)
{
    Sample *s = &buf_s[head];
    s->angle_cdeg = to_i16(angle_deg * 100.0f);
    s->rate_ddps  = to_i16(rate_dps * 10.0f);
    s->out        = to_i16(out_pwm);
    s->travel     = travel;
    head = (head + 1U) % REC_SAMPLES;
    if (count < REC_SAMPLES) count++;
}

void Rec_StartDump(void)
{
    line = 0;
    dumping = (count > 0U);
}

void Rec_CancelDump(void)
{
    dumping = 0;
}

uint8_t Rec_Dumping(void)
{
    return dumping;
}

uint8_t Rec_NextLine(char *buf, uint32_t size)
{
    if (!dumping)
        return 0;
    if (line == 0U) {
        snprintf(buf, size, "#R,begin,%lu\r\n", (unsigned long)count);
    } else if (line <= count) {
        uint32_t i = (head + REC_SAMPLES - count + line - 1U) % REC_SAMPLES;
        const Sample *s = &buf_s[i];
        snprintf(buf, size, "R,%lu,%.2f,%.1f,%d,%ld\r\n", (unsigned long)(line - 1U),
                 (float)s->angle_cdeg * 0.01f, (float)s->rate_ddps * 0.1f,
                 (int)s->out, (long)s->travel);
    } else {
        snprintf(buf, size, "#R,end,%lu\r\n", (unsigned long)count);
        dumping = 0;
        return 1;
    }
    line++;
    return 1;
}
