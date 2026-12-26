#include "watchdog.h"
#include "main.h"

/* Register access instead of the HAL driver, because HAL_IWDG is not enabled in this
   CubeMX project. Order as in HAL_IWDG_Init: start (this also starts the LSI), unlock,
   prescaler, reload, wait for both to be taken over, refresh. */
#define IWDG_KEY_START   0xCCCCU
#define IWDG_KEY_UNLOCK  0x5555U
#define IWDG_KEY_RELOAD  0xAAAAU
#define IWDG_PRESC_32    0x3U        /* 32 kHz / 32 = 1 kHz */
#define IWDG_RELOAD_VAL  99U         /* 100 counts = 100 ms */

uint8_t Watchdog_CausedReset(void)
{
    uint8_t yes = (RCC->CSR & RCC_CSR_IWDGRSTF) ? 1U : 0U;
    RCC->CSR |= RCC_CSR_RMVF;
    return yes;
}

void Watchdog_Start(void)
{
    __HAL_DBGMCU_FREEZE_IWDG();      /* do not reset while halted in the debugger */
    IWDG->KR  = IWDG_KEY_START;
    IWDG->KR  = IWDG_KEY_UNLOCK;
    IWDG->PR  = IWDG_PRESC_32;
    IWDG->RLR = IWDG_RELOAD_VAL;
    uint32_t t0 = HAL_GetTick();
    while (IWDG->SR != 0U && (HAL_GetTick() - t0) < 50U) { }
    IWDG->KR  = IWDG_KEY_RELOAD;
}

void Watchdog_Kick(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}
