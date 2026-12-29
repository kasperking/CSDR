#ifndef __I2C_GUARD_H
#define __I2C_GUARD_H

#include "stm32h7xx_hal.h"
#include <stdbool.h>

/* HAL_I2C_* first waits for the BUSY flag with a FIXED 25 ms timeout
 * (I2C_TIMEOUT_BUSY), whatever timeout the caller passes.  With SDA held low
 * by a fault, the 20 ms INA226 poll then lost half of the audio blocks
 * (measured 2026-12-29).  Check first and give up at once instead.
 * After a normal STOP the flag needs a few us (bus free time) to clear, so
 * allow 100 us.  Main loop only, like the I2C2 drivers that use it. */
static inline bool I2C_BusFree(const I2C_HandleTypeDef *hi2c)
{
  if ((hi2c->Instance->ISR & I2C_ISR_BUSY) == 0U) return true;
  uint32_t t0  = DWT->CYCCNT;
  uint32_t lim = (SystemCoreClock / 1000000U) * 100U;
  while ((DWT->CYCCNT - t0) < lim) {
    if ((hi2c->Instance->ISR & I2C_ISR_BUSY) == 0U) return true;
  }
  return false;
}

#endif /* __I2C_GUARD_H */
