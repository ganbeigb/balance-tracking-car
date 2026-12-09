/* ============================================================
 * stm32f4xx_conf.h
 * 标准库配置头文件：决定工程里能用到哪些外设库
 *
 * 想用某个外设（比如 ADC），把对应的 #include 取消注释即可。
 * 不用全开，用不到的不加可以让工程更干净、编译更快。
 * ============================================================ */

#ifndef __STM32F4xx_CONF_H
#define __STM32F4xx_CONF_H

/* ---------------- 常用外设 ---------------- */
#include "misc.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_usart.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_exti.h"
#include "stm32f4xx_syscfg.h"
#include "stm32f4xx_dma.h"
#include "stm32f4xx_adc.h"
#include "stm32f4xx_dac.h"
#include "stm32f4xx_spi.h"
#include "stm32f4xx_i2c.h"
#include "stm32f4xx_flash.h"
#include "stm32f4xx_pwr.h"
#include "stm32f4xx_iwdg.h"
#include "stm32f4xx_wwdg.h"

/* 以后学到再打开：
#include "stm32f4xx_can.h"
#include "stm32f4xx_crc.h"
#include "stm32f4xx_rtc.h"
#include "stm32f4xx_sdio.h"
#include "stm32f4xx_fsmc.h"
#include "stm32f4xx_dbgmcu.h"
*/

/* ---------------- 参数检查（调试用） ----------------
 * 默认关闭；打开 USE_FULL_ASSERT 后，库函数参数写错会调用
 * assert_failed()，可以在这里下断点，比"程序跑飞"好查得多。
 */
/* #define USE_FULL_ASSERT    1 */

#ifdef  USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0)
#endif

#endif /* __STM32F4xx_CONF_H */
