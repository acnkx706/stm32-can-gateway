/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

extern volatile uint8_t g_rtc_src;       /* 0 = not running, 1 = LSE, 2 = LSI */
extern volatile uint32_t g_rtc_set_cnt;  /* how many times the time was corrected */

/* RTC trust source, mirrored in a backup register so a reboot does not lose it.
 * 0 = never calibrated by a trustworthy source, 1 = PC over TCP, 2 = SNTP.
 * The CAN time downlink to the recorder is only allowed when this is non-zero. */
extern volatile uint8_t g_rtc_trust;

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* RTC (2026-11-28): F407 backup-domain clock, used for SD file timestamps */
uint8_t  Rtc_ClockInit(void);
uint32_t Rtc_GetUnix(void);
void     Rtc_SetUnix(uint32_t unix_s);
uint32_t Rtc_FatTime(void);

/* Write the clock and record where the value came from. src must be 1..3.
 * Rtc_SetUnix() above only writes the counter and leaves trust untouched: its
 * callers are the power-on placeholder and the copy-from-recorder path, and
 * neither of those is a trustworthy time source. */
void     Rtc_SetUnixFrom(uint32_t unix_s, uint8_t src);

/* Read the trust source back out of the backup register into g_rtc_trust. */
uint8_t  Rtc_TrustGet(void);

/* Backup-domain health snapshot for the BKP command (2026-11-28).
 * Fills out with one ASCII line and returns its length, 0 on bad arguments.
 * The snapshot is taken once at boot, before the RTC init touches RCC->BDCR,
 * so the line shows whether the VBAT domain held through the last reset. */
uint16_t Bkp_FormatReport(char *out, uint16_t cap);

/* ? 2026-11-30 ??? Web ???????
 * ????????????????????????BKP_RST_xxx???? RCC->CSR?
 * ????? web_srv.c ??? g_bkp?BkpHealth_t ?? main.c ????
 *   ??????????????????????????
 * ????????????????????? trust ???
 * ?????? TCP ? BKP ?????boot ? rst ????????
 */
void Bkp_GetWebInfo(uint32_t *boot_cnt, uint8_t *rst_bits, uint32_t *csr);

/* Home page mirror for the TCP "UI" command (2026-11-30).
 * Fills out with one ASCII line and returns its length, 0 on bad arguments.
 * The text is copied from g_ui_home, which is written in the same pass as
 * the LVGL labels, so the reply always matches what is on the screen. */
uint16_t Ui_ReportHome(char *out, uint16_t cap);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
