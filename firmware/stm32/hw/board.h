/*
 * board.h - all STM32 peripheral setup for the NUCLEO-L4R5ZI, matching the
 * pin table in the spec (Rev 2). Everything is configured by hand with the
 * HAL, so no CubeMX .ioc is needed.
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32l4xx_hal.h"
#include <stdint.h>

/* Eye ADC: 2 channels per scan, 10 scans per 50 ms block, two blocks (ping-pong). */
#define EYE_SCAN_CH     2
#define EYE_BUF_LEN     (EYE_SCAN_CH * 10 * 2)

extern ADC_HandleTypeDef  hadc1;
extern DMA_HandleTypeDef  hdma_adc1;
extern DMA_HandleTypeDef  hdma_dac1;
extern DAC_HandleTypeDef  hdac1;
extern I2C_HandleTypeDef  hi2c1;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim6;
extern TIM_HandleTypeDef  htim7;
extern UART_HandleTypeDef huart2;     /* to ESP32-C3 */
extern UART_HandleTypeDef hlpuart1;   /* ST-LINK virtual COM */

/* Flags set from interrupts, consumed by the main loop. */
extern volatile uint8_t         g_imu_ready;
extern volatile const uint16_t *g_eye_block;    /* points at the finished half */
extern volatile uint8_t         g_eye_ready;
extern volatile uint8_t         g_button_edge;
extern volatile uint32_t        g_button_edge_ms;

void board_init(void);
void board_start_eye_sampling(void);

void led_set(uint16_t r, uint16_t g, uint16_t b);     /* 0..1000 duty */
int  button_pressed(void);

/* Non-blocking tone on the piezo; buzzer_poll() stops it when time is up. */
void buzzer_beep(uint16_t freq_hz, uint16_t ms);
void buzzer_poll(uint32_t now_ms);

void Error_Handler(void);

#endif
