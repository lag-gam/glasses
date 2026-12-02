#include "board.h"

void NMI_Handler(void)        { }
void HardFault_Handler(void)  { Error_Handler(); }
void MemManage_Handler(void)  { Error_Handler(); }
void BusFault_Handler(void)   { Error_Handler(); }
void UsageFault_Handler(void) { Error_Handler(); }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }

void SysTick_Handler(void)           { HAL_IncTick(); }
void DMA1_Channel1_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_adc1); }
void DMA1_Channel2_IRQHandler(void)  { HAL_DMA_IRQHandler(&hdma_dac1); }
void EXTI9_5_IRQHandler(void)        { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_7); }
void EXTI15_10_IRQHandler(void)      { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13); }
void USART2_IRQHandler(void)         { HAL_UART_IRQHandler(&huart2); }
void LPUART1_IRQHandler(void)        { HAL_UART_IRQHandler(&hlpuart1); }
