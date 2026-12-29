#include "main.h"
#include "stm32u5xx_it.h"

extern UART_HandleTypeDef huart4;

void NMI_Handler(void)        { while (1) {} }
void HardFault_Handler(void)  { while (1) {} }
void MemManage_Handler(void)  { while (1) {} }
void BusFault_Handler(void)   { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void SVC_Handler(void)        {}
void DebugMon_Handler(void)   {}
void PendSV_Handler(void)     {}
void SysTick_Handler(void)    { HAL_IncTick(); }

void UART4_IRQHandler(void)
{
    uint32_t isr = huart4.Instance->ISR;
    if (isr & USART_ISR_RXNE_RXFNE) {
        uint8_t b = (uint8_t)(huart4.Instance->RDR & 0xFFU);
        VCP_ISR_PushByte(b);
    }
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        huart4.Instance->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
}
