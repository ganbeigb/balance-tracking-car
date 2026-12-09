#include "stm32f4xx.h"
#include <stdio.h>

#include "OLED.h"
#include "MyDelay.h"

volatile uint32_t g_ms_tick = 0;
void SysTick_Handler(void) { g_ms_tick++; }

void usart1_init(uint32_t baud)
{
    GPIO_InitTypeDef  g = {0};
    USART_InitTypeDef u = {0};

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,  ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    g.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    g.GPIO_Mode = GPIO_Mode_AF; g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz; g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &g);

    u.USART_BaudRate = baud;
    u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1;
    u.USART_Parity = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &u);
    USART_Cmd(USART1, ENABLE);
}

int fputc(int ch, FILE *f)
{
    (void)f;
    USART_SendData(USART1, (uint16_t)ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    return ch;
}

int main(void)
{
    SysTick_Config(SystemCoreClock / 1000u);
    MyDelay_Init();
    usart1_init(115200);
    Delay_ms(200);

    printf("\r\n--- OLED TEST START ---\r\n");

    OLED_Init();
    printf("OLED_Init() returned\r\n");

    OLED_Clear();
    printf("OLED_Clear() returned\r\n");

    OLED_ShowString(1, 1, "OLED TEST");
    OLED_ShowString(2, 1, "Hello");
    OLED_ShowNum(3, 1, 1234, 4);
    OLED_ShowString(4, 1, "PB8/PB9");
    printf("draw done\r\n");

    while (1)
    {
        Delay_ms(500);
        printf("alive\r\n");
    }
}
