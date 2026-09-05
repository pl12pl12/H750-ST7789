/**
 ****************************************************************************************************
 * @file        usart2.c
 * @brief       USART2非阻塞收发驱动，PA2为TX，PA3为RX
 ****************************************************************************************************
 */

#include "./BSP/USART2/usart2.h"

#define USART2_RX_BUFFER_SIZE 16U

static volatile uint8_t g_usart2_rx_buffer[USART2_RX_BUFFER_SIZE];
static volatile uint8_t g_usart2_rx_write = 0;
static volatile uint8_t g_usart2_rx_read = 0;

/**
 * @brief       初始化USART2
 * @param       sclk: USART2时钟频率，单位MHz
 * @param       baudrate: 波特率
 */
void usart2_init(uint32_t sclk, uint32_t baudrate)
{
    uint32_t divider;

    USART2_TX_GPIO_CLK_ENABLE();
    USART2_RX_GPIO_CLK_ENABLE();
    RCC->APB1LENR |= 1U << 17;

    sys_gpio_set(USART2_TX_GPIO_PORT, USART2_TX_GPIO_PIN,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP,
                 SYS_GPIO_SPEED_MID, SYS_GPIO_PUPD_PU);
    sys_gpio_set(USART2_RX_GPIO_PORT, USART2_RX_GPIO_PIN,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP,
                 SYS_GPIO_SPEED_MID, SYS_GPIO_PUPD_PU);
    sys_gpio_af_set(USART2_TX_GPIO_PORT, USART2_TX_GPIO_PIN,
                    USART2_TX_GPIO_AF);
    sys_gpio_af_set(USART2_RX_GPIO_PORT, USART2_RX_GPIO_PIN,
                    USART2_RX_GPIO_AF);

    divider = (sclk * 1000000U + baudrate / 2U) / baudrate;

    USART2->CR1 = 0;
    USART2->BRR = divider;
    USART2->ICR = 0xFFFFFFFFU;
    USART2->CR1 |= 1U << 3;     /* TE：发送使能 */
    USART2->CR1 |= 1U << 2;     /* RE：接收使能 */
    USART2->CR1 |= 1U << 5;     /* RXNEIE：接收非空中断使能 */

    g_usart2_rx_write = 0;
    g_usart2_rx_read = 0;
    sys_nvic_init(3, 3, USART2_IRQn, 2);
    USART2->CR1 |= 1U << 0;     /* UE：USART2使能 */
}

/**
 * @brief       从USART2接收环形缓冲读取一个字节
 * @param       data: 接收字节的存放地址
 * @retval      1表示读取成功，0表示当前没有数据
 */
uint8_t usart2_read_byte(uint8_t *data)
{
    uint8_t read_index;

    if ((data == 0) || (g_usart2_rx_read == g_usart2_rx_write))
    {
        return 0;
    }

    read_index = g_usart2_rx_read;
    *data = g_usart2_rx_buffer[read_index];
    g_usart2_rx_read =
        (uint8_t)((read_index + 1U) % USART2_RX_BUFFER_SIZE);
    return 1;
}

/**
 * @brief       USART2接收中断，将收到的字节放入环形缓冲
 */
void USART2_IRQHandler(void)
{
    uint8_t data;
    uint8_t next_write;

    if (USART2->ISR & (1U << 5))
    {
        data = (uint8_t)USART2->RDR;
        next_write =
            (uint8_t)((g_usart2_rx_write + 1U) % USART2_RX_BUFFER_SIZE);

        if (next_write != g_usart2_rx_read)
        {
            g_usart2_rx_buffer[g_usart2_rx_write] = data;
            g_usart2_rx_write = next_write;
        }
    }

    if (USART2->ISR & (1U << 3))
    {
        USART2->ICR = 1U << 3;  /* 清除ORE溢出错误 */
    }
}
