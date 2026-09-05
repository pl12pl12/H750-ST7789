/**
 ****************************************************************************************************
 * @file        usart2.h
 * @brief       USART2非阻塞收发接口，PA2为TX，PA3为RX
 ****************************************************************************************************
 */

#ifndef __USART2_H
#define __USART2_H

#include "./SYSTEM/sys/sys.h"

#define USART2_TX_GPIO_PORT          GPIOA
#define USART2_TX_GPIO_PIN           SYS_GPIO_PIN2
#define USART2_TX_GPIO_AF            7
#define USART2_TX_GPIO_CLK_ENABLE()  do { RCC->AHB4ENR |= 1U << 0; } while (0)

#define USART2_RX_GPIO_PORT          GPIOA
#define USART2_RX_GPIO_PIN           SYS_GPIO_PIN3
#define USART2_RX_GPIO_AF            7
#define USART2_RX_GPIO_CLK_ENABLE()  do { RCC->AHB4ENR |= 1U << 0; } while (0)

void usart2_init(uint32_t sclk, uint32_t baudrate);
uint8_t usart2_read_byte(uint8_t *data);

#endif
