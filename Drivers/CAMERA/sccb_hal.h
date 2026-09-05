/**
 ****************************************************************************************************
 * @file        sccb_hal.h
 * @brief       NT99141 的 SCCB/I2C 驱动（硬件 I2C2 版，HAL）
 * @note        取代正点原子软件 GPIO 模拟 SCCB。SCCB 与 I2C 协议兼容，
 *              直接用 HAL_I2C_Mem_Write / HAL_I2C_Mem_Read 即可，
 *              16 位寄存器地址 + 8 位数据，读操作内部使用 repeated-start。
 ****************************************************************************************************
 */
#ifndef __SCCB_HAL_H
#define __SCCB_HAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  初始化 SCCB（硬件 I2C2 已在 CubeMX 中初始化，这里仅做占位/检查）
 * @retval 0 成功
 */
int sccb_hal_init(void);

/**
 * @brief  写 NT99141 寄存器（16 位地址，8 位数据）
 * @param  addr7 : 7 位 SCCB 地址（如 0x2A）
 * @param  reg   : 16 位寄存器地址
 * @param  data  : 8 位数据
 * @retval 0 成功，非 0 失败
 */
int sccb_hal_write_reg(uint8_t addr7, uint16_t reg, uint8_t data);

/**
 * @brief  读 NT99141 寄存器（16 位地址，8 位数据）
 * @param  addr7 : 7 位 SCCB 地址
 * @param  reg   : 16 位寄存器地址
 * @param  pdata : 读出数据存放指针（失败时内容不变）
 * @retval 0 成功，非 0 失败
 */
int sccb_hal_read_reg(uint8_t addr7, uint16_t reg, uint8_t *pdata);

#ifdef __cplusplus
}
#endif

#endif
