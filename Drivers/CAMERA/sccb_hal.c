/**
 ****************************************************************************************************
 * @file        sccb_hal.c
 * @brief       NT99141 的 SCCB/I2C 驱动（硬件 I2C2 版，HAL）
 * @note        SCCB 与 I2C 协议兼容，使用 HAL_I2C_Mem_Write / HAL_I2C_Mem_Read。
 *              16 位寄存器地址，8 位数据；读操作 HAL 内部用 repeated-start，符合 SCCB。
 ****************************************************************************************************
 */

#include "sccb_hal.h"
#include "i2c.h"       /* extern I2C_HandleTypeDef hi2c2; */

/* I2C 操作超时（ms）。NT99141 寄存器访问通常很快，100ms 足够。 */
#define SCCB_HAL_TIMEOUT    100U
/* 写失败后重试次数 */
#define SCCB_HAL_WR_RETRIES 5U
/* 读失败后重试次数 */
#define SCCB_HAL_RD_RETRIES 3U

/**
 * @brief  初始化 SCCB
 * @note   I2C2 已由 CubeMX 的 MX_I2C2_Init() 初始化，这里直接返回成功。
 *         若需要可在此处检查 hi2c2.State 是否为 HAL_I2C_STATE_READY。
 */
int sccb_hal_init(void)
{
    return 0;
}

/**
 * @brief  写 NT99141 寄存器（带重试）
 */
int sccb_hal_write_reg(uint8_t addr7, uint16_t reg, uint8_t data)
{
    HAL_StatusTypeDef status;
    uint8_t i;

    for (i = 0U; i < SCCB_HAL_WR_RETRIES; i++)
    {
        status = HAL_I2C_Mem_Write(&hi2c2, addr7, reg,
                                   I2C_MEMADD_SIZE_16BIT,
                                   &data, 1U, SCCB_HAL_TIMEOUT);
        if (status == HAL_OK)
        {
            return 0;
        }
        HAL_Delay(5);   /* 失败后稍等再试 */
    }
    return (int)status;
}

/**
 * @brief  读 NT99141 寄存器（带重试）
 */
int sccb_hal_read_reg(uint8_t addr7, uint16_t reg, uint8_t *pdata)
{
    HAL_StatusTypeDef status;
    uint8_t i;

    if (pdata == NULL)
    {
        return -1;
    }

    for (i = 0U; i < SCCB_HAL_RD_RETRIES; i++)
    {
        status = HAL_I2C_Mem_Read(&hi2c2, addr7, reg,
                                  I2C_MEMADD_SIZE_16BIT,
                                  pdata, 1U, SCCB_HAL_TIMEOUT);
        if (status == HAL_OK)
        {
            return 0;
        }
        HAL_Delay(5);
    }
    return (int)status;
}
