/**
 ****************************************************************************************************
 * @file        nt99141.h
 * @author      NT99141 驱动（HAL 移植版，去除正点原子 BSP 依赖）
 * @version     V1.0
 * @date        2024-06-09
 * @brief       NT99141 摄像头驱动头文件（HAL + CubeMX 引脚宏）
 ****************************************************************************************************
 */

#ifndef _NT99141_H
#define _NT99141_H

#include "main.h"      /* CubeMX 生成的引脚宏 HREF_Pin/PWDN_Pin 与 HAL 库 */

#ifdef __cplusplus
extern "C" {
#endif

/******************************************************************************************/
/* PWDN / RESET 引脚定义：直接用 CubeMX 生成的宏                                            */
/*   RESET -> PA7 (Cube 标签 "HREF")                                                       */
/*   PWDN  -> PC4 (Cube 标签 "PWDN")                                                        */
/******************************************************************************************/
#define NT99141_RST(x)   HAL_GPIO_WritePin(HREF_GPIO_Port, HREF_Pin, \
                                           (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define NT99141_PWDN(x)  HAL_GPIO_WritePin(PWDN_GPIO_Port, PWDN_Pin, \
                                           (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

/******************************************************************************************/
/* NT99141 芯片 ID 和 SCCB/I2C 地址                                                        */
/*   数据手册：0x3000 = Chip_Version_H，复位值 0x14                                        */
/*            0x3001 = Chip_Version_L，复位值 0x10                                         */
/*   组合 ID = 0x1410                                                                        */
/*   SCCB 8 位写地址 0x54，对应 7 位地址 0x2A（HAL_I2C 使用 7 位地址）                     */
/******************************************************************************************/
#define NT99141_ID          0x1410U    /* NT99141 芯片 ID */
#define NT99141_ADDR_8BIT   0x54U      /* 8 位写地址（仅供阅读参考） */
#define NT99141_ADDR_7BIT   0x2AU      /* HAL_I2C 需要的 7 位地址 */

extern uint8_t g_nt99141_addr;        /* 实际检测到的 7 位 SCCB/I2C 地址 */

/* NT99141 关键寄存器地址 */
#define NT99141_CHIPIDH     0x3000U    /* 芯片 ID 高字节 */
#define NT99141_CHIPIDL     0x3001U    /* 芯片 ID 低字节 */

/* 输出格式和同步极性控制 */
#define NT99141_FORMAT      0x32F0U    /* 输出格式：高 4 位 0=YCbCr，1=RGB565，7=JPEG；低 2 位控制字节序 */
#define NT99141_POL_CTRL    0x3024U    /* PCLK / HSYNC / VSYNC 极性控制 */

/* 传感器窗口和时序寄存器，见数据手册 14.1 */
#define NT99141_X_START_H   0x3002U
#define NT99141_X_START_L   0x3003U
#define NT99141_Y_START_H   0x3004U
#define NT99141_Y_START_L   0x3005U
#define NT99141_X_END_H     0x3006U
#define NT99141_Y_END_L     0x3009U
#define NT99141_LINE_LEN_H  0x300AU
#define NT99141_LINE_LEN_L  0x300BU
#define NT99141_FRAME_LEN_H 0x300CU
#define NT99141_FRAME_LEN_L 0x300DU
#define NT99141_X_OUTPUT_H  0x300EU
#define NT99141_X_OUTPUT_L  0x300FU
#define NT99141_Y_OUTPUT_H  0x3010U
#define NT99141_Y_OUTPUT_L  0x3011U

/* SOC 缩放器寄存器，见数据手册 14.8 */
#define NT99141_SCALER_X_H  0x32E0U
#define NT99141_SCALER_X_L  0x32E1U
#define NT99141_SCALER_Y_H  0x32E2U
#define NT99141_SCALER_Y_L  0x32E3U
#define NT99141_HSC_I       0x32E4U
#define NT99141_HSC_F       0x32E5U
#define NT99141_VSC_I       0x32E6U
#define NT99141_VSC_F       0x32E7U

/* 寄存器读写接口（基于硬件 I2C2 的 SCCB） */
uint8_t nt99141_read_reg(uint16_t reg);
uint8_t nt99141_write_reg(uint16_t reg, uint8_t data);

/* 传感器初始化和输出格式配置 */
uint8_t nt99141_init(void);
void nt99141_rgb565_mode(void);
void nt99141_jpeg_mode(void);

/* 图像测试和图像参数控制 */
void nt99141_test_pattern(uint8_t mode);
void nt99141_brightness(uint8_t bright);
void nt99141_contrast(uint8_t contrast);
void nt99141_exposure(uint8_t exposure);
void nt99141_light_mode(uint8_t mode);
void nt99141_color_saturation(uint8_t sat);
void nt99141_sharpness(uint8_t sharp);
void nt99141_special_effects(uint8_t eft);

uint8_t nt99141_outsize_set(uint16_t offx, uint16_t offy, uint16_t width, uint16_t height);

#ifdef __cplusplus
}
#endif

#endif
