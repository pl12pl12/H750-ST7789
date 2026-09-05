/**
 ****************************************************************************************************
 * @file        nt99141.h
 * @author      NT99141 Driver，基于正点原子 OV5640 驱动适配
 * @version     V1.0
 * @date        2024-06-09
 * @brief       NT99141 摄像头驱动头文件
 ****************************************************************************************************
 */

#ifndef _NT99141_H
#define _NT99141_H

#include "./SYSTEM/sys/sys.h"
#include "./BSP/OV5640/sccb.h"

/******************************************************************************************/
/* PWDN / RESET 引脚定义：本开发板上沿用 OV5640 摄像头接口的引脚 */

#define NT_PWDN_GPIO_PORT               GPIOC
#define NT_PWDN_GPIO_PIN                SYS_GPIO_PIN4
#define NT_PWDN_GPIO_CLK_ENABLE()       do{ RCC->AHB4ENR |= 1 << 2; }while(0)   /* 使能 GPIOC 时钟 */

#define NT_RESET_GPIO_PORT              GPIOA
#define NT_RESET_GPIO_PIN               SYS_GPIO_PIN7
#define NT_RESET_GPIO_CLK_ENABLE()      do{ RCC->AHB4ENR |= 1 << 0; }while(0)   /* 使能 GPIOA 时钟 */

/******************************************************************************************/

/* IO 控制宏 */
#define NT99141_PWDN(x)     sys_gpio_pin_set(NT_PWDN_GPIO_PORT, NT_PWDN_GPIO_PIN, x)    /* PWDN 电源控制信号 */
#define NT99141_RST(x)      sys_gpio_pin_set(NT_RESET_GPIO_PORT, NT_RESET_GPIO_PIN, x)  /* RESET 复位信号 */

/* NT99141 芯片 ID 和 SCCB/I2C 地址
 * 数据手册：0x3000 = Chip_Version_H，复位值 0x14
 *          0x3001 = Chip_Version_L，复位值 0x10
 * 组合 ID = 0x1410
 */
#define NT99141_ID          0x1410      /* NT99141 芯片 ID */
#define NT99141_ADDR_DEF    0x54        /* 默认 8 位写地址，7 位地址为 0x2A */
extern uint8_t g_nt99141_addr;          /* 实际检测到的 SCCB/I2C 地址 */

/* NT99141 关键寄存器地址 */
#define NT99141_CHIPIDH     0x3000      /* 芯片 ID 高字节 */
#define NT99141_CHIPIDL     0x3001      /* 芯片 ID 低字节 */
#define NT99141_SENSOR_Y_END_H  0x3008  /* 传感器阵列 Y 结束地址高位，不是 bank select */

/* 输出格式和同步极性控制 */
#define NT99141_FORMAT      0x32F0      /* 输出格式：高 4 位 0=YCbCr，1=RGB565，7=JPEG；低 2 位控制字节序 */
#define NT99141_POL_CTRL    0x3024      /* PCLK / HSYNC / VSYNC 极性控制 */

/* 传感器窗口和时序寄存器，见数据手册 14.1 */
#define NT99141_X_START_H   0x3002
#define NT99141_X_START_L   0x3003
#define NT99141_Y_START_H   0x3004
#define NT99141_Y_START_L   0x3005
#define NT99141_X_END_H     0x3006
#define NT99141_X_END_L     0x3007
#define NT99141_Y_END_H     0x3008
#define NT99141_Y_END_L     0x3009
#define NT99141_LINE_LEN_H  0x300A
#define NT99141_LINE_LEN_L  0x300B
#define NT99141_FRAME_LEN_H 0x300C
#define NT99141_FRAME_LEN_L 0x300D
#define NT99141_X_OUTPUT_H  0x300E
#define NT99141_X_OUTPUT_L  0x300F
#define NT99141_Y_OUTPUT_H  0x3010
#define NT99141_Y_OUTPUT_L  0x3011

/* SOC 缩放器寄存器，见数据手册 14.8 */
#define NT99141_SCALER_X_H  0x32E0
#define NT99141_SCALER_X_L  0x32E1
#define NT99141_SCALER_Y_H  0x32E2
#define NT99141_SCALER_Y_L  0x32E3
#define NT99141_HSC_I       0x32E4
#define NT99141_HSC_F       0x32E5
#define NT99141_VSC_I       0x32E6
#define NT99141_VSC_F       0x32E7

/* 寄存器读写接口 */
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

#endif
