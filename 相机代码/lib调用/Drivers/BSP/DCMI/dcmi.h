/**
 ****************************************************************************************************
 * @file        dcmi.h
 * @author      正点原子团队，当前工程已做 NT99141 适配
 * @version     V1.0
 * @date        2020-04-03
 * @brief       STM32H750 DCMI 摄像头接口驱动头文件
 ****************************************************************************************************
 */

#ifndef _DCMI_H
#define _DCMI_H

#include "./SYSTEM/sys/sys.h"


/* DCMI DMA 接收完成回调函数，由上层显示模块赋值 */
extern void (*dcmi_rx_callback)(void);
/* DCMI完整帧回调；RGB诊断用它记录VSYNC边界，未设置时沿用旧YUV同步函数。 */
extern void (*dcmi_frame_callback)(void);
extern volatile uint8_t g_dcmi_resync_request;  /* DCMI异常后的重同步请求 */
extern volatile uint32_t g_dcmi_ovr_count;      /* DCMI FIFO溢出计数 */
extern volatile uint32_t g_dcmi_err_count;      /* DCMI同步错误计数 */
extern volatile uint32_t g_dcmi_dma_err_count;  /* DCMI接收DMA错误计数 */
extern uint8_t g_ov_frame;                      /* 帧计数 */

/* 基础接口 */
void dcmi_init(void);
void dcmi_stop(void);
void dcmi_start(void);
void dcmi_dma_init(uint32_t mem0addr, uint32_t mem1addr, uint16_t memsize, uint8_t memblen, uint8_t meminc);

/* 串口调试接口 */
void dcmi_cr_set(uint8_t pclk, uint8_t hsync, uint8_t vsync);
void dcmi_set_window(uint16_t sx, uint16_t sy, uint16_t width, uint16_t height);

#endif
