/**
 ****************************************************************************************************
 * @file        camera_yuv.h
 * @brief       NT99141 YUV422 软件转 RGB565 显示接口
 ****************************************************************************************************
 */

#ifndef __CAMERA_YUV_H
#define __CAMERA_YUV_H

#include "./SYSTEM/sys/sys.h"

/**
 * @brief       启动 NT99141 YUV422 软件转 RGB565 显示测试
 * @note        KEY0 切换 0x32F0 的 YUV 字节序，KEY1 调整软件饱和度。
 */
void camera_yuv_test(void);

/**
 * @brief       重启当前 YUV422 显示流
 * @note        通过 USMART 串口修改相机寄存器后，可以调用该函数重新同步 DCMI 和 LCD 写窗口。
 */
void camera_yuv_restart(void);

/**
 * @brief       camera_yuv_restart() 的短命令别名，方便 USMART 串口输入
 */
void yuv_restart(void);

/**
 * @brief       DCMI 帧中断调用的帧同步函数
 * @note        dcmi.c 仍然调用旧函数名 jpeg_data_process()，这里保留符号名，
 *              但功能已经不是 JPEG，而是每帧复位 YUV 流式 LCD 写窗口。
 */
void jpeg_data_process(void);

#endif
