#ifndef __CAMERA_DISPLAY_H
#define __CAMERA_DISPLAY_H

#include <stdint.h>
#include "nt99141_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAMERA_DISPLAY_WIDTH     320U
#define CAMERA_DISPLAY_HEIGHT    240U

/**
 * @brief  初始化 NT99141，并启动 RGB565 图像显示
 * @note   调用前必须完成系统时钟、MPU 和 LCD 初始化。
 * @retval 0: 成功；负数: 初始化失败
 */
int camera_display_start(void);

/**
 * @brief  切换相机输出尺寸，并自动更新DMA和中心裁剪参数
 * @param  size: 320x240、640x480或800x600
 * @note   LCD显示区始终保持320x240。
 * @retval 0: 成功；负数: 切换失败
 */
int camera_display_set_size(nt99141_size_t size);

/**
 * @brief  返回当前相机输出尺寸
 */
nt99141_size_t camera_display_get_size(void);

/**
 * @brief  停止相机采集和显示 DMA
 */
void camera_display_stop(void);

#ifdef __cplusplus
}
#endif

#endif
