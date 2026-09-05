#ifndef NT99141_STM32H750_H
#define NT99141_STM32H750_H

#include <stdint.h>
#include "nt99141_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NT99141_STM32H750_DEFAULT_CORE_CLOCK_HZ  480000000UL
#define NT99141_STM32H750_DEFAULT_TIM1_CLOCK_HZ  240000000UL
#define NT99141_STM32H750_DEFAULT_XCLK_HZ          20000000UL

typedef struct
{
    nt99141_config_t sensor;
    uint32_t core_clock_hz;       /* CPU 时钟，供 DWT 延时换算。 */
    uint32_t tim1_clock_hz;       /* TIM1 输入时钟。 */
    uint32_t xclk_hz;             /* PA8 输出给相机的 XCLK。 */
    uint8_t pclk_rising_edge;     /* 1=DCMI 在 PCLK 上升沿采样。 */
    uint8_t hsync_high_active;    /* 0=HSYNC/HREF 低有效。 */
    uint8_t vsync_high_active;    /* 0=VSYNC 低有效。 */
} nt99141_board_config_t;

/* 返回当前板卡推荐配置：480MHz CPU、240MHz TIM1、20MHz XCLK。 */
nt99141_board_config_t nt99141_board_config_default(void);

/*
 * 完整初始化：DWT 延时、XCLK、PWDN/RESET、软件 SCCB、相机寄存器和 DCMI GPIO。
 * 成功后 DCMI 外设已使能但未开始捕获，DMA 和中断仍由应用层配置。
 */
int nt99141_board_init(const nt99141_board_config_t *config);

int nt99141_xclk_init(uint32_t tim1_clock_hz, uint32_t xclk_hz);
void nt99141_power_reset(void);
void nt99141_sccb_init(void);
void nt99141_dcmi_init(uint8_t pclk_rising_edge,
                       uint8_t hsync_high_active,
                       uint8_t vsync_high_active);
void nt99141_dcmi_start(void);
void nt99141_dcmi_stop(void);
uint32_t nt99141_get_xclk_hz(void);

#ifdef __cplusplus
}
#endif

#endif
