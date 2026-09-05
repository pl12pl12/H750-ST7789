 1. 功能范围
输出相机 XCLK，默认 `20MHz`。
控制相机 `PWDN` 和 `RESET`。
软件 SCCB 读写 NT99141 寄存器。
初始化 DCMI/DVP 相关 GPIO。
配置 NT99141 RGB565 输出。
支持 `320x240`、`640x480`、`800x600` 三档输出尺寸。
RGB565 `F10/F11/F12/F13` 四种 `0x32F0` 输出格式。
自动曝光、自动白平衡、饱和度、锐化。

未实现：
配置 DMA。
配置 DCMI 中断。
分配图像缓冲区。


2. 最小调用示例

Keil 工程需要加入：
include/nt99141_config.h
include/nt99141_stm32h750.h
lib/ARMCC5/nt99141_stm32h750_board.lib

最小初始化：
#include "nt99141_stm32h750.h"

void camera_init(void)
{
    nt99141_board_config_t cfg;

    cfg = nt99141_board_config_default();

    /* 按需要修改画面参数。 */
    cfg.sensor.size = NT99141_SIZE_320X240;
    cfg.sensor.format = NT99141_RGB565_F11;

    /* 初始化 XCLK、PWDN/RESET、SCCB、相机寄存器和 DCMI GPIO。 */
    if (nt99141_board_init(&cfg) != NT99141_OK)
    {
        /* 初始化失败 */
    }
}


nt99141_board_init()` 成功后，应用层再启动自己的 DMA、DCMI 中断和 LCD 写屏流程。

 3. 画面和时钟配置函数


常用可填参数：

cfg.xclk_hz = 20000000UL;                 /* 目标 XCLK，单位 Hz。 */

cfg.sensor.size = NT99141_SIZE_320X240;   /* 320x240 */
cfg.sensor.size = NT99141_SIZE_640X480;   /* 640x480 */
cfg.sensor.size = NT99141_SIZE_800X600;   /* 800x600 */

cfg.sensor.format = NT99141_RGB565_F10;
cfg.sensor.format = NT99141_RGB565_F11;   /* 当前推荐默认值 */
cfg.sensor.format = NT99141_RGB565_F12;
cfg.sensor.format = NT99141_RGB565_F13;

cfg.sensor.auto_exposure = 1U;            /* 1 开启，0 关闭 */
cfg.sensor.auto_white_balance = 1U;       /* 1 开启，0 关闭 */
cfg.sensor.saturation = 3U;               /* 0~6，中间值 3 */
cfg.sensor.sharpness = 4U;                /* 0~8，轻锐化 4 */



时钟说明：
cfg.xclk_hz
这里填写的是最终希望输出给相机的 XCLK 频率，例如 `20000000UL` 表示 `20MHz`。库内部会根据 `tim1_clock_hz` 计算 TIM1 输出，不需要应用层再手动配置 TIM1。

4. 单片机固定引脚

XCLK        PA8 / TIM1_CH1
RESET       PA7
PWDN        PC4
SCCB SCL    PB10
SCCB SDA    PB11

DCMI_HSYNC  PA4
DCMI_PCLK   PA6
DCMI_VSYNC  PB7
DCMI_D0     PC6
DCMI_D1     PC7
DCMI_D2     PC8
DCMI_D3     PC9
DCMI_D4     PC11
DCMI_D5     PD3
DCMI_D6     PB8
DCMI_D7     PB9


5. 相机显示示例

../相机显示示例/MDK-ARM/camera_lib_display.uvprojx

该工程直接链接本目录下的 ARMCC5 库，演示 320x240 RGB565 图像经
DCMI、DMA1 双缓冲写入实验31同款 FSMC/8080 LCD。


