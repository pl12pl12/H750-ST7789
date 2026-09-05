/**
 ****************************************************************************************************
 * @file        main.c
 * @brief       使用 NT99141 板卡库显示相机画面
 ****************************************************************************************************
 */

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/MPU/mpu.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/CAMERA_LIB/camera_display.h"

int main(void)
{
    sys_stm32_clock_init(240, 2, 2, 4); /* CPU 480MHz */
    delay_init(480);
    mpu_memory_protection();

    lcd_init();
    lcd_display_dir(1);                 /* 800x480 横屏 */
    lcd_clear(BLACK);                   /* 相机窗口外围保持黑色 */

    if (camera_display_start() != 0)
    {
        /* 初始化失败时保持黑屏。 */
        while (1)
        {
        }
    }

    while (1)
    {
        /* 相机数据由DCMI和DMA中断持续接收并显示。 */
    }
}
