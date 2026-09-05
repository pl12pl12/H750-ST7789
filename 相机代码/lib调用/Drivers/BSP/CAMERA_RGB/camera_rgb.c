/**
 ****************************************************************************************************
 * @file        camera_rgb.c
 * @brief       NT99141 RGB565 直出诊断
 *
 * 数据路径：
 *   NT99141 RGB565 -> DVP/DCMI -> 32位DMA双缓冲
 *                  -> STM32明确拆成两个16位RGB565像素 -> LCD GRAM
 *
 * 与早期版本的区别：
 *   早期版本让DMA把32位DCMI_DR直接写到16位LCD_RAM，无法确认DMA到底如何拆分两个像素。
 *   当前版本先按32位完整接收，再由代码明确选择高低字节顺序，因此能够把相机格式问题
 *   与STM32/LCD字节顺序问题分开诊断。
 ****************************************************************************************************
 */

#include <stdio.h>
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/KEY/key.h"
#include "./BSP/DCMI/dcmi.h"
#include "./BSP/NT99141/nt99141.h"
#include "./BSP/USART2/usart2.h"
#include "./BSP/CAMERA_RGB/camera_rgb.h"

#define RGB_WIDTH               320U
#define RGB_HEIGHT              240U
#define RGB_DMA_BUFFER_WORDS    1920U
#define RGB_PROBE_COUNT         8U
#define RGB_SHARPNESS_LEVEL     4U
#define RGB_CPU_CLOCK_HZ        480000000ULL
#define RANGE_CURSOR_Y          (RGB_HEIGHT / 2U)
#define RANGE_CURSOR_HALF_LEN   18U
#define RANGE_CURSOR_HALF_WIDTH 1U
#define RANGE_CURSOR_STEP       5U

/*
 * camera_yuv.c 的双缓冲占用 SRAM4 0x38000000~0x38009FFF。
 * RGB诊断缓冲紧接其后，占用0x3800A000~0x3800DBFF，不额外挤占主SRAM。
 */
#if !(__ARMCC_VERSION >= 6010050)
static uint32_t g_rgb_dcmi_buf[2][RGB_DMA_BUFFER_WORDS] __attribute__((at(0x3800A000)));
#else
static uint32_t g_rgb_dcmi_buf[2][RGB_DMA_BUFFER_WORDS]
    __attribute__((section(".bss.ARM.__at_0x3800A000")));
#endif

static volatile uint16_t g_rgb_chunk = 0;
static volatile uint8_t g_rgb_frame_irq = 0;
static volatile uint8_t g_rgb_wait_frame = 0;
static volatile uint8_t g_rgb_probe_request = 0;
static volatile uint8_t g_rgb_probe_ready = 0;
static volatile uint8_t g_rgb_recover_request = 0;
static volatile uint32_t g_rgb_recover_count = 0;
static volatile uint32_t g_rgb_lcd_frame_count = 0; /* LCD 已完整写完的总帧数 */
static volatile uint16_t g_rgb_lcd_frame_lines = 0; /* 当前 LCD 帧已写完的行数 */

static uint16_t g_rgb_xoffset = 0;
static uint16_t g_rgb_yoffset = 0;
static uint16_t g_rgb_input_width = RGB_WIDTH;
static uint16_t g_rgb_input_height = RGB_HEIGHT;
static uint16_t g_rgb_crop_xoffset = 0;
static uint16_t g_rgb_crop_yoffset = 0;
static uint16_t g_rgb_chunk_lines = 12U;
static uint16_t g_rgb_chunk_words = RGB_DMA_BUFFER_WORDS;
static uint16_t g_rgb_frame_chunks = RGB_HEIGHT / 12U;
static uint8_t g_rgb_format = 0x11;
static uint8_t g_rgb_lsb_first = 0;
static uint8_t g_rgb_test_pattern = 0;
static volatile uint16_t g_range_cursor_x = RGB_WIDTH / 2U;
static uint8_t g_rgb_probe_byte0[RGB_PROBE_COUNT];
static uint8_t g_rgb_probe_byte1[RGB_PROBE_COUNT];
static uint32_t g_rgb_lcd_fps_last_cycles = 0;
static uint32_t g_rgb_lcd_fps_last_frames = 0;

static const uint8_t g_rgb_formats[] = {0x10, 0x11, 0x12, 0x13};
/*
 * 第一档由相机直接输出320x240；后两档从较大画面中心裁出320x240。
 */
static const uint16_t g_rgb_input_widths[] = {320U, 640U, 800U};
static const uint16_t g_rgb_input_heights[] = {240U, 480U, 600U};
static const uint16_t g_rgb_input_chunk_lines[] = {12U, 6U, 4U};
static const uint8_t g_rgb_scaler_settings[][8] =
{
    {0x01, 0x40, 0x00, 0xF0, 0x02, 0x00, 0x02, 0x00}, /* 320x240 */
    {0x02, 0x80, 0x01, 0xE0, 0x00, 0x80, 0x00, 0x80}, /* 640x480 */
    {0x03, 0x20, 0x02, 0x58, 0x00, 0x33, 0x00, 0x33}  /* 800x600 */
};

/**
 * @brief       将相机画面中心的像素替换成红色测距光标
 */
static uint16_t camera_rgb_overlay_range_cursor(uint16_t pixel,
                                                uint16_t x,
                                                uint16_t y)
{
    uint8_t on_horizontal;
    uint8_t on_vertical;
    uint16_t cursor_x = g_range_cursor_x;

    on_horizontal =
        (y >= (RANGE_CURSOR_Y - RANGE_CURSOR_HALF_WIDTH)) &&
        (y <= (RANGE_CURSOR_Y + RANGE_CURSOR_HALF_WIDTH)) &&
        (x >= (cursor_x - RANGE_CURSOR_HALF_LEN)) &&
        (x <= (cursor_x + RANGE_CURSOR_HALF_LEN));

    on_vertical =
        (x >= (cursor_x - RANGE_CURSOR_HALF_WIDTH)) &&
        (x <= (cursor_x + RANGE_CURSOR_HALF_WIDTH)) &&
        (y >= (RANGE_CURSOR_Y - RANGE_CURSOR_HALF_LEN)) &&
        (y <= (RANGE_CURSOR_Y + RANGE_CURSOR_HALF_LEN));

    return (on_horizontal || on_vertical) ? RED : pixel;
}

/**
 * @brief       处理测距串口命令
 * @note        USART2/PA3接收ASCII字符：'1'左移，'2'右移。
 *              命令在主循环处理，不占用相机DMA中断时间。
 */
static void camera_rgb_process_cursor_command(void)
{
    uint8_t command;
    uint16_t cursor_x;

    while (usart2_read_byte(&command))
    {
        cursor_x = g_range_cursor_x;

        if (command == '1')
        {
            if (cursor_x > (RANGE_CURSOR_HALF_LEN + RANGE_CURSOR_STEP))
            {
                cursor_x -= RANGE_CURSOR_STEP;
            }
            else
            {
                cursor_x = RANGE_CURSOR_HALF_LEN;
            }
        }
        else if (command == '2')
        {
            if (cursor_x + RANGE_CURSOR_HALF_LEN + RANGE_CURSOR_STEP < RGB_WIDTH)
            {
                cursor_x += RANGE_CURSOR_STEP;
            }
            else
            {
                cursor_x = RGB_WIDTH - 1U - RANGE_CURSOR_HALF_LEN;
            }
        }
        else
        {
            continue;
        }

        g_range_cursor_x = cursor_x;
        printf("Range cursor: command=%c x=%u\r\n", command, cursor_x);
    }
}

/**
 * @brief       DCMI帧中断回调
 * @note        这里只记录边界，LCD窗口在DMA块回调中复位，避免中断与最后一个块发生竞争。
 */
static void camera_rgb_frame_callback(void)
{
    g_rgb_frame_irq = 1;
}

/**
 * @brief       复位LCD写窗口
 */
static void camera_rgb_reset_lcd_window(void)
{
    lcd_set_window(g_rgb_xoffset, g_rgb_yoffset, RGB_WIDTH, RGB_HEIGHT);
    lcd_write_ram_prepare();
    g_rgb_lcd_frame_lines = 0;
}

/**
 * @brief       打开 DWT 周期计数器，用于统计 LCD 实际写完帧率
 */
static void camera_rgb_lcd_fps_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    g_rgb_lcd_fps_last_cycles = DWT->CYCCNT;
    g_rgb_lcd_fps_last_frames = g_rgb_lcd_frame_count;
}

/**
 * @brief       记录 LCD 已经写完的显示行数，满 240 行记为一帧
 * @param       line_count: 本次实际写入 LCD 的行数
 */
static void camera_rgb_lcd_frame_record(uint16_t line_count)
{
    g_rgb_lcd_frame_lines += line_count;

    if (g_rgb_lcd_frame_lines >= RGB_HEIGHT)
    {
        g_rgb_lcd_frame_count++;
        g_rgb_lcd_frame_lines = 0;
    }
}

/**
 * @brief       每秒打印一次 LCD 实际完成帧率
 * @note        这里统计的是 LCD 写满 320x240 后的帧数，不是 DCMI VSYNC 帧数。
 */
static void camera_rgb_lcd_fps_print(void)
{
    uint32_t now_cycles;
    uint32_t frame_count;
    uint32_t frame_delta;
    uint32_t elapsed_cycles;
    uint32_t fps_x10;

    now_cycles = DWT->CYCCNT;
    elapsed_cycles = now_cycles - g_rgb_lcd_fps_last_cycles;

    if (elapsed_cycles < (uint32_t)RGB_CPU_CLOCK_HZ)
    {
        return;
    }

    __disable_irq();
    frame_count = g_rgb_lcd_frame_count;
    __enable_irq();

    frame_delta = frame_count - g_rgb_lcd_fps_last_frames;
    fps_x10 = (uint32_t)(((uint64_t)frame_delta * RGB_CPU_CLOCK_HZ * 10ULL) /
                         (uint64_t)elapsed_cycles);

    g_rgb_lcd_fps_last_cycles = now_cycles;
    g_rgb_lcd_fps_last_frames = frame_count;

    printf("LCD done: fps=%lu.%lu frames=%lu recover=%lu ovr=%lu err=%lu\r\n",
           fps_x10 / 10U, fps_x10 % 10U,
           frame_count, g_rgb_recover_count,
           g_dcmi_ovr_count, g_dcmi_err_count);
}

/**
 * @brief       从DCMI数据块中裁出需要的行和列并写入LCD
 * @param       src: DCMI DMA接收缓冲
 * @param       line_start: 当前DMA块中第一条有效行
 * @param       line_count: 当前DMA块中需要写入LCD的行数
 * @param       output_y: 第一条有效行在320x240显示窗口中的Y坐标
 * @note        一个32位字包含两个RGB565像素，按0x32F0 bit0处理字节顺序。
 */
static void camera_rgb_write_crop_to_lcd(const uint32_t *src,
                                         uint16_t line_start,
                                         uint16_t line_count,
                                         uint16_t output_y)
{
    uint16_t line;
    uint16_t x;
    const uint32_t *line_src;
    uint32_t word;
    uint16_t pixel0;
    uint16_t pixel1;
    uint16_t y;
    uint8_t cursor_lines =
        ((output_y + line_count - 1U) >=
         (RANGE_CURSOR_Y - RANGE_CURSOR_HALF_LEN)) &&
        (output_y <= (RANGE_CURSOR_Y + RANGE_CURSOR_HALF_LEN));

    for (line = 0; line < line_count; line++)
    {
        line_src = src +
                   (uint32_t)(line_start + line) * (g_rgb_input_width / 2U) +
                   (g_rgb_crop_xoffset / 2U);
        y = output_y + line;

        for (x = 0; x < RGB_WIDTH; x += 2U)
        {
            word = line_src[x / 2U];

            if (g_rgb_lsb_first)
            {
                /* 相机先输出低字节，每个16位半字已经是MCU需要的像素值。 */
                pixel0 = (uint16_t)(word & 0x0000FFFFU);
                pixel1 = (uint16_t)((word >> 16) & 0x0000FFFFU);
            }
            else
            {
                /* 相机先输出高字节，交换每个RGB565像素内部的两个字节。 */
                pixel0 = (uint16_t)(((word & 0x000000FFU) << 8) |
                                    ((word & 0x0000FF00U) >> 8));
                pixel1 = (uint16_t)(((word & 0x00FF0000U) >> 8) |
                                    ((word & 0xFF000000U) >> 24));
            }

            if (cursor_lines)
            {
                pixel0 = camera_rgb_overlay_range_cursor(pixel0, x, y);
                pixel1 = camera_rgb_overlay_range_cursor(pixel1, x + 1U, y);
            }

            LCD->LCD_RAM = pixel0;
            LCD->LCD_RAM = pixel1;
        }
    }
}

/**
 * @brief       从裁剪画面中心行的8个等距位置保存原始字节
 * @note        source_line是该中心行在当前DMA块内的行号。
 */
static void camera_rgb_capture_probe(const uint32_t *src, uint16_t source_line)
{
    uint32_t i;
    uint32_t x;
    uint32_t word;
    uint32_t word_index;

    for (i = 0; i < RGB_PROBE_COUNT; i++)
    {
        x = 20U + i * 40U;
        word_index = (uint32_t)source_line * (g_rgb_input_width / 2U) +
                     (g_rgb_crop_xoffset + x) / 2U;
        word = src[word_index];

        g_rgb_probe_byte0[i] = (uint8_t)(word & 0xFFU);
        g_rgb_probe_byte1[i] = (uint8_t)((word >> 8) & 0xFFU);
    }

    g_rgb_probe_request = 0;
    g_rgb_probe_ready = 1;
}

/**
 * @brief       DCMI DMA块完成回调
 */
static void camera_rgb_dma_callback(void)
{
    uint32_t *src;
    uint16_t chunk_start_line;
    uint16_t chunk_end_line;
    uint16_t crop_end_line;
    uint16_t line_start;
    uint16_t line_count;
    uint16_t output_y;
    uint16_t probe_source_line;

    if (g_rgb_recover_request) return;

    if (g_dcmi_resync_request)
    {
        g_dcmi_resync_request = 0;
        g_rgb_wait_frame = 1;
        g_rgb_chunk = 0;
        g_rgb_frame_irq = 0;
        g_rgb_recover_count++;
        g_rgb_recover_request = 1;
        return;
    }

    if (g_rgb_wait_frame)
    {
        if (!g_rgb_frame_irq) return;

        g_rgb_wait_frame = 0;
        g_rgb_frame_irq = 0;
        g_rgb_chunk = 0;
        camera_rgb_reset_lcd_window();
    }

    /*
     * VSYNC在最后一个DMA块完成前到达，说明当前块可能跨越两帧。
     * 丢弃这个边界块，避免两幅画面拼接或整幅图横向漂移。
     */
    if (g_rgb_frame_irq && (g_rgb_chunk < (g_rgb_frame_chunks - 1U)))
    {
        /* 当前块位置已无法确认，等下一个完整帧再恢复，不把后续块误当第0块。 */
        g_rgb_chunk = 0;
        g_rgb_wait_frame = 1;
        g_rgb_frame_irq = 0;
        g_rgb_recover_count++;
        g_rgb_recover_request = 1;
        return;
    }

    if (g_rgb_chunk >= g_rgb_frame_chunks)
    {
        g_rgb_wait_frame = 1;
        return;
    }

    /* CT位指向DMA当前正在写的缓冲，因此已完成的是另一个缓冲。 */
    src = (DMA1_Stream1->CR & (1U << 19)) ?
          &g_rgb_dcmi_buf[0][0] : &g_rgb_dcmi_buf[1][0];

    chunk_start_line = g_rgb_chunk * g_rgb_chunk_lines;
    chunk_end_line = chunk_start_line + g_rgb_chunk_lines;
    crop_end_line = g_rgb_crop_yoffset + RGB_HEIGHT;
    probe_source_line = g_rgb_crop_yoffset + RGB_HEIGHT / 2U;

    if ((chunk_end_line > g_rgb_crop_yoffset) &&
        (chunk_start_line < crop_end_line))
    {
        /* 只读取中心裁剪区域对应的DMA块，跳过的上下区域无需处理缓存。 */
        SCB_InvalidateDCache_by_Addr(src, g_rgb_chunk_words * 4U);

        if (g_rgb_probe_request &&
            (probe_source_line >= chunk_start_line) &&
            (probe_source_line < chunk_end_line))
        {
            camera_rgb_capture_probe(
                src, (uint16_t)(probe_source_line - chunk_start_line));
        }

        line_start = (chunk_start_line < g_rgb_crop_yoffset) ?
                     (uint16_t)(g_rgb_crop_yoffset - chunk_start_line) : 0U;
        line_count = (chunk_end_line > crop_end_line) ?
                     (uint16_t)(crop_end_line - chunk_start_line - line_start) :
                     (uint16_t)(g_rgb_chunk_lines - line_start);
        output_y = (uint16_t)(chunk_start_line + line_start - g_rgb_crop_yoffset);

        camera_rgb_write_crop_to_lcd(src, line_start, line_count, output_y);
        camera_rgb_lcd_frame_record(line_count);

    }

    g_rgb_chunk++;

    if (g_rgb_frame_irq)
    {
        g_rgb_chunk = 0;
        camera_rgb_reset_lcd_window();
        g_rgb_frame_irq = 0;
    }
    else if (g_rgb_chunk >= g_rgb_frame_chunks)
    {
        g_rgb_wait_frame = 1;
    }
}

/**
 * @brief       配置NT99141 RGB565输出格式
 * @param       format: 0x10~0x13
 *
 * 0x10: RGB565，高字节先输出
 * 0x11: RGB565，低字节先输出
 * 0x12: RGB565，红蓝交换，高字节先输出
 * 0x13: RGB565，红蓝交换，低字节先输出
 */
static void camera_rgb_apply_format(uint8_t format)
{
    /* 白平衡、Gamma、CCM、饱和度等已由 RGB565 参考表配置。
     * 按键切换时只改变输出字节/红蓝排列，避免覆盖参考表参数。 */
    nt99141_write_reg(0x32F0, format);
    nt99141_write_reg(0x3060, 0x01);

    /* 只保留关键状态，减少串口阻塞和SCCB回读时间。 */
    printf("RGB565 format: 32F0=%02X 3201=%02X\r\n",
           nt99141_read_reg(0x32F0), nt99141_read_reg(0x3201));
}

/**
 * @brief       设置相机采集尺寸和中心裁剪参数
 * @param       width: 相机输出宽度，支持320、640、800
 * @param       height: 相机输出高度，支持240、480、600
 * @param       chunk_lines: 每个DMA块包含的完整行数
 */
static void camera_rgb_set_input_size(uint16_t width,
                                      uint16_t height,
                                      uint16_t chunk_lines)
{
    g_rgb_input_width = width;
    g_rgb_input_height = height;
    g_rgb_crop_xoffset = (width > RGB_WIDTH) ? (width - RGB_WIDTH) / 2U : 0U;
    g_rgb_crop_yoffset = (height > RGB_HEIGHT) ? (height - RGB_HEIGHT) / 2U : 0U;
    g_rgb_crop_xoffset &= 0xFFFEU;       /* RGB565每两个像素组成一个32位DMA字 */
    g_rgb_chunk_lines = chunk_lines;
    g_rgb_chunk_words = (uint16_t)((uint32_t)width * chunk_lines / 2U);
    g_rgb_frame_chunks = height / chunk_lines;

    printf("RGB565 size: camera=%ux%u crop=(%u,%u) lcd=%ux%u "
           "chunk=%u lines/%u words/%u blocks\r\n",
           width, height, g_rgb_crop_xoffset, g_rgb_crop_yoffset,
           RGB_WIDTH, RGB_HEIGHT, chunk_lines,
           g_rgb_chunk_words, g_rgb_frame_chunks);
}

/**
 * @brief       快速切换相机输出尺寸
 * @param       size_index: 0=320x240，1=640x480，2=800x600
 * @note        三档模式共用相同HTS/VTS和颜色链路，只更新有差异的读出窗口
 *              与0x32E0~0x32E7缩放寄存器，避免完整配置和逐项回读。
 */
static void camera_rgb_apply_input_size_fast(uint8_t size_index)
{
    uint8_t i;

    /* 三档均使用960x720读出，只改变SOC scaler输出尺寸。 */
    nt99141_write_reg(0x3003, 0xA0);
    nt99141_write_reg(0x3007, 0x5F);
    nt99141_write_reg(0x300E, 0x03);
    nt99141_write_reg(0x300F, 0xC0);

    for (i = 0; i < 8U; i++)
    {
        nt99141_write_reg((uint16_t)(0x32E0U + i),
                          g_rgb_scaler_settings[size_index][i]);
    }

    nt99141_write_reg(0x3060, 0x01);     /* 在下一帧边界加载新尺寸 */
    /*
     * 800x600切回360x240时读出窗口也会改变。
     * 等待超过一个25fps帧周期，让旧尺寸过渡帧完全离开DVP。
     */
    delay_ms(45);
}

/**
 * @brief       重新初始化DMA并启动RGB565流
 * @note        每次切换格式或采集尺寸都重写NDTR和双缓冲地址，
 *              避免沿用半个DMA块造成字节错位。
 */
static void camera_rgb_stream_restart(void)
{
    dcmi_stop();

    g_dcmi_resync_request = 0;
    g_rgb_recover_request = 0;
    g_rgb_chunk = 0;
    g_rgb_frame_irq = 0;
    /* 启动或切换后先丢弃不完整首帧，从下一次VSYNC开始对齐DMA块。 */
    g_rgb_wait_frame = 1;
    g_rgb_probe_request = 1;
    g_rgb_probe_ready = 0;

    dcmi_rx_callback = camera_rgb_dma_callback;
    dcmi_frame_callback = camera_rgb_frame_callback;
    dcmi_dma_init((uint32_t)&g_rgb_dcmi_buf[0][0],
                  (uint32_t)&g_rgb_dcmi_buf[1][0],
                  g_rgb_chunk_words, 2, 1);

    /* 清除停流前遗留的帧/DMA挂起状态，避免旧VSYNC被当成新尺寸首帧。 */
    DCMI->ICR = 0x1FU;
    NVIC_ClearPendingIRQ(DCMI_IRQn);
    NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);

    camera_rgb_reset_lcd_window();
    DMA1_Stream1->CR |= 1U << 0;
    DCMI->CR |= 1U << 0;
}

/**
 * @brief       打印8个采样点的原始RGB565字节
 */
static void camera_rgb_print_probe(void)
{
    uint32_t i;
    uint16_t pixel;

    if (!g_rgb_probe_ready) return;

    g_rgb_probe_ready = 0;
    printf("RGB565 RAW F%02X DIRECT MCU_%s:",
           g_rgb_format,
           g_rgb_lsb_first ? "LSB" : "MSB");

    for (i = 0; i < RGB_PROBE_COUNT; i++)
    {
        if (g_rgb_lsb_first)
        {
            pixel = (uint16_t)(((uint16_t)g_rgb_probe_byte1[i] << 8) |
                               g_rgb_probe_byte0[i]);
        }
        else
        {
            pixel = (uint16_t)(((uint16_t)g_rgb_probe_byte0[i] << 8) |
                               g_rgb_probe_byte1[i]);
        }

        printf(" B%lu=%02X,%02X/%04X", i,
               g_rgb_probe_byte0[i], g_rgb_probe_byte1[i],
               pixel);
    }

    printf("\r\n");
}

/**
 * @brief       更新LCD上的诊断状态
 */
static void camera_rgb_show_status(void)
{
    uint8_t text[48];

    lcd_fill(0, 390, lcddev.width - 1U, 420, BLACK);
    sprintf((char *)text, "F%02X %ux%u PAT:%s",
            g_rgb_format,
            g_rgb_input_width, g_rgb_input_height,
            g_rgb_test_pattern ? "CBAR" : "REAL");
    lcd_show_string(10, 395, lcddev.width - 20U, 16, 16, (char *)text, WHITE);
}

/**
 * @brief       RGB565直出诊断入口
 */
void camera_rgb565_test(void)
{
    uint8_t key;
    uint8_t format_index = 1;             /* 默认进入F11：RGB565低字节先输出 */
    uint8_t size_index = 0;               /* 默认由相机直接输出320x240 */

    g_rgb_xoffset = (lcddev.width > RGB_WIDTH) ? (lcddev.width - RGB_WIDTH) / 2U : 0U;
    g_rgb_yoffset = (lcddev.height > RGB_HEIGHT) ? (lcddev.height - RGB_HEIGHT) / 2U : 0U;

    g_back_color = BLACK;
    lcd_clear(BLACK);
    lcd_show_string(10, 10, lcddev.width - 20U, 16, 16, "NT99141 RGB565 DIRECT TEST", WHITE);
    lcd_show_string(10, 30, lcddev.width - 20U, 16, 16,
                    "KEY0:FMT KEY1:ZOOM KEY_UP:PATTERN", WHITE);

    dcmi_init();
    /*
     * 先加载厂家2017 RGB565参考表，再根据采集模式设置输出尺寸。
     * 640x480和800x600模式只把中心320x240写入LCD。
     */
    nt99141_rgb565_mode();
    camera_rgb_set_input_size(g_rgb_input_widths[size_index],
                              g_rgb_input_heights[size_index],
                              g_rgb_input_chunk_lines[size_index]);
    /* 上电首次配置仍走完整校验路径，保证读出时序可靠。 */
    nt99141_outsize_set(0, 0,
                        g_rgb_input_widths[size_index],
                        g_rgb_input_heights[size_index]);
    nt99141_test_pattern(0);

    g_rgb_format = g_rgb_formats[format_index];
    g_rgb_lsb_first = g_rgb_format & 0x01U;
    g_range_cursor_x = RGB_WIDTH / 2U;
    camera_rgb_apply_format(g_rgb_format);
    /* 恢复此前YUV转RGB版本的默认画面参数，不等待AE/AWB收敛。 */
    nt99141_light_mode(0);               /* 自动白平衡 */
    nt99141_color_saturation(3);         /* 饱和度中档 */
    nt99141_exposure(3);                 /* 曝光目标中档 */
    nt99141_sharpness(RGB_SHARPNESS_LEVEL); /* 锐化等级4 */
    camera_rgb_show_status();

    g_rgb_recover_count = 0;
    g_rgb_lcd_frame_count = 0;
    g_rgb_lcd_frame_lines = 0;
    camera_rgb_lcd_fps_init();
    camera_rgb_stream_restart();

    while (1)
    {
        if (g_dcmi_resync_request || g_rgb_recover_request)
        {
            /* 完整重建DMA的NDTR和双缓冲相位，从下一帧重新对齐。 */
            if (!g_rgb_recover_request) g_rgb_recover_count++;
            g_dcmi_resync_request = 0;
            camera_rgb_stream_restart();
            continue;
        }

        camera_rgb_print_probe();
        camera_rgb_lcd_fps_print();
        camera_rgb_process_cursor_command();
        key = key_scan(0);

        if (key)
        {
            dcmi_stop();

            if (key == KEY0_PRES)
            {
                format_index++;
                if (format_index >= sizeof(g_rgb_formats)) format_index = 0;

                g_rgb_format = g_rgb_formats[format_index];
                /*
                 * 默认让STM32端组字方式与0x32F0 bit0匹配。
                 * 已通过内部彩条确认F10/F11、F12/F13仅存在字节顺序差异。
                 */
                g_rgb_lsb_first = g_rgb_format & 0x01U;
                camera_rgb_apply_format(g_rgb_format);
            }
            else if (key == KEY1_PRES)
            {
                /* 先停旧尺寸数据流，避免DMA回调用新参数解释旧数据块。 */
                dcmi_stop();
                size_index++;
                if (size_index >=
                    (sizeof(g_rgb_input_widths) / sizeof(g_rgb_input_widths[0])))
                {
                    size_index = 0;
                }

                camera_rgb_set_input_size(g_rgb_input_widths[size_index],
                                          g_rgb_input_heights[size_index],
                                          g_rgb_input_chunk_lines[size_index]);
                camera_rgb_apply_input_size_fast(size_index);
            }
            else if (key == WKUP_PRES)
            {
                g_rgb_test_pattern = !g_rgb_test_pattern;
                nt99141_test_pattern(g_rgb_test_pattern);
                nt99141_write_reg(0x3060, 0x01);
                delay_ms(30);
                printf("RGB565 test pattern: %s, 3025=%02X\r\n",
                       g_rgb_test_pattern ? "color bar" : "real image",
                       nt99141_read_reg(0x3025));
            }

            camera_rgb_show_status();
            camera_rgb_stream_restart();
        }

        delay_ms(10);
    }
}
