/**
 ****************************************************************************************************
 * @file        camera_yuv.c
 * @brief       NT99141 YUV422 软件转 RGB565 后写入 LCD
 ****************************************************************************************************
 */

#include <stdio.h>
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/KEY/key.h"
#include "./BSP/DCMI/dcmi.h"
#include "./BSP/NT99141/nt99141.h"
#include "./BSP/CAMERA_YUV/camera_yuv.h"

static uint16_t g_camera_input_width = 320;
static uint16_t g_camera_input_height = 240;
static uint16_t g_yuv422_chunk_words = 0;
static uint16_t g_yuv422_frame_chunks = 0;


#define DCMI_LINE_WORDS        (5 * 1024)   /* DCMI双缓冲大小，单位: 32位字 */
#define CAMERA_INPUT_MAX_WIDTH 800          /* 相机最大输出宽度 */
#define CAMERA_INPUT_MAX_HEIGHT 600         /* 相机最大输出高度 */
#define LCD_VIEW_WIDTH         320          /* LCD 显示宽度 */
#define LCD_VIEW_HEIGHT        240          /* LCD 显示高度 */
#define YUV422_CHUNK_LINES     12           /* 每次DMA接收12行完整相机数据，适配800x600缓冲 */
#define YUV422_CHUNK_PIXELS    (CAMERA_INPUT_MAX_WIDTH * YUV422_CHUNK_LINES)
#define YUV422_CHUNK_WORDS     (YUV422_CHUNK_PIXELS / 2)
#define YUV_CLIP(x)            (((x) < 0) ? 0 : (((x) > 255) ? 255 : (x)))


static volatile uint8_t g_yuv422_lcd_mode = 0;      /* 1: 当前处于 YUV422 流式显示模式 */
static volatile uint16_t g_yuv422_chunk = 0;        /* 当前帧已经处理的 DMA 块数 */
static uint16_t g_xoffset = 0;                      /* LCD 显示窗口 X 偏移 */
static uint16_t g_yoffset = 0;                      /* LCD 显示窗口 Y 偏移 */
static uint16_t g_lcd_window_width = 320;           /* LCD 显示窗口宽度 */
static uint16_t g_lcd_window_height = 240;          /* LCD 显示窗口高度 */
static uint16_t g_crop_xoffset = 160;               /* 相机中心裁剪 X 偏移 */
static uint16_t g_crop_yoffset = 120;               /* 相机中心裁剪 Y 偏移 */

static int16_t g_yuv_y_tab[256];                    /* Y 分量查表 */
static int16_t g_yuv_rv_tab[256];                   /* Cr 对 R 的增量 */
static int16_t g_yuv_gu_tab[256];                   /* Cb 对 G 的增量 */
static int16_t g_yuv_gv_tab[256];                   /* Cr 对 G 的增量 */
static int16_t g_yuv_bu_tab[256];                   /* Cb 对 B 的增量 */
static uint8_t g_yuv_tab_ready = 0;
static uint16_t g_yuv_saturation = 100;             /* 软件饱和度，100 表示原始比例 */
static volatile uint8_t g_yuv422_frame_irq = 0;     /* DCMI帧中断标记 */
static volatile uint8_t g_yuv422_wait_frame = 0;    /* 等待下一帧重新同步 */
static volatile uint32_t g_lcd_frame_count = 0;     /* LCD 已完整写完的总帧数 */
static volatile uint16_t g_lcd_frame_lines = 0;     /* 当前 LCD 帧已经写完的行数 */
/* KEY0 性能诊断模式：用于区分帧率问题来自软件处理还是 DVP/硬件接收。 */
#define CAMERA_YUV_PERF_NORMAL       0U             /* 正常显示：YUV 转 RGB 后写 LCD */
#define CAMERA_YUV_PERF_RX_ONLY      1U             /* 只接收：不转换、不写 LCD */
#define CAMERA_YUV_PERF_CONVERT_ONLY 2U             /* 只转换：不写 LCD */
#define CAMERA_YUV_PERF_LCD_ONLY     3U             /* 只写屏：写固定色，不做 YUV 转换 */

static volatile uint8_t g_yuv_perf_mode = CAMERA_YUV_PERF_NORMAL;
static volatile uint32_t g_yuv_perf_cb_count = 0;
static volatile uint32_t g_yuv_perf_draw_count = 0;
static volatile uint32_t g_yuv_perf_skip_count = 0;
static volatile uint32_t g_yuv_perf_sum_cycles = 0;
static volatile uint32_t g_yuv_perf_max_cycles = 0;
static volatile uint32_t g_yuv_perf_sink = 0;        /* 防止只转换模式被优化掉 */
static uint32_t g_lcd_fps_last_cycles = 0;
static uint32_t g_lcd_fps_last_frames = 0;

static const char *const g_yuv_perf_name[] = {"NORMAL", "RX_ONLY", "CONV_ONLY", "LCD_ONLY"};

/* DCMI 双缓冲放在 0x38000000，避免占用主 SRAM。 */
#if !(__ARMCC_VERSION >= 6010050)
static uint32_t g_dcmi_line_buf[2][DCMI_LINE_WORDS] __attribute__((at(0x38000000)));
#else
static uint32_t g_dcmi_line_buf[2][DCMI_LINE_WORDS] __attribute__((section(".bss.ARM.__at_0x38000000")));
#endif


/**
 * @brief       DCMI 帧中断同步处理
 * @note        不在帧中断里复位 LCD 写窗口。帧中断可能早于最后一个 DMA 块回调，
 *              直接复位会让上一帧末尾数据写到下一帧开头，引起偶发绿紫闪屏。
 */
void jpeg_data_process(void)
{
    if (g_yuv422_lcd_mode)
    {
        g_yuv422_frame_irq = 1;
    }
}

/**
 * @brief       复位 LCD 连续写窗口
 */
static void camera_yuv_reset_lcd_window(void)
{
    lcd_set_window(g_xoffset, g_yoffset, g_lcd_window_width, g_lcd_window_height);
    lcd_write_ram_prepare();
    g_lcd_frame_lines = 0;
}
/**
 * @brief       打开 DWT 周期计数器，用于统计每个 DMA 块的软件处理时间
 */
static void camera_yuv_perf_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_lcd_fps_last_cycles = DWT->CYCCNT;
    g_lcd_fps_last_frames = g_lcd_frame_count;
}

static uint32_t camera_yuv_perf_cycles(void)
{
    return DWT->CYCCNT;
}

static void camera_yuv_perf_record(uint32_t start_cycles)
{
    uint32_t used = camera_yuv_perf_cycles() - start_cycles;

    g_yuv_perf_cb_count++;
    g_yuv_perf_sum_cycles += used;

    if (used > g_yuv_perf_max_cycles)
    {
        g_yuv_perf_max_cycles = used;
    }
}

static void camera_yuv_perf_reset_stats(void)
{
    __disable_irq();
    g_yuv_perf_cb_count = 0;
    g_yuv_perf_draw_count = 0;
    g_yuv_perf_skip_count = 0;
    g_yuv_perf_sum_cycles = 0;
    g_yuv_perf_max_cycles = 0;
    g_yuv_perf_sink = 0;
    g_lcd_fps_last_cycles = DWT->CYCCNT;
    g_lcd_fps_last_frames = g_lcd_frame_count;
    __enable_irq();
}

static void camera_yuv_perf_print(void)
{
    uint32_t cb;
    uint32_t draw;
    uint32_t skip;
    uint32_t sum;
    uint32_t max;
    uint32_t sink;
    uint32_t now_cycles;
    uint32_t lcd_frames;
    uint32_t lcd_delta;
    uint32_t lcd_elapsed;
    uint32_t lcd_fps_x10;

    __disable_irq();
    now_cycles = DWT->CYCCNT;
    lcd_frames = g_lcd_frame_count;
    cb = g_yuv_perf_cb_count;
    draw = g_yuv_perf_draw_count;
    skip = g_yuv_perf_skip_count;
    sum = g_yuv_perf_sum_cycles;
    max = g_yuv_perf_max_cycles;
    sink = g_yuv_perf_sink;
    g_yuv_perf_cb_count = 0;
    g_yuv_perf_draw_count = 0;
    g_yuv_perf_skip_count = 0;
    g_yuv_perf_sum_cycles = 0;
    g_yuv_perf_max_cycles = 0;
    g_yuv_perf_sink = 0;
    __enable_irq();

    lcd_delta = lcd_frames - g_lcd_fps_last_frames;
    lcd_elapsed = now_cycles - g_lcd_fps_last_cycles;
    lcd_fps_x10 = lcd_elapsed ?
                  (uint32_t)(((uint64_t)lcd_delta * 4800000000ULL) / lcd_elapsed) : 0;
    g_lcd_fps_last_cycles = now_cycles;
    g_lcd_fps_last_frames = lcd_frames;

    printf("PERF %s: cb=%lu draw=%lu skip=%lu avg=%luus max=%luus lcd_fps=%lu.%lu done=%lu ovr=%lu err=%lu sink=%lu\r\n",
           g_yuv_perf_name[g_yuv_perf_mode], cb, draw, skip,
           cb ? ((sum / cb) / 480U) : 0U, max / 480U,
           lcd_fps_x10 / 10U, lcd_fps_x10 % 10U, lcd_delta,
           g_dcmi_ovr_count, g_dcmi_err_count, sink);
}

/**
 * @brief       根据饱和度生成 YUV 转 RGB 的查表数据
 * @param       saturation: 饱和度百分比，100 表示标准转换
 */
static void camera_yuv_build_tables(uint16_t saturation)
{
    int32_t i;
    int32_t c;
    int32_t d;

    for (i = 0; i < 256; i++)
    {
        c = i - 16;
        if (c < 0) c = 0;

        d = ((i - 128) * (int32_t)saturation) / 100;

        g_yuv_y_tab[i] = (int16_t)((298 * c + 128) >> 8);
        g_yuv_rv_tab[i] = (int16_t)((409 * d) >> 8);
        g_yuv_gu_tab[i] = (int16_t)((-100 * d) >> 8);
        g_yuv_gv_tab[i] = (int16_t)((-208 * d) >> 8);
        g_yuv_bu_tab[i] = (int16_t)((516 * d) >> 8);
    }

    g_yuv_tab_ready = 1;
}

/**
 * @brief       初始化 YUV 转 RGB 查表
 */
static void camera_yuv_init_tables(void)
{
    if (g_yuv_tab_ready) return;
    camera_yuv_build_tables(g_yuv_saturation);
}

/**
 * @brief       设置软件饱和度
 * @param       saturation: 饱和度百分比
 */
static void camera_yuv_set_saturation(uint16_t saturation)
{
    g_yuv_saturation = saturation;
    camera_yuv_build_tables(g_yuv_saturation);
}

/**
 * @brief       单个 YUV 像素转换为 RGB565
 * @param       y : 亮度 Y
 * @param       cb: 色度 Cb
 * @param       cr: 色度 Cr
 * @retval      RGB565 像素
 */
__STATIC_INLINE uint16_t camera_yuv_to_rgb565_pixel(uint8_t y, uint8_t cb, uint8_t cr)
{
    int32_t yy;
    int32_t r;
    int32_t g;
    int32_t b;

    yy = g_yuv_y_tab[y];
    r = YUV_CLIP(yy + g_yuv_rv_tab[cr]);
    g = YUV_CLIP(yy + g_yuv_gu_tab[cb] + g_yuv_gv_tab[cr]);
    b = YUV_CLIP(yy + g_yuv_bu_tab[cb]);

    return (uint16_t)(((uint16_t)(r & 0xF8) << 8) |
                      ((uint16_t)(g & 0xFC) << 3) |
                      ((uint16_t)b >> 3));
}

/**
 * @brief       从完整 640 宽 YUYV 块中裁出需要显示的行和列，再写入 LCD
 * @note        裁剪起点必须保持偶数像素，避免 YUV422 两像素共用色度时发生错位。
 */
static void camera_yuv_write_crop_to_lcd(uint32_t *src, uint16_t line_start, uint16_t line_count)
{
    uint16_t line;
    uint16_t x;
    uint32_t *line_src;
    uint32_t word;
    uint8_t y0;
    uint8_t cb;
    uint8_t y1;
    uint8_t cr;

    uint16_t rgb0;
    uint16_t rgb1;
    uint8_t mode = g_yuv_perf_mode;
    for (line = 0; line < line_count; line++)
    {
        line_src = src + ((uint32_t)(line_start + line) * (g_camera_input_width / 2)) + (g_crop_xoffset / 2);

        for (x = 0; x < g_lcd_window_width; x += 2)
        {
            word = line_src[x >> 1];
            y0 = word & 0xFF;
            cb = (word >> 8) & 0xFF;
            y1 = (word >> 16) & 0xFF;
            cr = (word >> 24) & 0xFF;

            if (mode == CAMERA_YUV_PERF_LCD_ONLY)
            {
                LCD->LCD_RAM = 0x07E0;
                LCD->LCD_RAM = 0x07E0;
                continue;
            }

            rgb0 = camera_yuv_to_rgb565_pixel(y0, cb, cr);
            rgb1 = camera_yuv_to_rgb565_pixel(y1, cb, cr);

            if (mode == CAMERA_YUV_PERF_CONVERT_ONLY)
            {
                g_yuv_perf_sink += rgb0 + rgb1;
            }
            else
            {
                LCD->LCD_RAM = rgb0;
                LCD->LCD_RAM = rgb1;
            }
        }
    }
}

/**
 * @brief       DCMI DMA 双缓冲回调
 * @note        每次 DMA 完成一块 YUV 数据后，立即转换并写入 LCD。
 */
static void camera_yuv_dcmi_rx_callback(void)
{
    uint32_t *src;
    uint16_t chunk_start_line;
    uint16_t chunk_end_line;
    uint16_t crop_start_line;
    uint16_t crop_end_line;
    uint16_t line_start;
    uint16_t line_count;

    uint32_t perf_start;
    if (!g_yuv422_lcd_mode) return;

    perf_start = camera_yuv_perf_cycles();

    if (g_dcmi_resync_request)
    {
        g_dcmi_resync_request = 0;
        g_yuv422_wait_frame = 1;
        g_yuv422_chunk = 0;
        return;
    }

    if (g_yuv422_wait_frame)
    {
        if (!g_yuv422_frame_irq) return;

        g_yuv422_wait_frame = 0;
        g_yuv422_frame_irq = 0;
        g_yuv422_chunk = 0;
        camera_yuv_reset_lcd_window();
    }

    if (g_yuv422_frame_irq && (g_yuv422_chunk < (g_yuv422_frame_chunks - 1)))
    {
        /*
         * VSYNC提前插入，说明当前DMA块很可能跨了两帧。
         * 不能把这个块当作新帧第0块写入LCD，否则会出现画面横向漂移或两幅画拼接。
         */
        g_yuv422_chunk = 0;
        camera_yuv_reset_lcd_window();
        g_yuv422_frame_irq = 0;
        return;
    }

    if (g_yuv422_chunk >= g_yuv422_frame_chunks)
    {
        g_yuv422_wait_frame = 1;
        return;
    }

    src = (DMA1_Stream1->CR & (1 << 19)) ? &g_dcmi_line_buf[0][0] : &g_dcmi_line_buf[1][0];

    chunk_start_line = g_yuv422_chunk * YUV422_CHUNK_LINES;
    chunk_end_line = chunk_start_line + YUV422_CHUNK_LINES;
    crop_start_line = g_crop_yoffset;
    crop_end_line = g_crop_yoffset + g_lcd_window_height;

    if ((chunk_end_line > crop_start_line) && (chunk_start_line < crop_end_line))
    {
        if (g_yuv_perf_mode == CAMERA_YUV_PERF_RX_ONLY)
        {
            g_yuv_perf_skip_count++;
        }
        else
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)src, g_yuv422_chunk_words * 4);
            line_start = (chunk_start_line < crop_start_line) ? (crop_start_line - chunk_start_line) : 0;
            line_count = (chunk_end_line > crop_end_line) ? (crop_end_line - chunk_start_line - line_start) : (YUV422_CHUNK_LINES - line_start);
            camera_yuv_write_crop_to_lcd(src, line_start, line_count);
            if ((g_yuv_perf_mode == CAMERA_YUV_PERF_NORMAL) ||
                (g_yuv_perf_mode == CAMERA_YUV_PERF_LCD_ONLY))
            {
                g_lcd_frame_lines += line_count;

                if (g_lcd_frame_lines >= g_lcd_window_height)
                {
                    __DSB();                /* 等待最后一次 FMC 写 LCD 真正完成 */
                    g_lcd_frame_count++;
                    g_lcd_frame_lines = 0;
                }
            }
            g_yuv_perf_draw_count++;
        }
    }
    else
    {
        g_yuv_perf_skip_count++;
    }

    g_yuv422_chunk++;

    if (g_yuv422_frame_irq)
    {
        g_yuv422_chunk = 0;
        camera_yuv_reset_lcd_window();
        g_yuv422_frame_irq = 0;
    }
    else if (g_yuv422_chunk >= g_yuv422_frame_chunks)
    {
        g_yuv422_wait_frame = 1;
    }
    camera_yuv_perf_record(perf_start);
}

/**
 * @brief       启动 DCMI DMA 和 LCD 连续写窗口
 */
static void camera_yuv_lcd_start(void)
{
    g_yuv422_chunk = 0;
    g_yuv422_frame_irq = 0;
    g_yuv422_wait_frame = 0;
    camera_yuv_perf_reset_stats();
    camera_yuv_reset_lcd_window();
    DMA1_Stream1->CR |= 1 << 0;
    DCMI->CR |= 1 << 0;
}

/**
 * @brief       重启当前 YUV422 显示流
 * @note        通过 USMART 串口修改相机寄存器后，调用该函数重新同步 DCMI 和 LCD。
 */
void camera_yuv_restart(void)
{
    if (!g_yuv422_lcd_mode) return;

    dcmi_stop();
    camera_yuv_lcd_start();
}

/**
 * @brief       YUV 显示流重启的短命令别名
 */
void yuv_restart(void)
{
    camera_yuv_restart();
}

/**
 * @brief       配置 NT99141 输出 YUV422 字节序
 * @param       fmt: 写入 0x32F0 的格式值，常用 0x00/0x01/0x02/0x03
 */
static void camera_yuv_set_input_size(uint16_t width, uint16_t height, uint16_t outputwidth, uint16_t outputheight)
{
    g_camera_input_width = width;
    g_camera_input_height = height;
    g_yuv422_chunk_words = (uint16_t)((uint32_t)g_camera_input_width * YUV422_CHUNK_LINES / 2);
    g_yuv422_frame_chunks = (uint16_t)(g_camera_input_height / YUV422_CHUNK_LINES);
    g_crop_xoffset = (g_camera_input_width > outputwidth) ? ((g_camera_input_width - outputwidth) / 2) : 0;
    g_crop_yoffset = (g_camera_input_height > outputheight) ? ((g_camera_input_height - outputheight) / 2) : 0;
    g_crop_xoffset &= 0xFFFE;
}

static void camera_yuv_apply_input_size(void)
{
    nt99141_outsize_set(0, 0, g_camera_input_width, g_camera_input_height);
    g_dcmi_resync_request = 0;
    g_yuv422_chunk = 0;
    g_yuv422_frame_irq = 0;
    g_yuv422_wait_frame = 0;
    dcmi_dma_init((uint32_t)&g_dcmi_line_buf[0][0],
                  (uint32_t)&g_dcmi_line_buf[1][0],
                  g_yuv422_chunk_words, 2, 1);
}
static void camera_yuv_apply_format(uint8_t fmt)
{
    nt99141_write_reg(0x32F0, fmt);
    nt99141_write_reg(0x3021, 0x06);
    nt99141_write_reg(0x3060, 0x01);
    delay_ms(20);
}

/**
 * @brief       YUV422 软件转 RGB565 显示测试入口
 */
void camera_yuv_test(void)
{
    static const uint8_t yuv_formats[] = {0x00, 0x01, 0x02, 0x03};
    static const uint16_t input_widths[] = {320, 640, 800};
    static const uint16_t input_heights[] = {240, 480, 600};
    static const uint16_t sat_levels[] = {50, 75, 100, 125, 150, 175, 200};
    static const uint8_t exposure_levels[] = {0, 1, 2, 3, 4, 5, 6};
    uint8_t key;
    uint8_t fmt_index = 1;      /* 默认使用当前稳定的 0x32F0=0x01 */
    uint8_t size_index = 0;     /* 默认相机输出320x240 */
    uint8_t sat_index = 4;      /* 默认饱和度 150% */
    uint8_t exposure_index = 3; /* 默认中间曝光目标 */
    uint8_t msgbuf[24];
    uint16_t outputwidth = LCD_VIEW_WIDTH;
    uint16_t outputheight = LCD_VIEW_HEIGHT;
    uint32_t last_ovr_count = 0;
    uint32_t last_err_count = 0;

    uint16_t perf_tick = 0;
    camera_yuv_perf_counter_init();
    camera_yuv_init_tables();

    lcd_clear(WHITE);
    lcd_show_string(30, 50, 230, 16, 16, "STM32", RED);
    lcd_show_string(30, 70, 230, 16, 16, "CAM SIZE 320/640/800", RED);
    lcd_show_string(30, 100, 230, 16, 16, "KEY0:PERF", RED);
    lcd_show_string(30, 120, 230, 16, 16, "KEY1:SIZE", RED);
    lcd_show_string(30, 140, 230, 16, 16, "KEY_UP:EXP", RED);

    g_yuv422_lcd_mode = 1;


    if (lcddev.width < outputwidth) outputwidth = lcddev.width & 0xFFFE;
    if (lcddev.height < outputheight) outputheight = lcddev.height & 0xFFFE;

    g_xoffset = (lcddev.width > outputwidth) ? ((lcddev.width - outputwidth) / 2) : 0;
    g_yoffset = (lcddev.height > outputheight) ? ((lcddev.height - outputheight) / 2) : 0;
    g_lcd_window_width = outputwidth;
    g_lcd_window_height = outputheight;
    camera_yuv_set_input_size(input_widths[size_index], input_heights[size_index], outputwidth, outputheight);

    lcd_clear(BLACK);
    dcmi_init();
    dcmi_rx_callback = camera_yuv_dcmi_rx_callback;
    camera_yuv_apply_input_size();
    camera_yuv_apply_format(yuv_formats[fmt_index]);
    camera_yuv_set_saturation(sat_levels[sat_index]);
    nt99141_test_pattern(0);
    nt99141_exposure(exposure_levels[exposure_index]);
    nt99141_sharpness(4);
    delay_ms(300);     /* 等待相机AE/输出时序稳定，降低刚启动时绿紫闪变 */

    printf("NT99141 YUV422 software crop: camera=%ux%u crop=(%u,%u) lcd=%ux%u at (%u,%u), fmt=0x%02X, sat=%u%%, exp=%u, chunk=%u lines/%u words, 3025=%02X 3021=%02X 32F0=%02X 3201=%02X 32BC=%02X 3300=%02X 3301=%02X\r\n",
           g_camera_input_width, g_camera_input_height,
           g_crop_xoffset, g_crop_yoffset,
           outputwidth, outputheight, g_xoffset, g_yoffset,
           yuv_formats[fmt_index], sat_levels[sat_index], exposure_levels[exposure_index],
           (unsigned int)YUV422_CHUNK_LINES,
           (unsigned int)g_yuv422_chunk_words,
           nt99141_read_reg(0x3025), nt99141_read_reg(0x3021),
           nt99141_read_reg(0x32F0), nt99141_read_reg(0x3201),
           nt99141_read_reg(0x32BC), nt99141_read_reg(0x3300), nt99141_read_reg(0x3301));

    camera_yuv_lcd_start();

    while (1)
    {
        key = key_scan(0);

        if (key)
        {
            dcmi_stop();

            switch (key)
            {
                case KEY0_PRES:
                    g_yuv_perf_mode++;
                    if (g_yuv_perf_mode > CAMERA_YUV_PERF_LCD_ONLY) g_yuv_perf_mode = CAMERA_YUV_PERF_NORMAL;

                    camera_yuv_perf_reset_stats();
                    sprintf((char *)msgbuf, "PERF %s", g_yuv_perf_name[g_yuv_perf_mode]);
                    printf("Camera perf mode: %s, 0=NORMAL 1=RX_ONLY 2=CONV_ONLY 3=LCD_ONLY\r\n",
                           g_yuv_perf_name[g_yuv_perf_mode]);
                    break;

                case KEY1_PRES:
                    size_index++;
                    if (size_index >= (sizeof(input_widths) / sizeof(input_widths[0]))) size_index = 0;

                    camera_yuv_set_input_size(input_widths[size_index], input_heights[size_index], outputwidth, outputheight);
                    camera_yuv_apply_input_size();
                    camera_yuv_apply_format(yuv_formats[fmt_index]);
                    sprintf((char *)msgbuf, "SIZE %ux%u", g_camera_input_width, g_camera_input_height);
                    printf("NT99141 YUV422 size: camera=%ux%u crop=(%u,%u) lcd=%ux%u fmt=0x%02X chunk=%u/%u\r\n",
                           g_camera_input_width, g_camera_input_height,
                           g_crop_xoffset, g_crop_yoffset,
                           outputwidth, outputheight, nt99141_read_reg(0x32F0),
                           (unsigned int)YUV422_CHUNK_LINES,
                           (unsigned int)g_yuv422_chunk_words);
                    break;

                case WKUP_PRES:
                    exposure_index++;
                    if (exposure_index >= (sizeof(exposure_levels) / sizeof(exposure_levels[0]))) exposure_index = 0;

                    nt99141_exposure(exposure_levels[exposure_index]);
                    sprintf((char *)msgbuf, "EXP %u", exposure_levels[exposure_index]);
                    printf("NT99141 exposure: level=%u 32BC=%02X\r\n",
                           exposure_levels[exposure_index], nt99141_read_reg(0x32BC));
                    break;
            }

            lcd_show_string(30, 50, 230, 16, 16, (char *)msgbuf, RED);
            delay_ms(200);
            camera_yuv_lcd_start();
        }

        if ((last_ovr_count != g_dcmi_ovr_count) || (last_err_count != g_dcmi_err_count))
        {
            last_ovr_count = g_dcmi_ovr_count;
            last_err_count = g_dcmi_err_count;
            printf("DCMI resync: ovr=%lu err=%lu frame=%u chunk=%u\r\n",
                   last_ovr_count, last_err_count, g_ov_frame, g_yuv422_chunk);
        }

        perf_tick++;
        if (perf_tick >= 100)
        {
            perf_tick = 0;
            camera_yuv_perf_print();
        }

        delay_ms(10);
    }
}
