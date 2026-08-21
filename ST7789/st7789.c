#include "st7789.h"

#ifdef USE_DMA
#include <string.h>
#endif

/* ========================================================================== */
/*  Configuration                                                             */
/* ========================================================================== */

#ifdef USE_DMA
/* DMA 触发阈值：传输字节数 >= 该值时使用 DMA，否则使用轮询。
 * 设为 0 表示所有 SPI 传输都走 DMA。 */
#ifndef ST7789_DMA_MIN_SIZE
#define ST7789_DMA_MIN_SIZE  0U
#endif

/* 解决 DMA 阈值为 0 时 "pointless comparison of unsigned integer with zero" 警告 */
#if ST7789_DMA_MIN_SIZE == 0U
#define ST7789_SHOULD_USE_DMA(chunk)  1
#else
#define ST7789_SHOULD_USE_DMA(chunk)  ((chunk) >= ST7789_DMA_MIN_SIZE)
#endif

/* 行缓冲高度：根据屏幕分辨率和 MCU RAM 调整。
 * 240x320 RGB565 全屏为 153600 字节，通常需要分块 DMA。 */
#ifndef ST7789_DMA_BUF_LINES
#define ST7789_DMA_BUF_LINES 5U
#endif

static uint16_t s_dma_buf[ST7789_WIDTH * ST7789_DMA_BUF_LINES];
#endif /* USE_DMA */

/* 字体最大像素宽度(用于文本行缓冲), Font_16x26 为 16 */
#define ST7789_MAX_FONT_WIDTH  16U

/* ========================================================================== */
/*  SPI 传输完成标志                                                          */
/* ========================================================================== */

/** 标志: 1 = 最近一次 SPI 传输已真正发送完成 */
static volatile uint8_t s_spi_tx_done = 0;

/**
 * @brief SPI 传输完成回调(覆盖 HAL 弱函数, 在 SPI 中断上下文执行)
 * @note  触发时机 = SPI 外设 EOT(End Of Transfer), 即数据已真正移出发送完毕,
 *        而非 DMA 只是把数据搬进 TXFIFO。置位后主程序即可安全拉高 CS。
 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == ST7789_SPI_PORT.Instance) {
        s_spi_tx_done = 1;
    }
}

/* ========================================================================== */
/*  Low-level SPI I/O helpers                                                 */
/* ========================================================================== */

/** @brief 轮询方式发送数据 */
static void ST7789_IO_TransmitPolling(const uint8_t *data, uint16_t len)
{
    HAL_SPI_Transmit(&ST7789_SPI_PORT, data, len, HAL_MAX_DELAY);
}

#ifdef USE_DMA
/** @brief 启动一次 SPI DMA 发送并等待真正完成(依赖 EOT 回调标志) */
static void ST7789_IO_TransmitDMA(const uint8_t *data, uint16_t len)
{
    s_spi_tx_done = 0;
    if (HAL_SPI_Transmit_DMA(&ST7789_SPI_PORT, data, len) != HAL_OK) {
        return;
    }
    /* 死等回调置位: EOT 中断链路保证必然触发(前提: SPI2 中断已使能) */
    while (!s_spi_tx_done) {
        __NOP();
    }
}
#endif /* USE_DMA */

/**
 * @brief 通用 SPI 发送(自动分块, 根据阈值选择 DMA 或轮询)
 * @note  HAL_SPI_Transmit_DMA 单次最大长度为 uint16_t(65535), 超过需分块。
 */
static void ST7789_IO_Transmit(const uint8_t *data, size_t len)
{
    while (len > 0) {
        uint16_t chunk = (len > 65535U) ? 65535U : (uint16_t)len;

#ifdef USE_DMA
        if (ST7789_SHOULD_USE_DMA(chunk)) {
            ST7789_IO_TransmitDMA(data, chunk);
        } else {
            ST7789_IO_TransmitPolling(data, chunk);
        }
#else
        ST7789_IO_TransmitPolling(data, chunk);
#endif

        data += chunk;
        len  -= chunk;
    }
}

/* ========================================================================== */
/*  Command / data helpers                                                    */
/* ========================================================================== */

/**
 * @brief 发送 1 字节命令(带 CS 控制, 命令传输使用轮询)
 * @param cmd 命令字节
 */
static void ST7789_WriteCommand(uint8_t cmd)
{
    ST7789_Select();
    ST7789_DC_Clr();
    ST7789_IO_TransmitPolling(&cmd, sizeof(cmd));
    ST7789_UnSelect();
}

/**
 * @brief 发送 1 字节数据(带 CS 控制, 小数据量使用轮询)
 * @param data 数据字节
 */
static void ST7789_WriteSmallData(uint8_t data)
{
    ST7789_Select();
    ST7789_DC_Set();
    ST7789_IO_TransmitPolling(&data, sizeof(data));
    ST7789_UnSelect();
}

/**
 * @brief 发送数据缓冲区(带 CS 控制, 大数据自动使用 DMA)
 * @param buff      数据指针
 * @param buff_size 数据字节数
 */
static void ST7789_WriteData(const uint8_t *buff, size_t buff_size)
{
    ST7789_Select();
    ST7789_DC_Set();
    ST7789_IO_Transmit(buff, buff_size);
    ST7789_UnSelect();
}

/**
 * @brief 在已打开的 CS 事务内发送命令(不操作 CS)
 * @param cmd 命令字节
 */
static void ST7789_WriteCommandRaw(uint8_t cmd)
{
    ST7789_DC_Clr();
    ST7789_IO_TransmitPolling(&cmd, sizeof(cmd));
}

/**
 * @brief 在已打开的 CS 事务内发送数据(不操作 CS)
 * @param buff      数据指针
 * @param buff_size 数据字节数
 */
static void ST7789_WriteDataRaw(const uint8_t *buff, size_t buff_size)
{
    ST7789_DC_Set();
    ST7789_IO_Transmit(buff, buff_size);
}

/* ========================================================================== */
/*  Address window & rotation                                                 */
/* ========================================================================== */

/**
 * @brief 设置显示窗口(不带 CS 控制, 用于已打开的 CS 事务)
 * @note  调用后 DC 保持高电平, 调用方继续写入像素数据。
 */
static void ST7789_SetAddressWindowRaw(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t col[4] = {
        (uint8_t)(x0 >> 8), (uint8_t)(x0 & 0xFFU),
        (uint8_t)(x1 >> 8), (uint8_t)(x1 & 0xFFU)
    };
    uint8_t row[4] = {
        (uint8_t)(y0 >> 8), (uint8_t)(y0 & 0xFFU),
        (uint8_t)(y1 >> 8), (uint8_t)(y1 & 0xFFU)
    };

    ST7789_WriteCommandRaw(ST7789_CASET);
    ST7789_WriteDataRaw(col, sizeof(col));
    ST7789_WriteCommandRaw(ST7789_RASET);
    ST7789_WriteDataRaw(row, sizeof(row));
    ST7789_WriteCommandRaw(ST7789_RAMWR);
}

/**
 * @brief 设置显示方向
 * @param m 旋转参数 0-3
 */
void ST7789_SetRotation(uint8_t m)
{
    ST7789_WriteCommand(ST7789_MADCTL);
    switch (m) {
    case 0:
        ST7789_WriteSmallData(ST7789_MADCTL_MX | ST7789_MADCTL_MY | ST7789_MADCTL_RGB);
        break;
    case 1:
        ST7789_WriteSmallData(ST7789_MADCTL_MY | ST7789_MADCTL_MV | ST7789_MADCTL_RGB);
        break;
    case 2:
        ST7789_WriteSmallData(ST7789_MADCTL_RGB);
        break;
    case 3:
        ST7789_WriteSmallData(ST7789_MADCTL_MX | ST7789_MADCTL_MV | ST7789_MADCTL_RGB);
        break;
    default:
        break;
    }
}

/* ========================================================================== */
/*  Color / buffer helpers                                                    */
/* ========================================================================== */

/**
 * @brief 将 RGB565 颜色按大端字节序交换(用于 DMA 缓冲填充)
 * @note  STM32 为小端, ST7789 SPI 接收高字节在前。例如 RED=0xF800
 *        内存顺序为 [0x00, 0xF8], DMA 发送后显示会解析为 0x00F8。
 *        交换后内存值为 0x00F8, 实际发送 [0xF8, 0x00], 显示解析为 0xF800。
 */
static inline uint16_t ST7789_ColorSwapBytes(uint16_t color)
{
    return (uint16_t)((color >> 8) | (color << 8));
}

#ifdef USE_DMA
/**
 * @brief 用指定颜色填充 DMA 行缓冲(大端字节序)
 * @param color  RGB565 颜色
 * @param count  像素数, 不得超过 s_dma_buf 容量
 */
static void ST7789_FillDmaBuffer(uint16_t color, uint16_t count)
{
    uint16_t swapped = ST7789_ColorSwapBytes(color);
    uint16_t *p      = s_dma_buf;
    uint16_t *end    = s_dma_buf + count;

    while (p < end) {
        *p++ = swapped;
    }
}
#endif /* USE_DMA */

/* ========================================================================== */
/*  Initialization                                                            */
/* ========================================================================== */

/**
 * @brief Initialize ST7789 controller
 */
void ST7789_Init(void)
{
#ifdef USE_DMA
    memset(s_dma_buf, 0, sizeof(s_dma_buf));
#endif

    /* Reset sequence */
    HAL_Delay(10);
    ST7789_RST_Clr();
    HAL_Delay(10);
    ST7789_RST_Set();
    HAL_Delay(20);

    /* Interface pixel format: RGB565 */
    ST7789_WriteCommand(ST7789_COLMOD);
    ST7789_WriteSmallData(ST7789_COLOR_MODE_16bit);

    /* Porch setting */
    ST7789_WriteCommand(ST7789_PORCTRL);
    {
        uint8_t data[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
        ST7789_WriteData(data, sizeof(data));
    }

    /* Memory data access control (rotation) */
    ST7789_SetRotation(ST7789_ROTATION);

    /* Internal LCD Voltage generator settings */
    ST7789_WriteCommand(ST7789_GCTRL);      /* Gate Control */
    ST7789_WriteSmallData(0x35);            /* Default value */

    ST7789_WriteCommand(ST7789_VCOMS);      /* VCOM setting */
    ST7789_WriteSmallData(0x19);            /* 0.725v (default 0.75v for 0x20) */

    ST7789_WriteCommand(ST7789_LCMCTRL);    /* LCM Control */
    ST7789_WriteSmallData(0x2C);            /* Default value */

    ST7789_WriteCommand(ST7789_VDVVRHEN);   /* VDV and VRH command Enable */
    ST7789_WriteSmallData(0x01);            /* Default value */

    ST7789_WriteCommand(ST7789_VRHS);       /* VRH set */
    ST7789_WriteSmallData(0x12);            /* +-4.45v (default +-4.1v for 0x0B) */

    ST7789_WriteCommand(ST7789_VDVS);       /* VDV set */
    ST7789_WriteSmallData(0x20);            /* Default value */

    ST7789_WriteCommand(ST7789_FRCTRL2);    /* Frame rate control in normal mode */
    ST7789_WriteSmallData(0x0F);            /* Default value (60Hz) */

    ST7789_WriteCommand(ST7789_PWCTRL1);    /* Power control */
    ST7789_WriteSmallData(0xA4);            /* Default value */
    ST7789_WriteSmallData(0xA1);            /* Default value */

    /* Positive gamma */
    ST7789_WriteCommand(ST7789_PVGAMCTRL);
    {
        uint8_t data[] = {0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23};
        ST7789_WriteData(data, sizeof(data));
    }

    /* Negative gamma */
    ST7789_WriteCommand(ST7789_NVGAMCTRL);
    {
        uint8_t data[] = {0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23};
        ST7789_WriteData(data, sizeof(data));
    }

    ST7789_WriteCommand(ST7789_INVON);      /* Inversion ON */
    ST7789_WriteCommand(ST7789_SLPOUT);     /* Out of sleep mode */
    ST7789_WriteCommand(ST7789_NORON);      /* Normal Display on */
    ST7789_WriteCommand(ST7789_DISPON);     /* Main screen turned on */

    HAL_Delay(50);
    ST7789_Fill_Color(BLACK);               /* Fill with Black. */
}

/* ========================================================================== */
/*  Basic drawing                                                             */
/* ========================================================================== */

/**
 * @brief 填充整个屏幕
 * @param color 填充颜色
 */
void ST7789_Fill_Color(uint16_t color)
{
    ST7789_Fill(0, 0, ST7789_WIDTH - 1, ST7789_HEIGHT - 1, color);
}

/**
 * @brief 画一个像素
 * @param x,y   坐标
 * @param color 颜色
 */
void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= ST7789_WIDTH || y >= ST7789_HEIGHT) {
        return;
    }

    uint8_t data[2];
    ST7789_COLOR_TO_BYTES(color, data);

    ST7789_Select();
    ST7789_SetAddressWindowRaw(x, y, x, y);
    ST7789_WriteDataRaw(data, sizeof(data));
    ST7789_UnSelect();
}

/**
 * @brief 填充矩形区域
 * @param xSta,ySta 左上角坐标
 * @param xEnd,yEnd 右下角坐标(包含)
 * @param color     填充颜色
 */
void ST7789_Fill(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd, uint16_t color)
{
    if (xSta >= ST7789_WIDTH || ySta >= ST7789_HEIGHT) {
        return;
    }
    if (xEnd >= ST7789_WIDTH)  xEnd = ST7789_WIDTH  - 1;
    if (yEnd >= ST7789_HEIGHT) yEnd = ST7789_HEIGHT - 1;
    if (xSta > xEnd || ySta > yEnd) {
        return;
    }

    uint16_t w = xEnd - xSta + 1;
    uint16_t h = yEnd - ySta + 1;
    uint32_t total_pixels = (uint32_t)w * h;

    ST7789_Select();
    ST7789_SetAddressWindowRaw(xSta, ySta, xEnd, yEnd);

#ifdef USE_DMA
    {
        uint16_t buf_pixels = ST7789_WIDTH * ST7789_DMA_BUF_LINES;
        if (buf_pixels > total_pixels) {
            buf_pixels = (uint16_t)total_pixels;
        }

        ST7789_FillDmaBuffer(color, buf_pixels);

        uint32_t remaining = total_pixels;
        while (remaining > 0) {
            uint16_t send_pixels = (remaining > buf_pixels) ? buf_pixels : (uint16_t)remaining;
            ST7789_WriteDataRaw((uint8_t *)s_dma_buf, send_pixels * 2U);
            remaining -= send_pixels;
        }
    }
#else
    {
        uint8_t data[2];
        ST7789_COLOR_TO_BYTES(color, data);
        for (uint32_t i = 0; i < total_pixels; i++) {
            ST7789_IO_TransmitPolling(data, sizeof(data));
        }
    }
#endif

    ST7789_UnSelect();
}

/**
 * @brief 画一个 3x3 的大像素
 * @param x,y   中心坐标
 * @param color 颜色
 */
void ST7789_DrawPixel_4px(uint16_t x, uint16_t y, uint16_t color)
{
    if (x == 0 || x >= ST7789_WIDTH - 1 || y == 0 || y >= ST7789_HEIGHT - 1) {
        return;
    }
    ST7789_Fill(x - 1, y - 1, x + 1, y + 1, color);
}

/* ========================================================================== */
/*  Graphical primitives                                                      */
/* ========================================================================== */

/**
 * @brief Bresenham 画线
 * @param x0,y0 起点
 * @param x1,y1 终点
 * @param color 颜色
 */
void ST7789_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint16_t steep = ABS((int16_t)y1 - (int16_t)y0) > ABS((int16_t)x1 - (int16_t)x0);
    uint16_t swap;

    if (steep) {
        swap = x0; x0 = y0; y0 = swap;
        swap = x1; x1 = y1; y1 = swap;
    }

    if (x0 > x1) {
        swap = x0; x0 = x1; x1 = swap;
        swap = y0; y0 = y1; y1 = swap;
    }

    int16_t dx = x1 - x0;
    int16_t dy = ABS((int16_t)y1 - (int16_t)y0);
    int16_t err = dx / 2;
    int16_t ystep = (y0 < y1) ? 1 : -1;

    uint8_t data[2];
    ST7789_COLOR_TO_BYTES(color, data);

    ST7789_Select();

    for (; x0 <= x1; x0++) {
        uint16_t px = steep ? y0 : x0;
        uint16_t py = steep ? x0 : y0;

        if (px < ST7789_WIDTH && py < ST7789_HEIGHT) {
            ST7789_SetAddressWindowRaw(px, py, px, py);
            ST7789_WriteDataRaw(data, sizeof(data));
        }

        err -= dy;
        if (err < 0) {
            y0 += ystep;
            err += dx;
        }
    }

    ST7789_UnSelect();
}

/**
 * @brief 画矩形边框
 */
void ST7789_DrawRectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    ST7789_DrawLine(x1, y1, x2, y1, color);
    ST7789_DrawLine(x1, y1, x1, y2, color);
    ST7789_DrawLine(x1, y2, x2, y2, color);
    ST7789_DrawLine(x2, y1, x2, y2, color);
}

/**
 * @brief 画圆(Bresenham 中点圆算法)
 * @param x0,y0 圆心
 * @param r     半径
 * @param color 颜色
 */
void ST7789_DrawCircle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color)
{
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    uint8_t data[2];
    ST7789_COLOR_TO_BYTES(color, data);

    ST7789_Select();

    /* 4 个轴上的点 */
    ST7789_SetAddressWindowRaw(x0, y0 + r, x0, y0 + r);
    ST7789_WriteDataRaw(data, sizeof(data));
    ST7789_SetAddressWindowRaw(x0, y0 - r, x0, y0 - r);
    ST7789_WriteDataRaw(data, sizeof(data));
    ST7789_SetAddressWindowRaw(x0 + r, y0, x0 + r, y0);
    ST7789_WriteDataRaw(data, sizeof(data));
    ST7789_SetAddressWindowRaw(x0 - r, y0, x0 - r, y0);
    ST7789_WriteDataRaw(data, sizeof(data));

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        ST7789_SetAddressWindowRaw(x0 + x, y0 + y, x0 + x, y0 + y);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 - x, y0 + y, x0 - x, y0 + y);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 + x, y0 - y, x0 + x, y0 - y);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 - x, y0 - y, x0 - x, y0 - y);
        ST7789_WriteDataRaw(data, sizeof(data));

        ST7789_SetAddressWindowRaw(x0 + y, y0 + x, x0 + y, y0 + x);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 - y, y0 + x, x0 - y, y0 + x);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 + y, y0 - x, x0 + y, y0 - x);
        ST7789_WriteDataRaw(data, sizeof(data));
        ST7789_SetAddressWindowRaw(x0 - y, y0 - x, x0 - y, y0 - x);
        ST7789_WriteDataRaw(data, sizeof(data));
    }

    ST7789_UnSelect();
}

/**
 * @brief 显示图像
 * @note  输入数据应为 little-endian RGB565, 函数内部会转换为大端字节序。
 */
void ST7789_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *data)
{
    if (x >= ST7789_WIDTH || y >= ST7789_HEIGHT || w == 0 || h == 0) {
        return;
    }

    /* 裁剪超出屏幕的部分 */
    uint16_t x_end = x + w - 1;
    uint16_t y_end = y + h - 1;
    if (x_end >= ST7789_WIDTH) {
        w = ST7789_WIDTH - x;
        x_end = ST7789_WIDTH - 1;
    }
    if (y_end >= ST7789_HEIGHT) {
        h = ST7789_HEIGHT - y;
        y_end = ST7789_HEIGHT - 1;
    }

    ST7789_Select();
    ST7789_SetAddressWindowRaw(x, y, x_end, y_end);

#ifdef USE_DMA
    {
        uint32_t total_pixels = (uint32_t)w * h;
        uint16_t chunk = ST7789_WIDTH * ST7789_DMA_BUF_LINES;
        if (chunk > total_pixels) {
            chunk = (uint16_t)total_pixels;
        }

        const uint16_t *src = data;
        uint32_t remaining = total_pixels;

        while (remaining > 0) {
            uint16_t batch = (remaining > chunk) ? chunk : (uint16_t)remaining;
            uint16_t *dst = s_dma_buf;
            for (uint16_t i = 0; i < batch; i++) {
                *dst++ = ST7789_ColorSwapBytes(*src++);
            }
            ST7789_WriteDataRaw((uint8_t *)s_dma_buf, batch * 2U);
            remaining -= batch;
        }
    }
#else
    {
        for (uint16_t i = 0; i < h; i++) {
            for (uint16_t j = 0; j < w; j++) {
                uint8_t px[2];
                ST7789_COLOR_TO_BYTES(data[i * w + j], px);
                ST7789_IO_TransmitPolling(px, sizeof(px));
            }
        }
    }
#endif

    ST7789_UnSelect();
}

/**
 * @brief 颜色反色
 * @param invert 1=反色, 0=正常
 */
void ST7789_InvertColors(uint8_t invert)
{
    ST7789_WriteCommand(invert ? ST7789_INVON : ST7789_INVOFF);
}

/* ========================================================================== */
/*  Text                                                                      */
/* ========================================================================== */

/**
 * @brief 写一个字符
 * @param x,y      起点坐标
 * @param ch       字符
 * @param font     字体
 * @param color    前景色
 * @param bgcolor  背景色
 */
void ST7789_WriteChar(uint16_t x, uint16_t y, char ch, FontDef font, uint16_t color, uint16_t bgcolor)
{
    if (x + font.width > ST7789_WIDTH || y + font.height > ST7789_HEIGHT) {
        return;
    }

    ST7789_Select();
    ST7789_SetAddressWindowRaw(x, y, x + font.width - 1, y + font.height - 1);

    uint8_t line_buf[ST7789_MAX_FONT_WIDTH * 2U];

    for (uint32_t i = 0; i < font.height; i++) {
        uint16_t bits = font.data[(uint8_t)(ch - 32) * font.height + i];
        for (uint32_t j = 0; j < font.width; j++) {
            uint16_t px = (bits & (0x8000U >> j)) ? color : bgcolor;
            line_buf[j * 2U]     = (uint8_t)(px >> 8);
            line_buf[j * 2U + 1] = (uint8_t)(px & 0xFFU);
        }
        ST7789_WriteDataRaw(line_buf, font.width * 2U);
    }

    ST7789_UnSelect();
}

/**
 * @brief 写字符串(支持自动换行和 '\n')
 */
void ST7789_WriteString(uint16_t x, uint16_t y, const char *str, FontDef font, uint16_t color, uint16_t bgcolor)
{
    uint16_t cursor_x = x;
    uint16_t cursor_y = y;
    uint8_t line_buf[ST7789_MAX_FONT_WIDTH * 2U];

    ST7789_Select();

    while (*str) {
        /* 自动换行 */
        if (cursor_x + font.width > ST7789_WIDTH) {
            cursor_x = 0;
            cursor_y += font.height;
            if (cursor_y + font.height > ST7789_HEIGHT) {
                break;
            }
        }

        /* 处理换行符 */
        if (*str == '\n') {
            cursor_x = 0;
            cursor_y += font.height;
            str++;
            continue;
        }

        ST7789_SetAddressWindowRaw(cursor_x, cursor_y,
                                   cursor_x + font.width - 1, cursor_y + font.height - 1);

        for (uint32_t i = 0; i < font.height; i++) {
            uint16_t bits = font.data[(uint8_t)(*str - 32) * font.height + i];
            for (uint32_t j = 0; j < font.width; j++) {
                uint16_t px = (bits & (0x8000U >> j)) ? color : bgcolor;
                line_buf[j * 2U]     = (uint8_t)(px >> 8);
                line_buf[j * 2U + 1] = (uint8_t)(px & 0xFFU);
            }
            ST7789_WriteDataRaw(line_buf, font.width * 2U);
        }

        cursor_x += font.width;
        str++;
    }

    ST7789_UnSelect();
}

/* ========================================================================== */
/*  Extended graphical primitives                                             */
/* ========================================================================== */

/**
 * @brief 填充矩形(宽/高版本)
 */
void ST7789_DrawFilledRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (x >= ST7789_WIDTH || y >= ST7789_HEIGHT) {
        return;
    }
    if (w == 0 || h == 0) {
        return;
    }
    if (x + w > ST7789_WIDTH) {
        w = ST7789_WIDTH - x;
    }
    if (y + h > ST7789_HEIGHT) {
        h = ST7789_HEIGHT - y;
    }

    ST7789_Fill(x, y, x + w - 1, y + h - 1, color);
}

/**
 * @brief 画三角形边框
 */
void ST7789_DrawTriangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t x3, uint16_t y3, uint16_t color)
{
    ST7789_DrawLine(x1, y1, x2, y2, color);
    ST7789_DrawLine(x2, y2, x3, y3, color);
    ST7789_DrawLine(x3, y3, x1, y1, color);
}

/**
 * @brief 填充三角形
 */
void ST7789_DrawFilledTriangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t x3, uint16_t y3, uint16_t color)
{
    int16_t deltax = ABS((int16_t)x2 - (int16_t)x1);
    int16_t deltay = ABS((int16_t)y2 - (int16_t)y1);
    int16_t x = x1;
    int16_t y = y1;
    int16_t xinc1 = (x2 >= x1) ? 1 : -1;
    int16_t xinc2 = xinc1;
    int16_t yinc1 = (y2 >= y1) ? 1 : -1;
    int16_t yinc2 = yinc1;
    int16_t den, num, numadd, numpixels;

    if (deltax >= deltay) {
        xinc1 = 0;
        yinc2 = 0;
        den = deltax;
        num = deltax / 2;
        numadd = deltay;
        numpixels = deltax;
    } else {
        xinc2 = 0;
        yinc1 = 0;
        den = deltay;
        num = deltay / 2;
        numadd = deltax;
        numpixels = deltay;
    }

    for (int16_t curpixel = 0; curpixel <= numpixels; curpixel++) {
        ST7789_DrawLine(x, y, x3, y3, color);

        num += numadd;
        if (num >= den) {
            num -= den;
            x += xinc1;
            y += yinc1;
        }
        x += xinc2;
        y += yinc2;
    }
}

/**
 * @brief 填充圆
 */
void ST7789_DrawFilledCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color)
{
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    uint8_t px_data[2];
    ST7789_COLOR_TO_BYTES(color, px_data);

    ST7789_Select();

    ST7789_SetAddressWindowRaw(x0, y0 + r, x0, y0 + r);
    ST7789_WriteDataRaw(px_data, sizeof(px_data));
    ST7789_SetAddressWindowRaw(x0, y0 - r, x0, y0 - r);
    ST7789_WriteDataRaw(px_data, sizeof(px_data));
    ST7789_SetAddressWindowRaw(x0 + r, y0, x0 + r, y0);
    ST7789_WriteDataRaw(px_data, sizeof(px_data));
    ST7789_SetAddressWindowRaw(x0 - r, y0, x0 - r, y0);
    ST7789_WriteDataRaw(px_data, sizeof(px_data));

    ST7789_DrawLine(x0 - r, y0, x0 + r, y0, color);

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        ST7789_DrawLine(x0 - x, y0 + y, x0 + x, y0 + y, color);
        ST7789_DrawLine(x0 + x, y0 - y, x0 - x, y0 - y, color);
        ST7789_DrawLine(x0 + y, y0 + x, x0 - y, y0 + x, color);
        ST7789_DrawLine(x0 + y, y0 - x, x0 - y, y0 - x, color);
    }

    ST7789_UnSelect();
}

/* ========================================================================== */
/*  Display control                                                           */
/* ========================================================================== */

/**
 * @brief 开关 Tearing Effect 信号
 * @param tear 1=开启, 0=关闭
 */
void ST7789_TearEffect(uint8_t tear)
{
    ST7789_WriteCommand(tear ? ST7789_TEON : ST7789_TEOFF);
}

/* ========================================================================== */
/*  Test                                                                      */
/* ========================================================================== */

/**
 * @brief 简单的自检演示函数
 */
void ST7789_Test(void)
{
    ST7789_Fill_Color(WHITE);
    HAL_Delay(1000);
    ST7789_WriteString(10, 20, "Speed Test", Font_11x18, RED, WHITE);
    HAL_Delay(1000);
    ST7789_Fill_Color(CYAN);
    HAL_Delay(500);
    ST7789_Fill_Color(RED);
    HAL_Delay(500);
    ST7789_Fill_Color(BLUE);
    HAL_Delay(500);
    ST7789_Fill_Color(GREEN);
    HAL_Delay(500);
    ST7789_Fill_Color(YELLOW);
    HAL_Delay(500);
    ST7789_Fill_Color(BROWN);
    HAL_Delay(500);
    ST7789_Fill_Color(DARKBLUE);
    HAL_Delay(500);
    ST7789_Fill_Color(MAGENTA);
    HAL_Delay(500);
    ST7789_Fill_Color(LIGHTGREEN);
    HAL_Delay(500);
    ST7789_Fill_Color(LGRAY);
    HAL_Delay(500);
    ST7789_Fill_Color(LBBLUE);
    HAL_Delay(500);
    ST7789_Fill_Color(WHITE);
    HAL_Delay(500);

    ST7789_WriteString(10, 10, "Font test.", Font_16x26, GBLUE, WHITE);
    ST7789_WriteString(10, 50, "Hello Steve!", Font_7x10, RED, WHITE);
    ST7789_WriteString(10, 75, "Hello Steve!", Font_11x18, YELLOW, WHITE);
    ST7789_WriteString(10, 100, "Hello Steve!", Font_16x26, MAGENTA, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Rect./Line.", Font_11x18, YELLOW, BLACK);
    ST7789_DrawRectangle(30, 30, 100, 100, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Filled Rect.", Font_11x18, YELLOW, BLACK);
    ST7789_DrawFilledRectangle(30, 30, 50, 50, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Circle.", Font_11x18, YELLOW, BLACK);
    ST7789_DrawCircle(60, 60, 25, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Filled Cir.", Font_11x18, YELLOW, BLACK);
    ST7789_DrawFilledCircle(60, 60, 25, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Triangle", Font_11x18, YELLOW, BLACK);
    ST7789_DrawTriangle(30, 30, 30, 70, 60, 40, WHITE);
    HAL_Delay(1000);

    ST7789_Fill_Color(RED);
    ST7789_WriteString(10, 10, "Filled Tri", Font_11x18, YELLOW, BLACK);
    ST7789_DrawFilledTriangle(30, 30, 30, 70, 60, 40, WHITE);
    HAL_Delay(1000);
}
