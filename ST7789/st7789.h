/**
 ****************************************************************************************************
 * @file        st7789.h
 * @brief       ST7789 SPI LCD 驱动头文件（HAL 版，开源驱动路径）
 *
 * @note        本文件与 st7789.c 配套，提供：
 *          1. 硬件连接配置（SPI 端口、RST/DC/CS 引脚、CS 是否启用、背光）。
 *          2. 面板分辨率与旋转选择（含 X/Y_SHIFT 偏移补偿）。
 *          3. DMA 双缓冲流式传输配置（缓冲区行数、半缓冲像素数、D-Cache 维护开关）。
 *          4. RGB565 颜色常量、ST7789 命令/寄存器、MADCTL 位定义、像素格式。
 *          5. 底层引脚控制宏与字节序转换宏。
 *          6. 全部公开 API 声明，以及 DMA 流式引擎的回调类型与接口声明。
 *
 * @warning     本驱动依赖 main.h（HAL 句柄）与 fonts.h（字模）。
 *              使用 DMA 流式功能时必须在工程中定义 USE_DMA（见本文件第 16 行）。
 ****************************************************************************************************
 */

#ifndef __ST7789_H
#define __ST7789_H

#include "fonts.h"
#include "main.h"

/* ========================================================================== */
/*  1. 硬件接口配置                                                            */
/* ========================================================================== */

/* 使用的硬件 SPI 句柄（CubeMX 生成的 SPI2 实例）。 */
#define ST7789_SPI_PORT hspi2
extern SPI_HandleTypeDef ST7789_SPI_PORT;

/* 是否启用 SPI DMA。定义后开启"双缓冲流式推屏"能力（见第 4 节与 st7789.c 第 8 章）。
 * 不定义则所有绘图函数退化为"阻塞式 HAL_SPI_Transmit"，无法做流式相机显示。 */
#define USE_DMA

/* 是否使用 CS 引脚控制。默认启用；若硬件把 CS 直接接地，可取消下面注释改用空宏。 */
//#define CFG_NO_CS

/* 引脚连接 —— 直接指定 GPIO 端口与引脚，不依赖 CubeMX 生成的宏。
 * 若 CubeMX 改了引脚，只改这里即可，无需动 .c 逻辑。 */
#define ST7789_RST_PORT GPIOD
#define ST7789_RST_PIN  GPIO_PIN_10
#define ST7789_DC_PORT  GPIOB
#define ST7789_DC_PIN   GPIO_PIN_14

#ifndef CFG_NO_CS
#define ST7789_CS_PORT  GPIOB
#define ST7789_CS_PIN   GPIO_PIN_12
#endif

/* 背光控制：若硬件有独立背光引脚，取消下面注释并填好端口/引脚。
 * 本工程当前未接背光控制（屏常亮）。 */
//#define BLK_PORT
//#define BLK_PIN

/* ========================================================================== */
/*  2. 面板分辨率与旋转选择                                                    */
/* ========================================================================== */

/*
 * 选择一款面板（4 选 1）。可选：135x240(0.96") / 240x240(1.3") /
 * 170x320(1.9") / 240x320(2.0")。
 * X_SHIFT / Y_SHIFT 用于补偿不同面板 GRAM 起始地址与可见区的偏移。
 */

/* 选一款面板（其余保持注释） */
//#define USING_135X240
//#define USING_240X240
//#define USING_170X320
#define USING_240X320

/* 旋转角度（0~3）。不同旋转会改变 宽/高 与 起始偏移。 */
//#define ST7789_ROTATION 0
//#define ST7789_ROTATION 1
#define ST7789_ROTATION 2				//  use Normally on 240x240
//#define ST7789_ROTATION 3

/* ---- 135x240 ---- */
#ifdef USING_135X240

    #if ST7789_ROTATION == 0
        #define ST7789_WIDTH  135
        #define ST7789_HEIGHT 240
        #define X_SHIFT 53
        #define Y_SHIFT 40
    #endif

    #if ST7789_ROTATION == 1
        #define ST7789_WIDTH  240
        #define ST7789_HEIGHT 135
        #define X_SHIFT 40
        #define Y_SHIFT 52
    #endif

    #if ST7789_ROTATION == 2
        #define ST7789_WIDTH  135
        #define ST7789_HEIGHT 240
        #define X_SHIFT 52
        #define Y_SHIFT 40
    #endif

    #if ST7789_ROTATION == 3
        #define ST7789_WIDTH  240
        #define ST7789_HEIGHT 135
        #define X_SHIFT 40
        #define Y_SHIFT 53
    #endif

#endif

/* ---- 240x240 ---- */
#ifdef USING_240X240

    #define ST7789_WIDTH  240
    #define ST7789_HEIGHT 240

    #if ST7789_ROTATION == 0
        #define X_SHIFT 0
        #define Y_SHIFT 80
    #elif ST7789_ROTATION == 1
        #define X_SHIFT 80
        #define Y_SHIFT 0
    #elif ST7789_ROTATION == 2
        #define X_SHIFT 0
        #define Y_SHIFT 0
    #elif ST7789_ROTATION == 3
        #define X_SHIFT 0
        #define Y_SHIFT 0
    #endif

#endif

/* ---- 170x320 ---- */
#ifdef USING_170X320

    #if ST7789_ROTATION == 0
        #define ST7789_WIDTH  170
        #define ST7789_HEIGHT 320
        #define X_SHIFT 35
        #define Y_SHIFT 0
    #endif

    #if ST7789_ROTATION == 1
        #define ST7789_WIDTH  320
        #define ST7789_HEIGHT 170
        #define X_SHIFT 0
        #define Y_SHIFT 35
    #endif

    #if ST7789_ROTATION == 2
        #define ST7789_WIDTH  170
        #define ST7789_HEIGHT 320
        #define X_SHIFT 35
        #define Y_SHIFT 0
    #endif

    #if ST7789_ROTATION == 3
        #define ST7789_WIDTH  320
        #define ST7789_HEIGHT 170
        #define X_SHIFT 0
        #define Y_SHIFT 35
    #endif

#endif

/* ---- 240x320（本工程使用）---- */
#ifdef USING_240X320

    #define ST7789_WIDTH  240
    #define ST7789_HEIGHT 320
    #define X_SHIFT 0
    #define Y_SHIFT 0

#endif

/* ========================================================================== */
/*  3. DMA 双缓冲流式配置                                                      */
/* ========================================================================== */

#ifdef USE_DMA

/* 半缓冲区高度（像素行）。双缓冲 = 2 个半区，每次 DMA 发送一整块（2 个半区）。
 * 每个半区字节数 = ST7789_WIDTH * ST7789_DMA_BUF_LINES * 2。
 * 默认 5 行：半区 1200 像素 / 2400 字节，双缓冲共 4800 字节。
 * 调大 -> 中断次数少、流水线更稳；调小 -> 延迟低、RAM 占用少。 */
#ifndef ST7789_DMA_BUF_LINES
#define ST7789_DMA_BUF_LINES 5U
#endif

/* 单个半缓冲区的像素数：生产者一次最多被要求填充的像素数（不含类型强转，
 * 以便能在预处理 #if 中参与长度校验）。 */
#define ST7789_HALF_PIXELS  (ST7789_WIDTH * ST7789_DMA_BUF_LINES)

/* D-Cache 维护开关：若以后打开 D-Cache（SCB_EnableDCache），且 DMA 缓冲位于
 * 可缓存的 AXI SRAM，必须置 1，否则 DMA 会读到缓存里的旧数据。
 * 本工程当前 D-Cache 关闭，故保持 0。 */
#ifndef ST7789_DMA_CACHE_MAINTENANCE
#define ST7789_DMA_CACHE_MAINTENANCE 0U
#endif

#endif /* USE_DMA */

/* ========================================================================== */
/*  4. 颜色常量（RGB565）                                                      */
/* ========================================================================== */

/* 按 ST7789 期望的"大端 RGB565"排列：高字节在前。
 * 注意：这些常量本身是小端存储的 16 位数；真正发 SPI 前由
 * ST7789_COLOR_TO_BYTES / __REV16 做字节序转换。 */
#define WHITE       0xFFFFU
#define BLACK       0x0000U
#define BLUE        0x001FU
#define RED         0xF800U
#define MAGENTA     0xF81FU
#define GREEN       0x07E0U
#define CYAN        0x7FFFU
#define YELLOW      0xFFE0U
#define GRAY        0x8430U
#define BRED        0xF81FU
#define GRED        0xFFE0U
#define GBLUE       0x07FFU
#define BROWN       0xBC40U
#define BRRED       0xFC07U
#define DARKBLUE    0x01CFU
#define LIGHTBLUE   0x7D7CU
#define GRAYBLUE    0x5458U
#define LIGHTGREEN  0x841FU
#define LGRAY       0xC618U
#define LGRAYBLUE   0xA651U
#define LBBLUE      0x2B12U

/* ========================================================================== */
/*  5. ST7789 命令寄存器                                                        */
/* ========================================================================== */

/* ---- 系统功能命令 ---- */
#define ST7789_NOP      0x00U
#define ST7789_SWRESET  0x01U
#define ST7789_RDDID    0x04U
#define ST7789_RDDST    0x09U

#define ST7789_SLPIN    0x10U
#define ST7789_SLPOUT   0x11U
#define ST7789_PTLON    0x12U
#define ST7789_NORON    0x13U

#define ST7789_INVOFF   0x20U
#define ST7789_INVON    0x21U
#define ST7789_GAMSET   0x26U
#define ST7789_DISPOFF  0x28U
#define ST7789_DISPON   0x29U
#define ST7789_CASET    0x2AU   /* 列地址设置 (Column Address Set) */
#define ST7789_RASET    0x2BU   /* 行地址设置 (Row Address Set) */
#define ST7789_RAMWR    0x2CU   /* 写入显存 (Memory Write) */
#define ST7789_RAMRD    0x2EU   /* 读取显存 (Memory Read) */

#define ST7789_PTLAR    0x30U
#define ST7789_VSCSAD   0x37U
#define ST7789_IDMOFF   0x38U
#define ST7789_IDMON    0x39U
#define ST7789_COLMOD   0x3AU   /* 像素格式设置 (Interface Pixel Format) */
#define ST7789_WRMEMC   0x3CU
#define ST7789_MADCTL   0x36U   /* 存储访问控制 (Memory Data Access Control) */

/* ---- 面板功能命令 ---- */
#define ST7789_RAMCTRL  0xB0U
#define ST7789_RGBCTRL  0xB1U
#define ST7789_PORCTRL  0xB2U   /* Porch Setting（ porch 时序） */
#define ST7789_FRCTRL1  0xB3U
#define ST7789_PARCTRL  0xB5U
#define ST7789_GCTRL    0xB7U   /* Gate Control */
#define ST7789_DGMEN    0xBAU
#define ST7789_VCOMS    0xBBU   /* VCOM Setting */

#define ST7789_LCMCTRL  0xC0U   /* LCM Control */
#define ST7789_IDSET    0xC1U
#define ST7789_VDVVRHEN 0xC2U   /* VDV and VRH Command Enable */
#define ST7789_VRHS     0xC3U   /* VRH Set */
#define ST7789_VDVS     0xC4U   /* VDV Set */
#define ST7789_VCMOFSET 0xC5U
#define ST7789_FRCTRL2  0xC6U   /* Frame Rate Control in Normal Mode */
#define ST7789_CABCCTRL 0xC7U

#define ST7789_PWCTRL1  0xD0U   /* Power Control 1 */
#define ST7789_VAPVANEN 0xD2U
#define ST7789_CMD2EN   0xDFU

#define ST7789_PVGAMCTRL 0xE0U  /* Positive Voltage Gamma Control */
#define ST7789_NVGAMCTRL 0xE1U  /* Negative Voltage Gamma Control */
#define ST7789_DGMLUTR   0xE2U
#define ST7789_DGMLUTB   0xE3U
#define ST7789_GATECTRL  0xE4U

#define ST7789_RDID1    0xDAU
#define ST7789_RDID2    0xDBU
#define ST7789_RDID3    0xDCU
#define ST7789_RDID4    0xDDU

/* ---- 撕裂效应控制 (Tearing Effect) ---- */
#define ST7789_TEOFF    0x34U
#define ST7789_TEON     0x35U

/* ========================================================================== */
/*  6. MADCTL（存储访问控制，0x36）位定义                                       */
/* ========================================================================== */

/**
 * Memory Data Access Control Register (0x36H)
 * MAP:     D7  D6  D5  D4  D3  D2  D1  D0
 * param:   MY  MX  MV  ML  RGB MH  -   -
 */

/* Page Address Order ('0': Top to Bottom, '1': the opposite) */
#define ST7789_MADCTL_MY  0x80U
/* Column Address Order ('0': Left to Right, '1': the opposite) */
#define ST7789_MADCTL_MX  0x40U
/* Page/Column Order ('0' = Normal Mode, '1' = Reverse Mode) */
#define ST7789_MADCTL_MV  0x20U
/* Line Address Order ('0' = LCD Refresh Top to Bottom, '1' = the opposite) */
#define ST7789_MADCTL_ML  0x10U
/* RGB/BGR Order ('0' = RGB, '1' = BGR) */
#define ST7789_MADCTL_RGB 0x00U
#define ST7789_MADCTL_BGR 0x08U /* 某些面板需要 BGR 模式 */
/* Display Data Latch Order */
#define ST7789_MADCTL_MH  0x04U

/* ========================================================================== */
/*  7. 像素格式                                                                */
/* ========================================================================== */

#define ST7789_COLOR_MODE_16bit 0x55U   /* RGB565 (16bit) */
#define ST7789_COLOR_MODE_18bit 0x66U   /* RGB666 (18bit) */

/* ========================================================================== */
/*  8. 底层引脚控制宏                                                          */
/* ========================================================================== */

#define ST7789_RST_Clr() HAL_GPIO_WritePin(ST7789_RST_PORT, ST7789_RST_PIN, GPIO_PIN_RESET)
#define ST7789_RST_Set() HAL_GPIO_WritePin(ST7789_RST_PORT, ST7789_RST_PIN, GPIO_PIN_SET)

#define ST7789_DC_Clr()  HAL_GPIO_WritePin(ST7789_DC_PORT,  ST7789_DC_PIN,  GPIO_PIN_RESET)
#define ST7789_DC_Set()  HAL_GPIO_WritePin(ST7789_DC_PORT,  ST7789_DC_PIN,  GPIO_PIN_SET)

#ifndef CFG_NO_CS
#define ST7789_Select()    HAL_GPIO_WritePin(ST7789_CS_PORT, ST7789_CS_PIN, GPIO_PIN_RESET)
#define ST7789_UnSelect()  HAL_GPIO_WritePin(ST7789_CS_PORT, ST7789_CS_PIN, GPIO_PIN_SET)
#else
#define ST7789_Select()    __NOP()
#define ST7789_UnSelect()  __NOP()
#endif

/* 绝对值宏（画线等图形基元内部使用）。 */
#define ABS(x) ((x) > 0 ? (x) : -(x))

/* 把 RGB565 颜色拆成 ST7789 SPI 大端字节序（高字节在前）的字节对。
 * bytes[0] = 颜色高 8 位，bytes[1] = 颜色低 8 位。 */
#define ST7789_COLOR_TO_BYTES(color, bytes) \
    do { \
        (bytes)[0] = (uint8_t)((color) >> 8); \
        (bytes)[1] = (uint8_t)((color) & 0xFFU); \
    } while (0)

/* ========================================================================== */
/*  9. 公开 API 声明                                                           */
/* ========================================================================== */

/* ---- 基础函数 ---- */
void ST7789_Init(void);
void ST7789_SetRotation(uint8_t m);
void ST7789_Fill_Color(uint16_t color);
void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color);
void ST7789_Fill(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd, uint16_t color);
void ST7789_DrawPixel_4px(uint16_t x, uint16_t y, uint16_t color);

/* ---- 图形函数 ---- */
void ST7789_DrawLine(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);
void ST7789_DrawRectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);
void ST7789_DrawCircle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color);
void ST7789_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *data);
void ST7789_InvertColors(uint8_t invert);

/* ---- 文本函数 ---- */
void ST7789_WriteChar(uint16_t x, uint16_t y, char ch, FontDef font, uint16_t color, uint16_t bgcolor);
void ST7789_WriteString(uint16_t x, uint16_t y, const char *str, FontDef font, uint16_t color, uint16_t bgcolor);

/* ---- 扩展图形函数 ---- */
void ST7789_DrawFilledRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void ST7789_DrawTriangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t x3, uint16_t y3, uint16_t color);
void ST7789_DrawFilledTriangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t x3, uint16_t y3, uint16_t color);
void ST7789_DrawFilledCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);

/* ---- 显示控制命令 ---- */
void ST7789_TearEffect(uint8_t tear);

/* ---- 自检测试 ---- */
void ST7789_Test(void);

/* ========================================================================== */
/*  10. DMA 流式传输（双缓冲 + 半传输中断）                                     */
/* ========================================================================== */
/* 仅在定义 USE_DMA 时提供。详见 st7789.c 第 8 章"DMA 流式引擎"。               */

#ifdef USE_DMA

/**
 * @brief  数据生产者回调 —— 在 DMA 中断上下文中执行，要求尽量短小
 * @param  dst          待填充的半缓冲区起始地址
 * @param  max_pixels   本次最多可写入的像素数（<= ST7789_HALF_PIXELS）
 * @param  block_index  块序号，从 0 开始逐块递增（可用于计算源地址偏移）
 * @param  ctx          用户上下文（ST7789_StreamStart 时传入）
 * @return 实际写入的像素数；返回 0 表示数据源已结束
 * @note   像素需按 ST7789 的字节序写入（高字节在前）。
 *         小端 RGB565 源数据请用 __REV16() 或 ST7789_ColorSwapBytes 转换。
 */
typedef uint16_t (*ST7789_ProducerFn)(uint16_t *dst, uint16_t max_pixels,
                                      uint32_t block_index, void *ctx);

/**
 * @brief  一帧传输完成回调 —— 在 SPI EOT 中断上下文中执行
 * @param  ctx  用户上下文（ST7789_StreamStart 时传入）
 */
typedef void (*ST7789_DoneFn)(void *ctx);

/**
 * @brief  以双缓冲流水线方式推送一帧（非阻塞，调用后立即返回）
 * @param  xSta,ySta  窗口左上角
 * @param  xEnd,yEnd  窗口右下角（包含）
 * @param  producer   生产者回调，由它把像素填进半缓冲区
 * @param  ctx        传给生产者的上下文（需在整帧传输期间保持有效）
 * @param  done       整帧发完后的回调，可为 NULL
 * @retval HAL_OK / HAL_BUSY（上一帧未完）/ HAL_ERROR（参数非法）
 * @note   传输期间禁止调用其它 ST7789_ 绘图函数（会争用 SPI 与 DMA 缓冲），
 *         需要复用屏幕请先 ST7789_StreamWait() 或查询 ST7789_StreamIsBusy()。
 */
HAL_StatusTypeDef ST7789_StreamStart(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd,
                                     ST7789_ProducerFn producer, void *ctx, ST7789_DoneFn done);

/** @brief 查询流式传输是否仍在进行：1 = 忙，0 = 空闲 */
uint8_t ST7789_StreamIsBusy(void);

/** @brief 阻塞等待当前帧发送结束 */
void ST7789_StreamWait(void);

/** @brief 中止当前帧（不触发完成回调），释放片选 */
void ST7789_StreamAbort(void);

/**
 * @brief  内置生产者：纯色填充（异步版 ST7789_Fill）
 * @param  done  整帧发完后的回调，可为 NULL
 */
HAL_StatusTypeDef ST7789_StreamFill(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd,
                                    uint16_t color, ST7789_DoneFn done);

/**
 * @brief  内置生产者：图片推送（异步版 ST7789_DrawImage）
 * @param  data  源像素（小端 RGB565），需保持有效直到传输结束
 * @param  done  整帧发完后的回调，可为 NULL
 */
HAL_StatusTypeDef ST7789_StreamImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                     const uint16_t *data, ST7789_DoneFn done);

#endif /* USE_DMA */

/* 必须选择一种旋转，否则报错退出。 */
#ifndef ST7789_ROTATION
    #error You should at least choose a display rotation!
#endif

#endif /* __ST7789_H */
