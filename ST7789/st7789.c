/**
 * @file    st7789.c
 * @brief   ST7789 (240x320, SPI 接口) 显示屏驱动
 *
 * ---------------------------------------------------------------------------
 * 功能总览
 * ---------------------------------------------------------------------------
 *   本文件实现 ST7789 LCD 控制器在 STM32 上的驱动，提供三类能力：
 *   1) 底层原子操作：命令/数据发送、显示窗口设置、旋转；
 *   2) 阻塞式绘图：画点/线/矩形/圆/三角形/文字/整屏填充（阻塞轮询或 DMA）；
 *   3) DMA 流式引擎：双缓冲 + 半传输中断，把"生产者回调(像素变换)"
 *      直接流式推到屏幕，用于摄像头实时显示(见 ST7789_StreamStart)。
 *
 * 两种构建模式（由 st7789.h 中 USE_DMA 宏切换）：
 *   - 不开 USE_DMA：所有传输走 ST7789_IO_TransmitPolling（CPU 阻塞轮询 SPI）；
 *   - 开 USE_DMA  ：大数据自动走 SPI DMA；流式引擎、内置生产者等才被编译。
 *
 * 硬件依赖（具体引脚/端口在 st7789.h 中定义）：
 *   - SPI 外设（默认 SPI2）作为数据通道；
 *   - GPIO：DC(命令/数据选择)、RST(复位)、CS(片选)。
 *
 * 字节序约定：STM32 为小端，ST7789 通过 SPI 接收时高字节在前。
 *   因此"小端 RGB565 像素"发出前需用 ST7789_ColorSwapBytes 交换成"大端"，
 *   否则颜色会错位（这也是相机生产者里做字节处理的原因）。
 *
 * 注意：本章节的流式引擎在中断上下文(ISR)中调用设窗口，必须用纯轮询版
 *   ST7789_SetAddressWindowRawPolling，普通版会在 ISR 内自死锁（详见其注释）。
 * ---------------------------------------------------------------------------
 */

#include "st7789.h"

#ifdef USE_DMA
#include <string.h>
#endif

/* ========================================================================== */
/*  1. 配置与宏                                                               */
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

/* 行缓冲高度见 st7789.h 的 ST7789_DMA_BUF_LINES。
 * 240x320 RGB565 全屏为 153600 字节, 由流式引擎分块推送。 */

/* 一次 DMA 块包含两个半区, HAL_SPI_Transmit_DMA 的长度参数是 uint16_t,
 * 因此 2 个半区的总字节数不能超过 65535。 */
#if (2U * ST7789_HALF_PIXELS * 2U) > 65535U
#error "ST7789_DMA_BUF_LINES too large: one DMA block would exceed 65535 bytes"
#endif

/* DMA 双缓冲: bank0 = [0, HALF_PIXELS), bank1 = [HALF_PIXELS, 2*HALF_PIXELS)
 * 必须位于 DMA1 可访问的内存(本项目 .bss 落在 AXI SRAM 0x24000000, 可用)。
 * 注意: DTCM(0x20000000) 不可被 DMA1 访问。 */
static uint16_t s_dma_buf[2U * ST7789_HALF_PIXELS];
#endif /* USE_DMA */

/* 字体最大像素宽度(用于文本行缓冲), Font_16x26 为 16 */
#define ST7789_MAX_FONT_WIDTH  16U

/* ========================================================================== */
/*  2. 内部状态                                                               */
/* ========================================================================== */

/** SPI 传输完成标志: 1 = 最近一次 SPI 传输已真正发送完成(EOT 回调置位)。
 *  阻塞式传输(ST7789_IO_TransmitDMA)靠它判断是否发完。 */
static volatile uint8_t s_spi_tx_done = 0;

#ifdef USE_DMA

/** @brief 流式传输运行状态机（全局单实例，因为 SPI 外设同一时刻只能服务一条流） */
typedef struct {
    ST7789_ProducerFn producer;     /**< 生产者回调：被调用以填充下一半区像素   */
    void             *ctx;          /**< 生产者上下文                           */
    ST7789_DoneFn     done;         /**< 整帧完成回调                           */
    uint32_t          remaining;    /**< 尚未交给生产者的像素数                 */
    uint32_t          block_index;  /**< 下一个待填充块的序号(递增)             */
    uint16_t          valid[2];     /**< 两个半区当前的有效像素数               */
    volatile uint8_t  active;       /**< 1 = 有 DMA 块正在传输                  */
    volatile uint8_t  busy;         /**< 1 = 整帧尚未发完(对外"流忙"标志)       */
    uint8_t           final_block;  /**< 1 = 当前块是最后一块, 不再填充         */
    uint8_t           tail_only;    /**< 1 = 剩余数据只够填 bank0(发短块)       */
} ST7789_Stream_t;

static ST7789_Stream_t s_stream;

/* 引擎内部函数的前向声明(实现见下方 "8. DMA 流式传输引擎" 章节) */
static void ST7789_StreamRefill(uint8_t bank);
static void ST7789_StreamLaunch(void);
static void ST7789_StreamFinish(void);

#endif /* USE_DMA */

/* ========================================================================== */
/*  3. SPI DMA 中断回调                                                        */
/* ========================================================================== */

/**
 * @brief SPI 半传输完成回调（覆盖 HAL 弱函数，在 DMA 中断上下文执行）
 * @param hspi 触发回调的 SPI 句柄
 * @note  触发时机 = DMA 已把前一半数据搬进 SPI TXFIFO，即 bank0 的内存
 *        已经可以覆写。此处立即重填 bank0，供下一个块使用，实现
 *        "CPU 准备下一块" 与 "DMA 发送当前块" 的重叠。
 *        HAL 在进入 HAL_SPI_Transmit_DMA 时会自动使能 HT 中断
 *        (见 hal_spi.c: XferHalfCpltCallback 非空 -> DMA_IT_HT)，
 *        且在非循环模式下每次传输只触发一次。
 */
void HAL_SPI_TxHalfCpltCallback(SPI_HandleTypeDef *hspi)
{
#ifdef USE_DMA
    if (hspi->Instance != ST7789_SPI_PORT.Instance) {
        return;
    }
    if ((s_stream.active == 0U) || (s_stream.final_block != 0U)) {
        return;                     /* 非流式传输, 或已是最后一块 */
    }

    ST7789_StreamRefill(0U);        /* 重填 bank0 */

    if (s_stream.remaining == 0U) {
        s_stream.tail_only = 1U;    /* 数据到此为止, 下一块只发 bank0 */
    }
#else
    (void)hspi;
#endif
}

/**
 * @brief SPI 传输完成回调（覆盖 HAL 弱函数，在 SPI 中断上下文执行）
 * @param hspi 触发回调的 SPI 句柄
 * @note  触发时机 = SPI 外设 EOT(End Of Transfer)，即数据已真正移出发送完毕，
 *        而非 DMA 只是把数据搬进 TXFIFO。置位后主程序即可安全拉高 CS。
 *        流式模式下此处还要重填 bank1 并启动下一个块，使 CS 保持拉低、
 *        整个窗口的数据连成一条不间断的 RAMWR 数据流。
 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != ST7789_SPI_PORT.Instance) {
        return;
    }

    s_spi_tx_done = 1;              /* 阻塞式传输用的完成标志 */

#ifdef USE_DMA
    if (s_stream.active == 0U) {
        return;                     /* 当前是阻塞式传输, 与流引擎无关 */
    }
    s_stream.active = 0U;

    if (s_stream.final_block != 0U) {
        ST7789_StreamFinish();      /* 最后一块发完: 拉高 CS, 通知上层 */
        return;
    }

    if (s_stream.tail_only == 0U) {
        ST7789_StreamRefill(1U);    /* 重填 bank1 */
    }

    ST7789_StreamLaunch();          /* 两个半区都就绪, 发下一块 */
#endif
}

/* ========================================================================== */
/*  4. 底层 SPI 传输（轮询 / DMA）                                            */
/* ========================================================================== */

/**
 * @brief 轮询方式发送数据（CPU 阻塞直到 SPI 发送完成）
 * @param data 数据指针
 * @param len  字节数
 * @note  不依赖任何中断，因此可在中断上下文(ISR)安全调用。
 */
static void ST7789_IO_TransmitPolling(const uint8_t *data, uint16_t len)
{
    HAL_SPI_Transmit(&ST7789_SPI_PORT, data, len, HAL_MAX_DELAY);
}

#ifdef USE_DMA
/**
 * @brief 启动一次 SPI DMA 发送并等待真正完成（依赖 EOT 回调标志）
 * @param data 数据指针
 * @param len  字节数
 * @note  内部死等 s_spi_tx_done，靠 SPI EOT 中断置位；该中断链路保证必然触发
 *        （前提：SPI2 中断已使能）。仅适合在任务上下文使用，勿在流式 ISR 内调用。
 */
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
 * @brief 通用 SPI 发送（自动分块，根据阈值选择 DMA 或轮询）
 * @param data 数据指针
 * @param len  字节数
 * @note  HAL_SPI_Transmit_DMA 单次最大长度为 uint16_t(65535)，超过需分块。
 *        与流式传输互斥：进入前会先 ST7789_StreamWait() 等流结束。
 */
static void ST7789_IO_Transmit(const uint8_t *data, size_t len)
{
#ifdef USE_DMA
    /* 与流式传输互斥: 两者共用 SPI 外设和同一块 DMA 缓冲 */
    ST7789_StreamWait();
#endif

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
/*  5. 命令 / 数据发送原语                                                     */
/* ========================================================================== */

/**
 * @brief 发送 1 字节命令（带完整 CS 事务：选片→DC 拉低→发命令→取消选片）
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
 * @brief 发送 1 字节数据（带完整 CS 事务：选片→DC 拉高→发数据→取消选片）
 * @param data 数据字节
 * @note  适用于极小的控制数据（如颜色模式、gamma 单字节等）。
 */
static void ST7789_WriteSmallData(uint8_t data)
{
    ST7789_Select();
    ST7789_DC_Set();
    ST7789_IO_TransmitPolling(&data, sizeof(data));
    ST7789_UnSelect();
}

/**
 * @brief 发送数据缓冲区（带完整 CS 事务，大数据自动使用 DMA）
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
 * @brief 在已打开的 CS 事务内发送命令（不操作 CS）
 * @param cmd 命令字节
 * @note  调用前应已 ST7789_Select()，调用后 DC 保持低电平，供后续连发数据。
 */
static void ST7789_WriteCommandRaw(uint8_t cmd)
{
    ST7789_DC_Clr();
    ST7789_IO_TransmitPolling(&cmd, sizeof(cmd));
}

/**
 * @brief 在已打开的 CS 事务内发送数据（不操作 CS）
 * @param buff      数据指针
 * @param buff_size 数据字节数
 * @note  调用前应已 ST7789_Select() 且 DC 为高电平（写数据态）。
 */
static void ST7789_WriteDataRaw(const uint8_t *buff, size_t buff_size)
{
    ST7789_DC_Set();
    ST7789_IO_Transmit(buff, buff_size);
}

/* ========================================================================== */
/*  6. 显示窗口与旋转                                                         */
/* ========================================================================== */

/**
 * @brief 设置显示窗口（不带 CS 控制，用于已打开的 CS 事务）
 * @param x0,y0 左上角坐标（含）
 * @param x1,y1 右下角坐标（含）
 * @note  发送 CASET/RASET/RAMWR 三条命令，调用后 DC 保持高电平，
 *        调用方继续写入像素数据即可。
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
 * @brief 设置显示窗口（纯轮询版，专供流式引擎 / 中断上下文调用）
 * @param x0,y0 左上角坐标（含）
 * @param x1,y1 右下角坐标（含）
 * @note  与 ST7789_SetAddressWindowRaw 有两处关键差异，都是流式引擎的硬性要求：
 *        1. 数据字节改走 ST7789_IO_TransmitPolling，绕开 ST7789_IO_Transmit ——
 *           后者开头会调 ST7789_StreamWait()，而 ST7789_StreamStart 在调用本函数
 *           之前已把 s_stream.busy 置 1，于是形成"等自己"的永久自死锁(CPU 卡死；
 *           若从 DCMI 帧回调进入，还会连带饿死 SysTick，整机停摆)。
 *           轮询发送也不依赖 SPI EOT 中断标志，因此在高优先级 ISR 中调用
 *           不会因优先级反转而死锁。
 *        2. 末尾显式 ST7789_DC_Set()，让函数返回后处于"写数据态"。
 *           ST7789_StreamLaunch() 直接启动 SPI DMA 且完全不操作 DC，若 DC 仍停在
 *           RAMWR 命令后的低电平，后续像素会被 ST7789 当成命令解析，屏幕不会更新。
 *           (阻塞路径依赖 ST7789_WriteDataRaw 内部的 DC_Set，所以没暴露此问题。)
 */
static void ST7789_SetAddressWindowRawPolling(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t col[4] = {
        (uint8_t)(x0 >> 8), (uint8_t)(x0 & 0xFFU),
        (uint8_t)(x1 >> 8), (uint8_t)(x1 & 0xFFU)
    };
    uint8_t row[4] = {
        (uint8_t)(y0 >> 8), (uint8_t)(y0 & 0xFFU),
        (uint8_t)(y1 >> 8), (uint8_t)(y1 & 0xFFU)
    };

    ST7789_WriteCommandRaw(ST7789_CASET);        /* 命令本身已是轮询发送, ISR 安全 */
    ST7789_DC_Set();
    ST7789_IO_TransmitPolling(col, sizeof(col));

    ST7789_WriteCommandRaw(ST7789_RASET);
    ST7789_DC_Set();
    ST7789_IO_TransmitPolling(row, sizeof(row));

    ST7789_WriteCommandRaw(ST7789_RAMWR);
    ST7789_DC_Set();                             /* 进入写数据态, 供 DMA 直接发像素 */
}

/**
 * @brief 设置显示方向（旋转）
 * @param m 旋转参数 0~3
 * @note  本项目用 ST7789_ROTATION(在 st7789.h) 决定默认方向；色彩顺序固定 RGB(非 BGR)。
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
/*  7. 颜色与缓冲辅助                                                         */
/* ========================================================================== */

/**
 * @brief 将 RGB565 颜色按大端字节序交换（用于填充 DMA 缓冲 / 像素转换）
 * @param color 小端 RGB565 颜色
 * @return 大端字节序的 RGB565（高字节在前，符合 ST7789 SPI 接收约定）
 * @note  STM32 为小端，ST7789 SPI 接收高字节在前。例如 RED=0xF800
 *        内存顺序为 [0x00, 0xF8]，DMA 发送后显示会解析为 0x00F8。
 *        交换后内存值为 0x00F8，实际发送 [0xF8, 0x00]，显示解析为 0xF800。
 */
static inline uint16_t ST7789_ColorSwapBytes(uint16_t color)
{
    return (uint16_t)((color >> 8) | (color << 8));
}

#ifdef USE_DMA
/**
 * @brief 用指定颜色填充 DMA 半缓冲（大端字节序）
 * @param color RGB565 颜色
 * @param count 像素数，不得超过 ST7789_HALF_PIXELS（只使用 bank0）
 * @note  仅填充 bank0 起始的前 count 个像素，用于整屏/矩形纯色填充。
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
/*  8. DMA 流式传输引擎（双缓冲 + 半传输中断）                                */
/* ========================================================================== */

#ifdef USE_DMA

/**
 * @brief D-Cache 回写（clean），保证 DMA 能看到 CPU 刚写入的像素
 * @param addr 缓冲起始地址
 * @param len  缓冲字节数
 * @note  当前工程未开启 D-Cache，这里是空实现。若以后启用 D-Cache，
 *        在 st7789.h 把 ST7789_DMA_CACHE_MAINTENANCE 置 1 即可生效；
 *        否则 CPU 写入 s_dma_buf 的像素可能闷在缓存里，SPI DMA 会发出旧数据。
 *        地址/长度按 32 字节缓存行对齐处理。
 */
static void ST7789_DmaClean(const void *addr, uint32_t len)
{
#if ST7789_DMA_CACHE_MAINTENANCE
    uint32_t start = ((uint32_t)addr) & ~0x1FU;
    uint32_t size  = (len + (((uint32_t)addr) & 0x1FU) + 0x1FU) & ~0x1FU;

    SCB_CleanDCache_by_Addr((uint32_t *)start, size);
#else
    (void)addr;
    (void)len;
#endif
}

/**
 * @brief 调用生产者填充指定的半缓冲区
 * @param bank 0 = bank0(缓冲前半段), 1 = bank1(缓冲后半段)
 * @note  取 max_px（本次最多要的像素数）交给生产者回调，得到实际像素数 n；
 *        生产者返回数超过请求数时截断。完成后对这块内存做 D-Cache clean，
 *        并扣减剩余计数。
 */
static void ST7789_StreamRefill(uint8_t bank)
{
    uint16_t *dst = (bank == 0U) ? s_dma_buf : &s_dma_buf[ST7789_HALF_PIXELS];
    uint16_t max_px;
    uint16_t n = 0U;

    max_px = (s_stream.remaining > (uint32_t)ST7789_HALF_PIXELS)
             ? ST7789_HALF_PIXELS
             : (uint16_t)s_stream.remaining;

    if ((s_stream.producer != NULL) && (max_px > 0U)) {
        n = s_stream.producer(dst, max_px, s_stream.block_index, s_stream.ctx);
        if (n > max_px) {
            n = max_px;
        }
        s_stream.block_index++;
        ST7789_DmaClean(dst, (uint32_t)n * 2U);
    }

    s_stream.valid[bank] = n;
    s_stream.remaining  -= n;       /* n <= max_px <= remaining, 不会下溢 */
}

/**
 * @brief 启动一个 DMA 块
 * @note  常规块 = bank0 + bank1 两个半区；若数据只剩 bank0，则发一个短块。
 *        两个半区在内存中连续，短块可以直接从缓冲区起始地址发送。
 *        本函数把 s_stream.active 置 1，随后由 SPI 中断推进流水线。
 */
static void ST7789_StreamLaunch(void)
{
    uint32_t len_px;

    if (s_stream.tail_only != 0U) {
        len_px               = s_stream.valid[0];
        s_stream.valid[1]    = 0U;
        s_stream.final_block = 1U;
    } else {
        len_px               = (uint32_t)s_stream.valid[0] + (uint32_t)s_stream.valid[1];
        s_stream.final_block = (s_stream.remaining == 0U) ? 1U : 0U;
    }

    if (len_px == 0U) {
        ST7789_StreamFinish();      /* 生产者没给出数据: 直接收尾 */
        return;
    }

    s_stream.active = 1U;
    if (HAL_SPI_Transmit_DMA(&ST7789_SPI_PORT, (uint8_t *)s_dma_buf,
                             (uint16_t)(len_px * 2U)) != HAL_OK) {
        s_stream.active = 0U;
        ST7789_StreamFinish();
    }
}

/**
 * @brief 收尾：拉高 CS，清空状态机，通知上层应用
 * @note  在最后一块发完后（或主动中止/出错时）调用；调用 done 回调由上层处理
 *        后续动作（如摄像头链路的"推屏完成→重启抓帧"）。
 */
static void ST7789_StreamFinish(void)
{
    ST7789_DoneFn done = s_stream.done;
    void *ctx          = s_stream.ctx;

    s_stream.active      = 0U;
    s_stream.busy        = 0U;
    s_stream.final_block = 0U;
    s_stream.tail_only   = 0U;
    s_stream.producer    = NULL;
    s_stream.done        = NULL;

    ST7789_UnSelect();

    if (done != NULL) {
        done(ctx);
    }
}

/**
 * @brief 查询流式引擎是否正在传输
 * @return 1 = 忙（有帧正在推屏），0 = 空闲
 */
uint8_t ST7789_StreamIsBusy(void)
{
    return s_stream.busy;
}

/**
 * @brief 阻塞等待当前流传输完成
 * @note  供阻塞式接口(ST7789_IO_Transmit / 普通绘图)在占用 SPI 前调用，
 *        避免与流式引擎抢外设。
 */
void ST7789_StreamWait(void)
{
    while (s_stream.busy != 0U) {
        __NOP();
    }
}

/**
 * @brief 主动中止当前流传输（不触发 done 回调）
 * @note  先清 active 再停 DMA，防止随后的 EOT 回调继续推进流水线造成重复收尾；
 *        done 置 NULL 表示主动取消，上层不应收到"完成"通知。
 */
void ST7789_StreamAbort(void)
{
    if (s_stream.busy == 0U) {
        return;
    }
    /* 先清 active 再停 DMA, 防止随后的 EOT 回调继续推进流水线造成重复收尾 */
    s_stream.active = 0U;
    s_stream.done   = NULL;         /* 主动中止不触发完成回调 */
    (void)HAL_SPI_DMAStop(&ST7789_SPI_PORT);
    ST7789_StreamFinish();
}

/**
 * @brief 启动一次流式传输（核心入口）
 * @param xSta,ySta 窗口左上角坐标
 * @param xEnd,yEnd 窗口右下角坐标（含）
 * @param producer  生产者回调（逐半区产出像素，可在 ISR 执行）
 * @param ctx       生产者上下文
 * @param done      整帧完成回调（推屏结束后调用）
 * @return HAL_OK 成功；HAL_BUSY 已有流在跑；HAL_ERROR 参数非法
 * @note  流程：校验参数→填状态机→选片→纯轮询设窗口(DC 拉高)→先填两个半区→
 *        启动首块 DMA。后续块由 SPI 中断(HT/TC)自动推进，整帧发完回调 done。
 *        每帧仅调一次，下一帧由 done 回调里再次调用本函数（帧节流式循环）。
 */
HAL_StatusTypeDef ST7789_StreamStart(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd,
                                     ST7789_ProducerFn producer, void *ctx, ST7789_DoneFn done)
{
    uint32_t total;

    if (s_stream.busy != 0U) {
        return HAL_BUSY;
    }
    if ((xSta >= ST7789_WIDTH) || (ySta >= ST7789_HEIGHT) || (xSta > xEnd) || (ySta > yEnd)) {
        return HAL_ERROR;
    }
    if (xEnd >= ST7789_WIDTH)  { xEnd = ST7789_WIDTH  - 1U; }
    if (yEnd >= ST7789_HEIGHT) { yEnd = ST7789_HEIGHT - 1U; }
    if (producer == NULL) {
        return HAL_ERROR;
    }

    total = ((uint32_t)(xEnd - xSta + 1U)) * ((uint32_t)(yEnd - ySta + 1U));

    s_stream.producer    = producer;
    s_stream.ctx         = ctx;
    s_stream.done        = done;
    s_stream.remaining   = total;
    s_stream.block_index = 0U;
    s_stream.valid[0]    = 0U;
    s_stream.valid[1]    = 0U;
    s_stream.active      = 0U;
    s_stream.final_block = 0U;
    s_stream.tail_only   = 0U;
    s_stream.busy        = 1U;

    ST7789_Select();
    /* 必须用纯轮询版: 此刻 s_stream.busy 已为 1, 普通版内部的 StreamWait() 会等自己
     * 造成永久死锁; 且轮询版会在末尾把 DC 拉高, 保证随后的 DMA 像素不被当命令。 */
    ST7789_SetAddressWindowRawPolling(xSta, ySta, xEnd, yEnd);   /* 返回后处于写数据态(DC=1) */

    /* 先把两个半区都填满再起 DMA, 保证第一块就有完整数据 */
    ST7789_StreamRefill(0U);
    if (s_stream.remaining == 0U) {
        s_stream.tail_only = 1U;    /* 数据量不足一个半区 */
    }
    if (s_stream.tail_only == 0U) {
        ST7789_StreamRefill(1U);
    }

    ST7789_StreamLaunch();
    return HAL_OK;
}

#endif /* USE_DMA */

/* ========================================================================== */
/*  9. 内置生产者（供流式引擎调用）                                           */
/* ========================================================================== */

#ifdef USE_DMA

/** 纯色生产者的上下文 */
typedef struct {
    uint16_t color;
} ST7789_SolidCtx;

static ST7789_SolidCtx s_solid_ctx;

/**
 * @brief 纯色生产者：把整半区填成同一颜色（大端字节序）
 * @param dst        目标半区缓冲
 * @param max_px     本次最多可写的像素数
 * @param block_index 块序号（纯色用不到）
 * @param ctx        上下文（ST7789_SolidCtx*）
 * @return 实际写入的像素数
 */
static uint16_t ST7789_ProduceSolid(uint16_t *dst, uint16_t max_px, uint32_t block_index, void *ctx)
{
    const ST7789_SolidCtx *c = (const ST7789_SolidCtx *)ctx;
    uint16_t v = ST7789_ColorSwapBytes(c->color);
    uint16_t i;

    (void)block_index;
    for (i = 0U; i < max_px; i++) {
        dst[i] = v;
    }
    return max_px;
}

/**
 * @brief 流式填充矩形（纯色）入口
 * @param xSta,ySta,xEnd,yEnd 矩形范围（含）
 * @param color     RGB565 颜色
 * @param done      整帧完成回调
 * @return HAL_OK / HAL_BUSY（已有流在跑）
 * @note  用内置纯色生产者发起一次流式传输，比阻塞式 ST7789_Fill 更快且释放 CPU。
 */
HAL_StatusTypeDef ST7789_StreamFill(uint16_t xSta, uint16_t ySta, uint16_t xEnd, uint16_t yEnd,
                                    uint16_t color, ST7789_DoneFn done)
{
    if (s_stream.busy != 0U) {
        return HAL_BUSY;
    }
    s_solid_ctx.color = color;
    return ST7789_StreamStart(xSta, ySta, xEnd, yEnd, ST7789_ProduceSolid, &s_solid_ctx, done);
}

/** 图像生产者的上下文 */
typedef struct {
    const uint16_t *src;
} ST7789_ImageCtx;

static ST7789_ImageCtx s_image_ctx;

/**
 * @brief 图像生产者：把内存中的小端 RGB565 图像逐块转换为大端发往屏幕
 * @param dst        目标半区缓冲
 * @param max_px     本次最多可写的像素数
 * @param block_index 块序号（用于定位源图偏移 = block_index * HALF_PIXELS）
 * @param ctx        上下文（ST7789_ImageCtx*）
 * @return 实际写入的像素数
 * @note  内部做 __REV16 把"小端 RGB565"转成 ST7789 需要的"高字节在前"格式。
 */
static uint16_t ST7789_ProduceImage(uint16_t *dst, uint16_t max_px, uint32_t block_index, void *ctx)
{
    const uint16_t *src = ((const ST7789_ImageCtx *)ctx)->src;
    uint16_t i;

    src += (uint32_t)block_index * (uint32_t)ST7789_HALF_PIXELS;

    /* 小端 RGB565 -> ST7789 需要的字节序(高字节在前) */
    for (i = 0U; i < max_px; i++) {
        dst[i] = (uint16_t)__REV16(src[i]);
    }
    return max_px;
}

/**
 * @brief 流式显示内存图像入口
 * @param x,y   起点坐标
 * @param w,h   图像宽高（像素）
 * @param data  小端 RGB565 图像数据（行优先）
 * @param done  整帧完成回调
 * @return HAL_OK / HAL_BUSY / HAL_ERROR
 * @note  用内置图像生产者发起流式传输；超出屏幕部分自动裁剪。
 */
HAL_StatusTypeDef ST7789_StreamImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                     const uint16_t *data, ST7789_DoneFn done)
{
    if (s_stream.busy != 0U) {
        return HAL_BUSY;
    }
    if ((w == 0U) || (h == 0U) || (data == NULL)) {
        return HAL_ERROR;
    }
    if ((x >= ST7789_WIDTH) || (y >= ST7789_HEIGHT)) {
        return HAL_ERROR;
    }
    if (((uint32_t)x + w) > ST7789_WIDTH)  { w = ST7789_WIDTH  - x; }
    if (((uint32_t)y + h) > ST7789_HEIGHT) { h = ST7789_HEIGHT - y; }

    s_image_ctx.src = data;
    return ST7789_StreamStart(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U),
                              ST7789_ProduceImage, &s_image_ctx, done);
}

#endif /* USE_DMA */

/* ========================================================================== */
/* 10. 初始化                                                                 */
/* ========================================================================== */

/**
 * @brief 初始化 ST7789 控制器（复位序列 + 寄存器配置 + 清屏）
 * @note  必须在 SPI/GPIO 外设已初始化后调用。包含：
 *        - 硬件复位（RST 拉低再拉高）；
 *        - 像素格式 RGB565、 porch/gamma/电压等寄存器按模组默认值配置；
 *        - 旋转方向取 ST7789_ROTATION；
 *        - 退出睡眠、开显示；最后整屏填黑。
 *        若开启 USE_DMA，会先把 DMA 缓冲清零。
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
/* 11. 基础绘图（阻塞式）                                                     */
/* ========================================================================== */

/**
 * @brief 填充整个屏幕
 * @param color 填充颜色（RGB565 小端）
 */
void ST7789_Fill_Color(uint16_t color)
{
    ST7789_Fill(0, 0, ST7789_WIDTH - 1, ST7789_HEIGHT - 1, color);
}

/**
 * @brief 画一个像素
 * @param x,y   坐标
 * @param color 颜色（RGB565 小端）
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
 * @brief 填充矩形区域（阻塞式，小屏数据可走 DMA 块）
 * @param xSta,ySta 左上角坐标（含）
 * @param xEnd,yEnd 右下角坐标（含）
 * @param color     填充颜色（RGB565 小端）
 * @note  超界自动裁剪。USE_DMA 时按 ST7789_DMA_BUF_LINES 分块 DMA 发送；
 *        否则逐像素轮询（慢，仅小区域可用）。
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
 * @brief 画一个 3x3 的大像素（以 (x,y) 为中心）
 * @param x,y   中心坐标
 * @param color 颜色（RGB565 小端）
 * @note  本质是对 ST7789_Fill 的 3x3 封装，边界处自动跳过。
 */
void ST7789_DrawPixel_4px(uint16_t x, uint16_t y, uint16_t color)
{
    if (x == 0 || x >= ST7789_WIDTH - 1 || y == 0 || y >= ST7789_HEIGHT - 1) {
        return;
    }
    ST7789_Fill(x - 1, y - 1, x + 1, y + 1, color);
}

/* ========================================================================== */
/* 12. 图形基元（阻塞式）                                                     */
/* ========================================================================== */

/**
 * @brief Bresenham 画线
 * @param x0,y0 起点
 * @param x1,y1 终点
 * @param color 颜色（RGB565 小端）
 * @note  对每个像素单独设窗口+写数据；短线段可用，长线建议改用流式/DMA 批量。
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
 * @brief 画矩形边框（由四条边线组成）
 * @param x1,y1 左上角
 * @param x2,y2 右下角
 * @param color 颜色（RGB565 小端）
 */
void ST7789_DrawRectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    ST7789_DrawLine(x1, y1, x2, y1, color);
    ST7789_DrawLine(x1, y1, x1, y2, color);
    ST7789_DrawLine(x1, y2, x2, y2, color);
    ST7789_DrawLine(x2, y1, x2, y2, color);
}

/**
 * @brief 画圆（Bresenham 中点圆算法）
 * @param x0,y0 圆心
 * @param r     半径
 * @param color 颜色（RGB565 小端）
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
 * @brief 显示内存中的图像（阻塞式）
 * @param x,y   起点坐标
 * @param w,h   图像宽高
 * @param data  小端 RGB565 图像数据（行优先）
 * @note  输入为小端 RGB565，函数内部转换为大端字节序。超出屏幕部分自动裁剪。
 *        USE_DMA 时按 ST7789_DMA_BUF_LINES 分块：先交换字节入 s_dma_buf 再 DMA 发出。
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
 * @brief 颜色反色开关
 * @param invert 1 = 反色(ST7789_INVON)，0 = 正常(ST7789_INVOFF)
 */
void ST7789_InvertColors(uint8_t invert)
{
    ST7789_WriteCommand(invert ? ST7789_INVON : ST7789_INVOFF);
}

/* ========================================================================== */
/* 13. 文本                                                                   */
/* ========================================================================== */

/**
 * @brief 在指定位置写一个字符
 * @param x,y      起点坐标（字符左上角）
 * @param ch       要写的字符（空格~'~'，按字体表偏移）
 * @param font     字体定义（含 width/height/data）
 * @param color    前景色（RGB565 小端）
 * @param bgcolor  背景色（RGB565 小端）
 * @note  逐行取字形位，前景位写 color、背景位写 bgcolor；每行整体写入（行缓冲）。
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
 * @brief 写字符串（支持自动换行和 '\n'）
 * @param x,y      起点坐标
 * @param str      以 '\0' 结尾的字符串
 * @param font     字体定义
 * @param color    前景色（RGB565 小端）
 * @param bgcolor  背景色（RGB565 小端）
 * @note  超出屏宽自动回到行首换行；遇 '\n' 换行；超屏高停止。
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
/* 14. 扩展图形（阻塞式）                                                     */
/* ========================================================================== */

/**
 * @brief 填充矩形（宽/高版本，自动裁剪超界）
 * @param x,y   起点坐标
 * @param w,h   宽、高（像素）
 * @param color 颜色（RGB565 小端）
 * @note  对 ST7789_Fill 的封装，参数为宽高而非右下角坐标。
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
 * @brief 画三角形边框（由三条边线组成）
 * @param x1,y1,x2,y2,x3,y3 三个顶点
 * @param color 颜色（RGB565 小端）
 */
void ST7789_DrawTriangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t x3, uint16_t y3, uint16_t color)
{
    ST7789_DrawLine(x1, y1, x2, y2, color);
    ST7789_DrawLine(x2, y2, x3, y3, color);
    ST7789_DrawLine(x3, y3, x1, y1, color);
}

/**
 * @brief 填充三角形（扫描线算法）
 * @param x1,y1,x2,y2,x3,y3 三个顶点
 * @param color 颜色（RGB565 小端）
 * @note  沿主轴逐像素推进，对每条扫描线画一条到第三顶点的线段，形成实心填充。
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
 * @brief 填充圆（实心圆盘）
 * @param x0,y0 圆心
 * @param r     半径
 * @param color 颜色（RGB565 小端）
 * @note  中点圆算法计算边界，对每条水平弦画一条直径线段，形成实心圆。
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
/* 15. 显示控制                                                               */
/* ========================================================================== */

/**
 * @brief 开关 Tearing Effect（撕裂效应同步信号）
 * @param tear 1 = 开启(ST7789_TEON)，0 = 关闭(ST7789_TEOFF)
 * @note  TE 信号用于与帧刷新同步，避免高速写屏时的撕裂；本驱动默认不用。
 */
void ST7789_TearEffect(uint8_t tear)
{
    ST7789_WriteCommand(tear ? ST7789_TEON : ST7789_TEOFF);
}

/* ========================================================================== */
/* 16. 自检测试                                                               */
/* ========================================================================== */

/**
 * @brief 简单的自检演示函数（颜色轮 + 图形/字体演示）
 * @note  仅用于验证屏与驱动是否正常，不用于产品逻辑。依赖 WHITE/RED/... 等色宏
 *        与各 FontDef 字体（定义在 st7789.h）。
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
