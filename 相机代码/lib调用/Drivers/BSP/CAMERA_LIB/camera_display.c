/**
 ****************************************************************************************************
 * @file        camera_display.c
 * @brief       NT99141 RGB565 到 FSMC/8080 LCD 的最小显示模块
 * @note        相机初始化由 nt99141_stm32h750_board.lib 完成。
 *              本文件只负责 DCMI DMA 接收、中心裁剪和 RGB565 写屏。
 ****************************************************************************************************
 */

#include "camera_display.h"
#include "nt99141_stm32h750.h"
/*
 * [SPI屏替换点1：LCD驱动头文件]
 * 当前lcd.h是FMC/8080并口屏驱动。更换SPI屏时，如果新驱动没有继续提供
 * lcd_set_window()、lcd_write_ram_prepare()和lcddev等兼容接口，应替换此头文件，
 * 并同步修改下方标出的调用位置。
 */
#include "./BSP/LCD/lcd.h"

#define CAMERA_DEFAULT_SIZE         NT99141_SIZE_320X240/* 上电默认相机输出尺寸 */
#define CAMERA_DMA_BUFFER_ADDRESS   0x38000000UL         /* STM32H750 SRAM4起始地址 */
#define CAMERA_DMA_REQUEST          75U                  /* DMAMUX中的DCMI请求号 */
#define RGB565_PIXELS_PER_WORD      2U                   /* 一个32位字可保存两个16位像素 */
#define CAMERA_MAX_CHUNK_LINES      12U                  /* 320x240模式一次接收的行数 */
#define CAMERA_DMA_BUFFER_WORDS     \
    (CAMERA_DISPLAY_WIDTH * CAMERA_MAX_CHUNK_LINES / RGB565_PIXELS_PER_WORD)

/** 相机输入、中心裁剪和DMA分块参数。 */
typedef struct
{
    uint16_t input_width;       /* 相机实际输出宽度 */
    uint16_t input_height;      /* 相机实际输出高度 */
    uint16_t crop_x;            /* 320x240区域在输入画面中的水平起点 */
    uint16_t crop_y;            /* 320x240区域在输入画面中的垂直起点 */
    uint16_t lines_per_chunk;   /* 每次DMA完成中断包含的图像行数 */
    uint16_t words_per_chunk;   /* 每个DMA块包含的32位字数量 */
    uint16_t chunks_per_frame;  /* 一幅完整输入画面包含的DMA块数量 */
} camera_geometry_t;

/*
 * DMA缓冲区按最大1920个32位字分配。
 * 320x240模式每块12行，640x480模式每块6行，
 * 800x600模式每块4行，都不需要整帧缓冲区。
 * 两个缓冲区合计占用 SRAM4 的 15360 字节。
 */
/* 本工程固定使用 Keil ARMCC5，将 DCMI 双缓冲放在 SRAM4 起始地址。 */
static uint32_t g_camera_dma_buffer[2][CAMERA_DMA_BUFFER_WORDS]
    __attribute__((at(CAMERA_DMA_BUFFER_ADDRESS)));

/* 以下变量会在中断和主循环之间共享，因此使用volatile。 */
static volatile uint16_t g_camera_chunk;          /* 当前正在处理的DMA块编号 */
static volatile uint8_t g_camera_running;        /* 1表示相机采集和显示已经启动 */

static nt99141_size_t g_camera_size = CAMERA_DEFAULT_SIZE; /* 当前相机输出尺寸 */
static camera_geometry_t g_geometry =
{
    320U,   /* input_width */
    240U,   /* input_height */
    0U,     /* crop_x */
    0U,     /* crop_y */
    12U,    /* lines_per_chunk */
    1920U,  /* words_per_chunk */
    20U     /* chunks_per_frame */
};
static uint16_t g_lcd_x; /* 320x240画面在LCD中的水平起点 */
static uint16_t g_lcd_y; /* 320x240画面在LCD中的垂直起点 */

/**
 * @brief  根据相机输出尺寸自动计算DMA和中心裁剪参数
 */
static int camera_display_apply_geometry(nt99141_size_t size)
{
    uint16_t input_width;
    uint16_t input_height;
    uint16_t lines_per_chunk;

    switch (size)
    {
        case NT99141_SIZE_320X240:
            input_width = 320U;
            input_height = 240U;
            lines_per_chunk = 12U;
            break;

        case NT99141_SIZE_640X480:
            input_width = 640U;
            input_height = 480U;
            lines_per_chunk = 6U;
            break;

        case NT99141_SIZE_800X600:
            input_width = 800U;
            input_height = 600U;
            lines_per_chunk = 4U;
            break;

        default:
            return NT99141_ERROR_ARGUMENT;
    }

    /* 先保存当前模式的基础尺寸和分块方式。 */
    g_geometry.input_width = input_width;
    g_geometry.input_height = input_height;
    g_geometry.lines_per_chunk = lines_per_chunk;

    /* 从相机画面中心取出LCD需要的320x240区域。 */
    g_geometry.crop_x =
        (uint16_t)((input_width - CAMERA_DISPLAY_WIDTH) / 2U);
    g_geometry.crop_x &= 0xFFFEU; /* 一个32位字包含两个RGB565像素。 */
    g_geometry.crop_y =
        (uint16_t)((input_height - CAMERA_DISPLAY_HEIGHT) / 2U);

    /*
     * RGB565每像素16位，DCMI DMA按32位搬运，所以两个像素对应一个DMA字。
     * 例如640x480模式每块6行：640 * 6 / 2 = 1920个32位字。
     */
    g_geometry.words_per_chunk =
        (uint16_t)((uint32_t)input_width * lines_per_chunk /
                   RGB565_PIXELS_PER_WORD);
    /* 例如640x480模式：480 / 6 = 80个DMA块组成一幅输入画面。 */
    g_geometry.chunks_per_frame =
        (uint16_t)(input_height / lines_per_chunk);

    return NT99141_OK;
}

/**
 * @brief  把 LCD 写入位置复位到 320x240 显示窗口左上角
 */
static void camera_display_reset_lcd_window(void)
{
    /*
     * [SPI屏替换点2：设置显示窗口]
     * 当前函数最终通过FMC向LCD发送窗口命令。SPI屏应在其底层驱动中依次发送
     * “设置列地址、设置行地址、开始写显存”命令（常见命令为2A/2B/2C）。
     * 如果SPI驱动保留下面两个函数的接口，则本处可以不改。
     */
    /* 每幅画面开始前都让LCD写指针回到显示区域左上角。 */
    lcd_set_window(g_lcd_x, g_lcd_y,
                   CAMERA_DISPLAY_WIDTH, CAMERA_DISPLAY_HEIGHT);
    /* 向LCD发送“开始写显存”命令，后续写LCD_RAM的数据会自动递增地址。 */
    lcd_write_ram_prepare();
}

/**
 * @brief  关闭 DMA1 Stream1，并等待硬件确认
 */
static void camera_display_dma_disable(void)
{
    /* 清除Stream使能位，请求DMA停止。 */
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;

    /*
     * DMA可能正在完成最后一次总线访问，EN位不会立即清零。
     * 必须等硬件确认停止后，才能修改NDTR、M0AR、M1AR等配置。
     */
    while (DMA1_Stream1->CR & DMA_SxCR_EN)
    {
        /* DMA 关闭通常只需要几个总线周期。 */
    }
}

/**
 * @brief  配置 DCMI 使用的 DMA1 Stream1 双缓冲
 */
static void camera_display_dma_init(void)
{
    uint32_t control;

    /* 打开DMA1时钟，并允许DMA1访问D3域中的SRAM4。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->D3AMR |= 1U << 0;

    camera_display_dma_disable();

    /* DMA1 Stream1对应DMAMUX1 Channel1，将它连接到DCMI请求。 */
    DMAMUX1_Channel1->CCR = CAMERA_DMA_REQUEST;

    /* 配置Stream前清除上一次传输可能遗留的全部状态标志。 */
    DMA1->LIFCR = DMA_LIFCR_CFEIF1 |
                  DMA_LIFCR_CDMEIF1 |
                  DMA_LIFCR_CTEIF1 |
                  DMA_LIFCR_CHTIF1 |
                  DMA_LIFCR_CTCIF1;

    DMA1_Stream1->PAR = (uint32_t)&DCMI->DR;                    /* 数据来源：DCMI数据寄存器 */
    DMA1_Stream1->M0AR = (uint32_t)&g_camera_dma_buffer[0][0]; /* 双缓冲区0 */
    DMA1_Stream1->M1AR = (uint32_t)&g_camera_dma_buffer[1][0]; /* 双缓冲区1 */
    DMA1_Stream1->NDTR = g_geometry.words_per_chunk;           /* 一次接收一个图像块 */
    DMA1_Stream1->FCR = 0U;                                    /* 直接模式，不使能错误中断 */

    control = DMA_SxCR_CIRC |       /* 循环接收 */
              DMA_SxCR_MINC |       /* 内存地址递增 */
              DMA_SxCR_PSIZE_1 |    /* DCMI DR 按 32 位读取 */
              DMA_SxCR_MSIZE_1 |    /* 缓冲区按 32 位写入 */
              DMA_SxCR_PL_1 |       /* 高优先级 */
              DMA_SxCR_DBM |        /* 双缓冲模式 */
              DMA_SxCR_TCIE;        /* 只保留块完成中断 */
    DMA1_Stream1->CR = control;

    /* DMA块完成后进入DMA1_Stream1_IRQHandler处理已完成的缓冲区。 */
    NVIC_SetPriority(DMA1_Stream1_IRQn, 7U);
    NVIC_ClearPendingIRQ(DMA1_Stream1_IRQn);
    NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}

/**
 * @brief  从一个 DMA 块中取出中心列并写入 LCD
 * @param  source: DMA 块数据
 * @param  first_line: 本块内第一条有效行
 * @param  line_count: 本块内需要写入LCD的行数
 * @note   F11 为低字节先输出。DCMI 将每两个 RGB565 像素装入一个 32 位字，
 *         低 16 位是第一个像素，高 16 位是第二个像素。
 */
static void camera_display_write_crop(const uint32_t *source,
                                      uint16_t first_line,
                                      uint16_t line_count)
{
    uint16_t line;
    uint16_t x;
    const uint32_t *line_source;
    uint32_t word;

    /*
     * DMA绕过CPU Cache直接写SRAM。CPU读取前使对应Cache失效，
     * 确保下面取得的是相机刚写入的新数据，而不是Cache中的旧副本。
     */
    SCB_InvalidateDCache_by_Addr((uint32_t *)source,
                                (int32_t)(g_geometry.words_per_chunk * sizeof(uint32_t)));

    for (line = 0; line < line_count; line++)
    {
        /*
         * 跳过本块前面的无效行，再跳过每行左侧crop_x个像素，
         * line_source最终指向这一行中心320像素的第一个32位字。
         */
        line_source = source +
                      (uint32_t)(first_line + line) *
                      (g_geometry.input_width / RGB565_PIXELS_PER_WORD) +
                      (g_geometry.crop_x / RGB565_PIXELS_PER_WORD);

        for (x = 0; x < CAMERA_DISPLAY_WIDTH; x += 2U)
        {
            /* 一个word中正好有两个连续的RGB565像素。 */
            word = line_source[x / 2U];
            /*
             * [SPI屏替换点3：必须修改的像素输出]
             * 下面两句只适用于FMC内存映射LCD。换SPI屏后不能再写LCD->LCD_RAM，
             * 应把两个RGB565像素整理到SPI发送缓冲区，再批量发送。
             * 大多数SPI屏要求每个RGB565像素先发高8位、再发低8位；如果SPI配置
             * 为16位数据模式，也必须核对屏幕控制器要求的字节顺序。
             */
            /* F11模式下先写低16位像素，再写高16位像素。 */
            LCD->LCD_RAM = (uint16_t)(word & 0xFFFFU);
            LCD->LCD_RAM = (uint16_t)(word >> 16);
        }
    }
}

/**
 * @brief  返回DMA刚刚写完、现在可以由CPU读取的缓冲区
 * @note   CT位指向DMA当前正在写的缓冲区，已完成的是另一个缓冲区。
 */
static const uint32_t *camera_display_get_completed_buffer(void)
{
    /* CT=1表示DMA当前写M1，因此CPU应处理已经完成的M0。 */
    if (DMA1_Stream1->CR & DMA_SxCR_CT)
    {
        return &g_camera_dma_buffer[0][0];
    }

    /* CT=0表示DMA当前写M0，因此CPU应处理已经完成的M1。 */
    return &g_camera_dma_buffer[1][0];
}

/**
 * @brief  处理一个DMA块，只把与中心裁剪区域重叠的行写入LCD
 */
static void camera_display_process_chunk(const uint32_t *source)
{
    uint16_t chunk_top;
    uint16_t chunk_bottom;
    uint16_t crop_top;
    uint16_t crop_bottom;
    uint16_t visible_top;
    uint16_t visible_bottom;

    /* 把当前DMA块编号换算成它在整幅输入画面中的行号范围。 */
    chunk_top = (uint16_t)(g_camera_chunk * g_geometry.lines_per_chunk);
    chunk_bottom = (uint16_t)(chunk_top + g_geometry.lines_per_chunk);
    crop_top = g_geometry.crop_y;
    crop_bottom = (uint16_t)(crop_top + CAMERA_DISPLAY_HEIGHT);

    /* 当前块完全位于裁剪区域之外，不需要写LCD。 */
    if ((chunk_bottom <= crop_top) || (chunk_top >= crop_bottom))
    {
        return;
    }

    /* 取DMA块与垂直裁剪区域的交集。 */
    visible_top = (chunk_top < crop_top) ? crop_top : chunk_top;
    visible_bottom = (chunk_bottom > crop_bottom) ? crop_bottom : chunk_bottom;

    camera_display_write_crop(source,
                              (uint16_t)(visible_top - chunk_top),
                              (uint16_t)(visible_bottom - visible_top));
}

/**
 * @brief  DMA块号加一；处理完整帧后回到第0块并复位LCD窗口
 */
static void camera_display_advance_chunk(void)
{
    g_camera_chunk++;

    if (g_camera_chunk >= g_geometry.chunks_per_frame)
    {
        g_camera_chunk = 0U;
        /*
         * [SPI屏替换点4：一帧结束时的窗口复位]
         * 当前FMC写屏是同步完成的，所以此处可以立即重设窗口。若改用异步SPI DMA，
         * 必须确认上一块像素已经发送完成后再发新窗口命令，否则命令可能插入像素流。
         */
        camera_display_reset_lcd_window();
    }
}

/**
 * @brief  复位 DMA 块计数并启动连续采集
 */
static void camera_display_stream_restart(void)
{
    /* 先停止数据源，再停止DMA，防止重配过程中继续写缓冲区。 */
    nt99141_dcmi_stop();
    camera_display_dma_disable();

    /*
     * [SPI屏替换点5：重新采集前处理SPI状态]
     * 若使用SPI TX DMA，应在这里停止或等待当前SPI传输，并清空“忙/待发送”标志，
     * 防止相机重启后旧画面的剩余数据继续写入LCD。
     */

    g_camera_chunk = 0U;

    /* 按当前分辨率重新设置一次DMA传输数量和双缓冲地址。 */
    camera_display_dma_init();
    /* 不使用DCMI帧、行、溢出或同步错误中断。 */
    DCMI->IER = 0U;
    DCMI->ICR = 0x1FU;

    /* 启动顺序：准备LCD窗口 -> 启动DMA -> 启动DCMI采集。 */
    camera_display_reset_lcd_window();
    DMA1_Stream1->CR |= DMA_SxCR_EN;
    nt99141_dcmi_start();
    g_camera_running = 1U;
}

/**
 * @brief  启动相机显示
 */
int camera_display_start(void)
{
    nt99141_board_config_t config;
    int status;

    config = nt99141_board_config_default();
    config.sensor.size = CAMERA_DEFAULT_SIZE;
    config.sensor.format = NT99141_RGB565_F11;
    config.sensor.auto_exposure = 1U;
    config.sensor.auto_white_balance = 1U;
    config.sensor.saturation = 3U;
    config.sensor.sharpness = 6U;
    config.xclk_hz = 20000000UL;
    config.pclk_rising_edge = 1U;
    config.hsync_high_active = 0U;
    config.vsync_high_active = 0U;

    /* 先计算DMA块大小，后续初始化DMA时会直接使用这些参数。 */
    status = camera_display_apply_geometry(config.sensor.size);
    if (status != NT99141_OK)
    {
        return status;
    }

    /* 库负责XCLK、控制引脚、SCCB、相机寄存器和DCMI外设初始化。 */
    status = nt99141_board_init(&config);
    if (status != NT99141_OK)
    {
        return status;
    }

    g_camera_size = config.sensor.size;

    /*
     * [SPI屏替换点6：获取新屏幕尺寸]
     * 当前通过旧LCD驱动的lcddev.width/height计算居中位置。若SPI屏驱动不再提供
     * lcddev，应改用新驱动的宽高接口或固定尺寸宏。屏幕方向改变后也要更新宽高。
     */
    /* 将固定320x240相机窗口放到当前LCD的正中央。 */
    g_lcd_x = (lcddev.width > CAMERA_DISPLAY_WIDTH) ?
              (uint16_t)((lcddev.width - CAMERA_DISPLAY_WIDTH) / 2U) : 0U;
    g_lcd_y = (lcddev.height > CAMERA_DISPLAY_HEIGHT) ?
              (uint16_t)((lcddev.height - CAMERA_DISPLAY_HEIGHT) / 2U) : 0U;

    camera_display_stream_restart();
    return NT99141_OK;
}

/**
 * @brief  动态切换相机尺寸，同步更新DMA和裁剪参数
 */
int camera_display_set_size(nt99141_size_t size)
{
    nt99141_size_t old_size;
    int status;

    if (!g_camera_running)
    {
        return NT99141_ERROR_ARGUMENT;
    }

    if (size == g_camera_size)
    {
        return NT99141_OK;
    }

    /* 保留原尺寸，切换失败时可以恢复原来的采集配置。 */
    old_size = g_camera_size;
    status = camera_display_apply_geometry(size);
    if (status != NT99141_OK)
    {
        return status;
    }

    /* 修改相机输出尺寸前必须停止DCMI和DMA。 */
    g_camera_running = 0U;
    nt99141_dcmi_stop();
    camera_display_dma_disable();

    status = nt99141_set_size(size);
    if (status != NT99141_OK)
    {
        /* 相机拒绝新尺寸时恢复旧的DMA几何参数并重新启动。 */
        camera_display_apply_geometry(old_size);
        camera_display_stream_restart();
        return status;
    }

    g_camera_size = size;
    camera_display_stream_restart();
    return NT99141_OK;
}

/**
 * @brief  返回当前相机输出尺寸
 */
nt99141_size_t camera_display_get_size(void)
{
    return g_camera_size;
}

/**
 * @brief  停止显示
 */
void camera_display_stop(void)
{
    /* 先禁止后续块处理，再依次停止数据源、DMA和NVIC中断。 */
    g_camera_running = 0U;
    nt99141_dcmi_stop();
    camera_display_dma_disable();
    /*
     * [SPI屏替换点7：停止SPI发送]
     * 若使用SPI TX DMA，还要在这里停止SPI DMA、释放片选并清除发送状态。
    */
    NVIC_DisableIRQ(DMA1_Stream1_IRQn);
}

/**
 * @brief  DMA 双缓冲块完成中断
 */
void DMA1_Stream1_IRQHandler(void)
{
    uint32_t status;
    const uint32_t *completed_buffer;

    status = DMA1->LISR;

    if ((status & DMA_LISR_TCIF1) == 0U)
    {
        /* 不是本Stream的块完成事件，无需继续处理。 */
        return;
    }

    /* 清除本次DMA块完成标志。 */
    DMA1->LIFCR = DMA_LIFCR_CTCIF1;

    if (!g_camera_running)
    {
        /* 停止过程中不再把这一块写入LCD。 */
        return;
    }

    /*
     * [SPI屏替换点8：DMA中断中的显示处理]
     * 当前camera_display_process_chunk()会直接、同步地把像素写入FMC LCD。
     * 换SPI屏后不要在本中断中逐像素阻塞发送；推荐这里只记录已完成缓冲区和
     * 块号，再交给主循环或独立的SPI任务整理数据并启动另一路SPI TX DMA。
     * DCMI仍占用DMA1 Stream1，SPI发送DMA必须选择不冲突且受所选SPI支持的Stream。
     */
    /* 正常路径：取缓冲 -> 裁剪并写LCD -> 块号加一。 */
    completed_buffer = camera_display_get_completed_buffer();
    camera_display_process_chunk(completed_buffer);
    camera_display_advance_chunk();
}
