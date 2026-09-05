/**
 ****************************************************************************************************
 * @file        dcmi.c
 * @author      正点原子团队，当前工程已做 NT99141 适配
 * @version     V1.0
 * @date        2020-04-03
 * @brief       STM32H750 DCMI 摄像头接口驱动
 ****************************************************************************************************
 */

#include "./BSP/LED/led.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/DCMI/dcmi.h"
#include "./BSP/NT99141/nt99141.h"


uint8_t g_ov_frame = 0;                 /* 帧计数 */
extern void jpeg_data_process(void);    /* 兼容旧函数名；当前由 YUV 显示模块用于每帧同步 */
void (*dcmi_frame_callback)(void) = 0;   /* 可选的帧边界回调，供RGB诊断模块使用 */
volatile uint8_t g_dcmi_resync_request = 0; /* DCMI溢出/同步错误后的重同步请求 */
volatile uint32_t g_dcmi_ovr_count = 0;     /* DCMI溢出计数 */
volatile uint32_t g_dcmi_err_count = 0;     /* DCMI同步错误计数 */
volatile uint32_t g_dcmi_dma_err_count = 0; /* DCMI接收DMA错误计数 */

/**
 * @brief       DCMI 中断服务函数
 * @note        每收到一帧图像后，复位 LCD 流式写入位置并更新帧计数。
 */
void DCMI_IRQHandler(void)
{
    uint32_t misr;

    misr = DCMI->MISR;

    if (misr & (1 << 1))        /* FIFO溢出，说明CPU/DMA/LCD写屏节奏被打断 */
    {
        DCMI->ICR |= 1 << 1;
        g_dcmi_ovr_count++;
        g_dcmi_resync_request = 1;
    }

    if (misr & (1 << 2))        /* 同步错误，通常会导致帧拼接或颜色错位 */
    {
        DCMI->ICR |= 1 << 2;
        g_dcmi_err_count++;
        g_dcmi_resync_request = 1;
    }

    if (DCMI->MISR & 0X01)      /* 捕获到一帧图像 */
    {
        if (dcmi_frame_callback != 0)
        {
            dcmi_frame_callback();  /* RGB等新模块使用独立帧同步处理 */
        }
        else
        {
            jpeg_data_process();    /* 未注册新回调时，沿用YUV流式显示同步 */
        }
        DCMI->ICR |= 1 << 0;    /* 清除帧中断标志 */
        LED1_TOGGLE();          /* LED1 翻转，方便观察帧中断 */
        g_ov_frame++;
    }
}

/**
 * @brief       初始化 DCMI 使用的 DMA1_Stream1
 * @param       mem0addr: DMA 缓冲区 0 地址
 * @param       mem1addr: DMA 缓冲区 1 地址；单缓冲时填 0
 * @param       memsize : DMA 传输长度，单位由 memblen 决定
 * @param       memblen : 存储器数据宽度，0=8 位，1=16 位，2=32 位
 * @param       meminc  : 存储器地址自增，0=不自增，1=自增
 */
void dcmi_dma_init(uint32_t mem0addr, uint32_t mem1addr, uint16_t memsize, uint8_t memblen, uint8_t meminc)
{
    uint32_t tempreg = 0;

    RCC->AHB1ENR |= 1 << 0;             /* 使能 DMA1 时钟 */
    RCC->D3AMR |= 1 << 0;               /* 使能 DMAMUX 时钟 */

    while (DMA1_Stream1->CR & 0X01);    /* 等待 DMA 关闭 */

    /* DMAMUX1_Channel1 对应 DMA1_Stream1，75 为 DCMI 请求号。 */
    DMAMUX1_Channel1->CCR = 75;

    DMA1->LIFCR |= 0X3D << (6 * 1);     /* 清除 DMA1_Stream1 相关标志 */
    DMA1_Stream1->FCR = DMA_SxFCR_FEIE; /* 直接模式，并使能FIFO错误中断 */

    DMA1_Stream1->PAR = (uint32_t)&DCMI->DR; /* 外设地址：DCMI 数据寄存器 */
    DMA1_Stream1->M0AR = mem0addr;      /* 缓冲区 0 */
    DMA1_Stream1->M1AR = mem1addr;      /* 缓冲区 1 */
    DMA1_Stream1->NDTR = memsize;       /* 传输长度 */

    tempreg |= 0 << 6;                  /* 外设到存储器 */
    tempreg |= 1 << 8;                  /* 循环模式 */
    tempreg |= 0 << 9;                  /* 外设地址不自增 */
    tempreg |= meminc << 10;            /* 存储器地址自增配置 */
    tempreg |= 2 << 11;                 /* 外设数据宽度：32 位 */
    tempreg |= memblen << 13;           /* 存储器数据宽度 */
    tempreg |= 2 << 16;                 /* 高优先级 */
    tempreg |= 0 << 21;                 /* 外设突发：单次传输 */
    tempreg |= 0 << 23;                 /* 存储器突发：单次传输 */

    if (mem1addr)                       /* 双缓冲模式 */
    {
        tempreg |= 1 << 18;             /* 使能双缓冲 */
        tempreg |= 1 << 4;              /* 使能传输完成中断 */
        tempreg |= DMA_SxCR_TEIE;        /* 传输错误中断 */
        tempreg |= DMA_SxCR_DMEIE;       /* 直接模式错误中断 */
        sys_nvic_init(2, 3, DMA1_Stream1_IRQn, 2);
    }

    DMA1_Stream1->CR = tempreg;
}

/* DCMI DMA 接收完成回调函数，双缓冲模式下由 DMA 中断调用。 */
void (*dcmi_rx_callback)(void);

/**
 * @brief       DMA1_Stream1 中断服务函数
 */
void DMA1_Stream1_IRQHandler(void)
{
    uint32_t status;

    status = DMA1->LISR;

    if (status & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1 | DMA_LISR_FEIF1))
    {
        DMA1->LIFCR = DMA_LIFCR_CTEIF1 |
                      DMA_LIFCR_CDMEIF1 |
                      DMA_LIFCR_CFEIF1;
        g_dcmi_dma_err_count++;
        g_dcmi_resync_request = 1;
    }

    if (status & DMA_LISR_TCIF1)     /* DMA1_Stream1 传输完成 */
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1; /* 清除传输完成中断标志 */

        if (dcmi_rx_callback != 0)
        {
            dcmi_rx_callback();     /* 交给上层模块处理刚收到的数据块 */
        }
    }
}

/**
 * @brief       初始化 DCMI 接口 GPIO 和 DCMI 控制寄存器
 * @note        摄像头接口连线：
 *              D0~D7   -> PC6/PC7/PC8/PC9/PC11/PD3/PB8/PB9
 *              SCL/SDA -> PB10/PB11，由 SCCB 模块初始化
 *              VSYNC   -> PB7
 *              HREF    -> PA4
 *              PCLK    -> PA6
 *              RESET   -> PA7
 *              PWDN    -> PC4
 */
void dcmi_init(void)
{
    uint32_t tempreg = 0;

    RCC->AHB4ENR |= 1 << 0;     /* 使能 GPIOA 时钟 */
    RCC->AHB4ENR |= 1 << 1;     /* 使能 GPIOB 时钟 */
    RCC->AHB4ENR |= 1 << 2;     /* 使能 GPIOC 时钟 */
    RCC->AHB4ENR |= 1 << 3;     /* 使能 GPIOD 时钟 */
    RCC->AHB2ENR |= 1 << 0;     /* 使能 DCMI 时钟 */

    sys_gpio_set(GPIOA, SYS_GPIO_PIN4 | SYS_GPIO_PIN6,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_HIGH, SYS_GPIO_PUPD_NONE);
    sys_gpio_set(GPIOB, SYS_GPIO_PIN7 | SYS_GPIO_PIN8 | SYS_GPIO_PIN9,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_HIGH, SYS_GPIO_PUPD_NONE);
    sys_gpio_set(GPIOC, SYS_GPIO_PIN6 | SYS_GPIO_PIN7 | SYS_GPIO_PIN8 | SYS_GPIO_PIN9 | SYS_GPIO_PIN11,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_HIGH, SYS_GPIO_PUPD_NONE);
    sys_gpio_set(GPIOD, SYS_GPIO_PIN3,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_HIGH, SYS_GPIO_PUPD_NONE);

    sys_gpio_af_set(GPIOA, SYS_GPIO_PIN4, 13);  /* PA4  DCMI_HSYNC */
    sys_gpio_af_set(GPIOA, SYS_GPIO_PIN6, 13);  /* PA6  DCMI_PCLK */
    sys_gpio_af_set(GPIOB, SYS_GPIO_PIN7, 13);  /* PB7  DCMI_VSYNC */
    sys_gpio_af_set(GPIOC, SYS_GPIO_PIN6, 13);  /* PC6  DCMI_D0 */
    sys_gpio_af_set(GPIOC, SYS_GPIO_PIN7, 13);  /* PC7  DCMI_D1 */
    sys_gpio_af_set(GPIOC, SYS_GPIO_PIN8, 13);  /* PC8  DCMI_D2 */
    sys_gpio_af_set(GPIOC, SYS_GPIO_PIN9, 13);  /* PC9  DCMI_D3 */
    sys_gpio_af_set(GPIOC, SYS_GPIO_PIN11, 13); /* PC11 DCMI_D4 */
    sys_gpio_af_set(GPIOD, SYS_GPIO_PIN3, 13);  /* PD3  DCMI_D5 */
    sys_gpio_af_set(GPIOB, SYS_GPIO_PIN8, 13);  /* PB8  DCMI_D6 */
    sys_gpio_af_set(GPIOB, SYS_GPIO_PIN9, 13);  /* PB9  DCMI_D7 */

    DCMI->IER = 0x0;
    DCMI->ICR = 0x1F;
    DCMI->ESCR = 0x0;
    DCMI->ESUR = 0x0;
    DCMI->CWSTRTR = 0x0;
    DCMI->CWSIZER = 0x0;

    tempreg |= 0 << 1;      /* 连续采集模式 */
    tempreg |= 0 << 2;      /* 全帧采集 */
    tempreg |= 0 << 4;      /* 硬件同步 HSYNC/VSYNC */
    tempreg |= 1 << 5;      /* PCLK 上升沿采样 */
    tempreg |= 0 << 6;      /* HSYNC 低有效：当前板子在此模式下帧稳定 */
    tempreg |= 0 << 7;      /* VSYNC 低有效：当前板子在此模式下帧稳定 */
    tempreg |= 0 << 8;      /* 捕获所有帧 */
    tempreg |= 0 << 10;     /* 8 位数据总线 */
    DCMI->IER |= 1 << 0;    /* 使能帧中断 */
    DCMI->IER |= 1 << 1;    /* 使能FIFO溢出中断 */
    DCMI->IER |= 1 << 2;    /* 使能同步错误中断 */
    tempreg |= 1 << 14;     /* 使能 DCMI 模块 */
    DCMI->CR = tempreg;

    sys_nvic_init(2, 2, DCMI_IRQn, 2);
}

/**
 * @brief       启动 DCMI 采集并直接写 LCD
 * @note        旧直显接口保留，当前主路径使用 CAMERA_YUV 模块自己的启动函数。
 */
void dcmi_start(void)
{
    lcd_set_cursor(0, 0);
    lcd_write_ram_prepare();
    DMA1_Stream1->CR |= 1 << 0;
    DCMI->CR |= 1 << 0;
}

/**
 * @brief       停止 DCMI 和 DMA
 */
void dcmi_stop(void)
{
    DCMI->CR &= ~(1 << 0);

    while (DCMI->CR & 0X01);

    DMA1_Stream1->CR &= ~(1 << 0);
}

/******************************************************************************************/
/* 以下函数供 USMART 串口调试使用 */

/**
 * @brief       重新设置 LCD 显示窗口并启动 DCMI
 * @param       sx,sy       : LCD 起始坐标
 * @param       width,height: LCD 显示范围
 */
void dcmi_set_window(uint16_t sx, uint16_t sy, uint16_t width, uint16_t height)
{
    dcmi_stop();
    lcd_clear(WHITE);
    lcd_set_window(sx, sy, width, height);
    nt99141_outsize_set(0, 0, width, height);
    lcd_set_cursor(0, 0);
    lcd_write_ram_prepare();
    DMA1_Stream1->CR |= 1 << 0;
    DCMI->CR |= 1 << 0;
}

/**
 * @brief       通过串口调试 DCMI 采样边沿和同步极性
 * @param       pclk : PCLK 采样边沿，0=下降沿，1=上升沿
 * @param       hsync: HSYNC 有效电平，0=低有效，1=高有效
 * @param       vsync: VSYNC 有效电平，0=低有效，1=高有效
 */
void dcmi_cr_set(uint8_t pclk, uint8_t hsync, uint8_t vsync)
{
    DCMI->CR = 0;
    DCMI->CR |= pclk << 5;
    DCMI->CR |= hsync << 6;
    DCMI->CR |= vsync << 7;
    DCMI->CR |= 1 << 14;
    DCMI->CR |= 1 << 0;
}

/******************************************************************************************/
