/**
 ****************************************************************************************************
 * @file        nt99141.c
 * @author      NT99141 Driver，基于正点原子 OV5640 驱动和 ESP32-Camera NT99141 驱动适配
 * @version     V1.0
 * @date        2024-06-09
 * @brief       STM32H750 平台 NT99141 摄像头驱动
 *
 * 与 OV5640 的主要差异：
 * 1. SCCB/I2C 地址不同：OV5640 常用 0x78，NT99141 当前检测到 0x54
 * 2. 芯片 ID 位置不同：NT99141 使用 0x3000/0x3001，ID 为 0x1410
 * 3. 输出格式寄存器不同：OV5640 使用 0x4300，NT99141 使用 0x32F0
 * 4. NT99141 无自动对焦马达，不需要 VCM/AF 相关代码
 * 5. PLL、时钟、缩放器寄存器与 OV5640 不同
 * 6. PCLK/HSYNC/VSYNC 极性控制在 0x3024
 *
 * SCCB/I2C 读写方式：16 位寄存器地址，高字节先发；数据为 8 位。
 ****************************************************************************************************
 */

#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"

#include "./BSP/OV5640/sccb.h"          /* 复用原 OV5640 的 SCCB/I2C 驱动 */
#include "./BSP/NT99141/nt99141.h"
#include "./BSP/NT99141/nt99141cfg.h"

/* 实际使用的 SCCB/I2C 地址，初始化自动扫描后更新 */
uint8_t g_nt99141_addr = NT99141_ADDR_DEF;


/**
 * @brief       读取 NT99141 寄存器
 * @param       reg : 16 位寄存器地址
 * @retval      读取到的 8 位寄存器值
 */
uint8_t nt99141_read_reg(uint16_t reg)
{
    uint8_t data = 0;
    sccb_start();
    sccb_send_byte(g_nt99141_addr);     /* 发送器件写地址 */
    sccb_send_byte(reg >> 8);           /* 发送寄存器地址高字节 */
    sccb_send_byte(reg);                /* 发送寄存器地址低字节 */

    /* NT99141 读寄存器时使用重复 START，比 STOP+START 更稳定。 */
    sccb_start();
    sccb_send_byte(g_nt99141_addr | 0X01); /* 发送器件读地址 */
    data = sccb_read_byte();             /* 读取数据 */
    sccb_nack();
    sccb_stop();
    return data;
}

static uint8_t nt99141_read_reg_stable(uint16_t reg)
{
    uint8_t a;
    uint8_t b;
    uint8_t c;

    a = nt99141_read_reg(reg);
    b = nt99141_read_reg(reg);

    if (a == b)
    {
        return a;
    }

    c = nt99141_read_reg(reg);

    if (a == c) return a;
    if (b == c) return b;

    if (a != 0xFF) return a;
    if (b != 0xFF) return b;
    return c;
}

/**
 * @brief       写入 NT99141 寄存器
 * @param       reg  : 16 位寄存器地址
 * @param       data : 要写入的 8 位数据
 * @retval      0 表示成功，1 表示失败
 */
uint8_t nt99141_write_reg(uint16_t reg, uint8_t data)
{
    uint8_t i;
    uint8_t res;

    for (i = 0; i < 5; i++)
    {
        res = 0;
        sccb_start();

        if (sccb_send_byte(g_nt99141_addr)) res = 1;    /* 发送器件写地址 */
        if (sccb_send_byte(reg >> 8)) res = 1;          /* 发送寄存器地址高字节 */
        if (sccb_send_byte(reg)) res = 1;               /* 发送寄存器地址低字节 */
        if (sccb_send_byte(data)) res = 1;              /* 发送数据 */

        sccb_stop();

        if (res == 0)
        {
            return 0;
        }

        delay_ms(5);
    }

    return res;
}

/**
 * @brief       写寄存器并回读校验
 * @note        部分 NT99141 寄存器写入后需要短暂等待。这里最多重试 5 次，
 *              用于关键尺寸、缩放、时钟寄存器，便于排查 SCCB 写入不稳定问题。
 * @param       reg : 16 位寄存器地址
 * @param       data: 要写入的数据
 * @retval      0 表示写入并校验成功，1 表示失败
 */
static uint8_t nt99141_write_reg_check(uint16_t reg, uint8_t data)
{
    uint8_t i;
    uint8_t rd;

    for (i = 0; i < 5; i++)
    {
        if (nt99141_write_reg(reg, data) == 0)
        {
            delay_us(200);
            rd = nt99141_read_reg_stable(reg);

            if (rd == data)
            {
                return 0;
            }
        }

        delay_ms(5);
    }

    delay_ms(5);
    rd = nt99141_read_reg_stable(reg);
    if (rd == data)
    {
        return 0;
    }

    printf("NT99141 write verify fail: reg=0x%04X wr=0x%02X rd=0x%02X\r\n", reg, data, rd);
    return 1;
}

/**
 * @brief       初始化 NT99141
 * @note        流程：配置 PWDN/RESET -> 输出 XCLK -> 上电复位 -> 扫描地址 ->
 *              读取芯片 ID -> 写入初始化寄存器表。
 * @param       无
 * @retval      0 表示成功，1 表示失败
 */
uint8_t nt99141_init(void)
{
    uint16_t i = 0;
    uint16_t reg;

    /* 使能 PWDN 和 RESET 所在 GPIO 时钟 */
    NT_PWDN_GPIO_CLK_ENABLE();
    NT_RESET_GPIO_CLK_ENABLE();

    /* 配置 PWDN 引脚：推挽输出，上拉 */
    sys_gpio_set(NT_PWDN_GPIO_PORT, NT_PWDN_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_MID, SYS_GPIO_PUPD_PU);

    /* 配置 RESET 引脚：推挽输出，上拉 */
    sys_gpio_set(NT_RESET_GPIO_PORT, NT_RESET_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_MID, SYS_GPIO_PUPD_PU);

    /* 配置PA8输出XCLK，作为NT99141的MCLK。
     * 数据手册要求MCLK范围6~27MHz，典型值24MHz；SCCB通信前必须先有MCLK。
     *
     * XCLK计算公式：
     *   XCLK = TIM1_CLK / ((PSC + 1) * (ARR + 1))
     *        = 240MHz / ((0 + 1) * (11 + 1))
     *        = 20MHz
     *
     * PWM高电平占空比：
     *   Duty = CCR1 / (ARR + 1) = 6 / 12 = 50%
     */
    RCC->AHB4ENR |= 1 << 0;     /* 使能 GPIOA 时钟 */
    RCC->APB2ENR |= 1 << 0;     /* 使能 TIM1 时钟 */

    sys_gpio_set(GPIOA, SYS_GPIO_PIN8,
                 SYS_GPIO_MODE_AF, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_HIGH, SYS_GPIO_PUPD_PU);
    sys_gpio_af_set(GPIOA, SYS_GPIO_PIN8, 1);  /* AF1 = TIM1_CH1 */

    TIM1->PSC = 0;              /* 不分频，计数频率 240MHz */
    TIM1->ARR = 11;             /* 周期12个计数，输出20MHz */
    TIM1->CCR1 = 6;             /* 6/12，50%占空比 */
    TIM1->CCMR1 &= ~(3 << 0);   /* CC1 配置为输出 */
    TIM1->CCMR1 |= 6 << 4;      /* PWM 模式 1 */
    TIM1->CCER |= 1 << 0;       /* 使能 CH1 输出 */
    TIM1->BDTR |= 1 << 15;      /* MOE=1，主输出使能 */
    TIM1->CR1 |= 1 << 0;        /* 启动 TIM1 */
    delay_ms(1);                /* 20MHz下已超过数据手册要求的300个时钟周期 */

    /* NT99141 上电时序：
     * 释放 RESET 前必须已经有 MCLK，且 T1 大于 300 个 MCLK 周期。
     * 1. RESET 拉低，PWDN 拉高，相机保持复位和掉电
     * 2. PWDN 拉低，相机上电
     * 3. 等待内部电源稳定
     * 4. RESET 拉高，退出复位
     * 5. 等待传感器启动和 SCCB 接口就绪
     */
    NT99141_RST(0);         /* 保持复位 */
    NT99141_PWDN(1);        /* 先进入掉电 */
    delay_ms(1);            /* GPIO电平稳定后即可退出掉电 */
    NT99141_PWDN(0);        /* 退出掉电，上电 */
    delay_ms(20);           /* 等待电源稳定 */
    NT99141_RST(1);         /* 释放复位 */
    delay_ms(50);           /* 等待传感器启动和 SCCB 就绪 */

    /* 初始化 SCCB/I2C */
    sccb_init();
    delay_ms(1);

    /* 自动扫描 SCCB/I2C 地址：
     * 依次尝试常见地址，先写 0x3008=0x01 唤醒寄存器接口，
     * 再读取 0x3000/0x3001 的芯片 ID。读到 0x1410 即认为找到 NT99141。
     */
    {
        const uint8_t addr_list[] = {
            0x54, 0xA8, 0x2A, 0x78, 0x60, 0x6C, 0xB4, 0x40,
            0x30, 0x20, 0x34, 0x38, 0x3C, 0x42, 0x5A, 0x6E,
            0x90, 0xBA, 0xC0, 0x36, 0x48, 0x4A, 0x4C, 0x50
        };
        uint8_t addr_found = 0;
        uint8_t detected_addr = 0;

        for (i = 0; i < sizeof(addr_list); i++)
        {
            uint8_t test_addr = addr_list[i];

            /* 写 0x3008=0x01，唤醒/切到可读 ID 的寄存器状态 */
            sccb_start();
            sccb_send_byte(test_addr);
            sccb_send_byte(0x30);
            sccb_send_byte(0x08);
            sccb_send_byte(0x01);
            sccb_stop();
            delay_ms(1);

            /* 读取芯片 ID 高字节 0x3000 */
            sccb_start();
            sccb_send_byte(test_addr);
            sccb_send_byte(0x30);
            sccb_send_byte(0x00);
            sccb_stop();
            sccb_start();
            sccb_send_byte(test_addr | 0x01);
            reg = sccb_read_byte();
            sccb_nack();
            sccb_stop();

            if (reg == 0xFF || reg == 0x00) continue; /* 无响应则跳过 */

            reg <<= 8;

            /* 读取芯片 ID 低字节 0x3001 */
            sccb_start();
            sccb_send_byte(test_addr);
            sccb_send_byte(0x30);
            sccb_send_byte(0x01);
            sccb_stop();
            sccb_start();
            sccb_send_byte(test_addr | 0x01);
            reg |= sccb_read_byte();
            sccb_nack();
            sccb_stop();

            printf("Scan addr 0x%02X: ID=0x%04X\r\n", test_addr, reg);

            if (reg == NT99141_ID)
            {
                detected_addr = test_addr;
                addr_found = 1;
                break;
            }
        }

        if (!addr_found)
        {
            printf("NT99141 not found! Tried %d addresses.\r\n", (int)sizeof(addr_list));
            return 1;
        }

        /* 找到传感器后保存地址，后续所有寄存器读写都使用该地址 */
        g_nt99141_addr = detected_addr;
        printf("NT99141 found at addr 0x%02X, ID=0x%04X\r\n", detected_addr, reg);
    }

    /* 写入初始化寄存器表：
     * 数据手册要求写 0x3021=0x00 进入 standby 后延时 100ms。
     * 配置表第一个元素就是 {0x3021, 0x00}，这里单独写入并延时，
     * 后面再从表的第二项开始写。
     */
    nt99141_write_reg(0x3021, 0x00);    /* 进入 standby */
    delay_ms(100);                      /* 数据手册要求 100ms */

    for (i = 1; i < sizeof(nt99141_init_reg_tbl) / 4; i++)  /* 跳过第一项 */
    {
        nt99141_write_reg(nt99141_init_reg_tbl[i][0], nt99141_init_reg_tbl[i][1]);
    }

    delay_ms(10);

    /* 回读关键寄存器，方便串口确认相机配置状态 */
    printf("NT99141 init done. Key registers:\r\n");
    printf("  0x3021:0x%02X 0x3022:0x%02X 0x3023:0x%02X 0x3024:0x%02X\r\n",
           nt99141_read_reg_stable(0x3021), nt99141_read_reg_stable(0x3022),
           nt99141_read_reg_stable(0x3023), nt99141_read_reg_stable(0x3024));
    printf("  0x32F0:0x%02X 0x3000:0x%02X 0x3001:0x%02X 0x3028:0x%02X\r\n",
           nt99141_read_reg_stable(0x32F0), nt99141_read_reg_stable(0x3000),
           nt99141_read_reg_stable(0x3001), nt99141_read_reg_stable(0x3028));
    printf("  0x32E0:0x%02X 0x32E1:0x%02X 0x32E2:0x%02X 0x32E3:0x%02X 0x3025:0x%02X\r\n",
           nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
           nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
           nt99141_read_reg_stable(0x3025));

    return 0;   /* 初始化成功 */
}

/**
 * @brief       按 2017 RGB565 参考表加载颜色和 ISP 参数
 * @note        nt99141_rgb565_reg_tbl 只包含颜色链路相关寄存器。
 *              XCLK、PLL、PCLK频率、传感器窗口、HTS/VTS 和缩放时序均保持不变。
 * @param       无
 * @retval      无
 */
void nt99141_rgb565_mode(void)
{
    uint16_t i;

    nt99141_write_reg(0x3024, 0x08);    /* 保持现有PCLK极性和DCMI采样边沿 */

    for (i = 0; i < (sizeof(nt99141_rgb565_reg_tbl) / 4U); i++)
    {
        nt99141_write_reg(nt99141_rgb565_reg_tbl[i][0],
                          nt99141_rgb565_reg_tbl[i][1]);
    }

    nt99141_write_reg(0x3060, 0x01);    /* 在下一帧边界加载颜色配置 */
}

/**
 * @brief       切换 NT99141 到 JPEG 输出模式
 * @note        当前工程已移除 JPEG 传图流程；保留该函数仅作为驱动兼容接口。
 * @param       无
 * @retval      无
 */
void nt99141_jpeg_mode(void)
{
    uint16_t i = 0;

    for (i = 0; i < (sizeof(nt99141_jpeg_reg_tbl) / 4); i++)
    {
        nt99141_write_reg(nt99141_jpeg_reg_tbl[i][0], nt99141_jpeg_reg_tbl[i][1]);
    }
}

/**
 * @brief       设置 NT99141 输出尺寸
 * @note        NT99141 不使用 OV5640 的 0x3808~0x3813 输出尺寸寄存器。
 *              当前主要通过 NT99141 SOC scaler 设置输出：
 *              0x32E0~0x32E3 设置输出宽高，
 *              0x32E4~0x32E7 设置水平/垂直缩放比例，
 *              最后写 0x3060=0x01 让配置生效。
 *
 * @param       offx, offy   : 保留参数，当前未使用
 * @param       width, height: 目标输出宽高
 * @retval      0 表示设置完成
 */
uint8_t nt99141_outsize_set(uint16_t offx, uint16_t offy, uint16_t width, uint16_t height)
{
    (void)offx;
    (void)offy;

    if (width == 480 && height == 360)
    {
        /* 480x360 配置：保留早期 RGB565 直出调试使用。
         * 当前主流程不走这个分支，因为 LCD 显示使用 360x240 YUV422 软件转换。
         */
        nt99141_write_reg_check(0x3108, 0x00);
        nt99141_write_reg_check(0x3028, 0x13);
        nt99141_write_reg_check(0x3029, 0x20);
        nt99141_write_reg_check(0x302A, 0x00);
        nt99141_write_reg_check(0x3022, 0x24);
        nt99141_write_reg_check(0x3023, 0x24);

        nt99141_write_reg_check(0x3002, 0x00);
        nt99141_write_reg_check(0x3003, 0x04);
        nt99141_write_reg_check(0x3004, 0x00);
        nt99141_write_reg_check(0x3005, 0x04);
        nt99141_write_reg_check(0x3006, 0x05);
        nt99141_write_reg_check(0x3007, 0x03);
        nt99141_write_reg_check(0x3008, 0x02);
        nt99141_write_reg_check(0x3009, 0xD3);
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x05);
        nt99141_write_reg_check(0x300F, 0x00);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        nt99141_write_reg_check(0x32E0, 0x01);
        nt99141_write_reg_check(0x32E1, 0xE0);
        nt99141_write_reg_check(0x32E2, 0x01);
        nt99141_write_reg_check(0x32E3, 0x68);
        nt99141_write_reg_check(0x32E4, 0x01);
        nt99141_write_reg_check(0x32E5, 0xAA);
        nt99141_write_reg_check(0x32E6, 0x01);
        nt99141_write_reg_check(0x32E7, 0x00);
        nt99141_write_reg_check(0x3200, 0x3E);
        nt99141_write_reg_check(0x3201, 0x7F);
        nt99141_write_reg_check(0x32F0, 0x11);
        nt99141_write_reg_check(0x3069, 0x05);
        nt99141_write_reg_check(0x306A, 0x05);
        nt99141_write_reg(0x3021, 0x06);
        nt99141_write_reg(0x3025, 0x00);
        nt99141_write_reg(0x3060, 0x01);
        delay_ms(20);

        printf("NT99141 RGB direct scaler: 480 x 360, full 720p readout, XCLK = 20MHz\r\n");
        printf("  scaler 32E0-32E7=%02X %02X %02X %02X %02X %02X %02X %02X, 3200=%02X 3201=%02X 32F0=%02X clk=%02X drive=%02X/%02X\r\n",
               nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
               nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
               nt99141_read_reg_stable(0x32E4), nt99141_read_reg_stable(0x32E5),
               nt99141_read_reg_stable(0x32E6), nt99141_read_reg_stable(0x32E7),
               nt99141_read_reg_stable(0x3200), nt99141_read_reg_stable(0x3201),
               nt99141_read_reg_stable(0x32F0),
               nt99141_read_reg_stable(0x3108),
               nt99141_read_reg_stable(0x3069), nt99141_read_reg_stable(0x306A));
        return 0;
    }

    if (width == 640 && height == 480)
    {
        /* 640x480 输入配置：
         * 从 720p 读出区域中居中裁剪 960x720，再缩放到 640x480。
         * LCD 端由软件从 640x480 中心裁出 320x240，避免 DCMI crop 的 YUV422 对齐风险。
         */
        nt99141_write_reg_check(0x3108, 0x00);
        nt99141_write_reg_check(0x3028, 0x13);
        nt99141_write_reg_check(0x3029, 0x20);
        nt99141_write_reg_check(0x302A, 0x00);
        nt99141_write_reg_check(0x3022, 0x24);
        nt99141_write_reg_check(0x3023, 0x24);

        nt99141_write_reg_check(0x3002, 0x00);
        nt99141_write_reg_check(0x3003, 0xA0);
        nt99141_write_reg_check(0x3004, 0x00);
        nt99141_write_reg_check(0x3005, 0x04);
        nt99141_write_reg_check(0x3006, 0x04);
        nt99141_write_reg_check(0x3007, 0x5F);
        nt99141_write_reg_check(0x3008, 0x02);
        nt99141_write_reg_check(0x3009, 0xD3);
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x03);
        nt99141_write_reg_check(0x300F, 0xC0);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        nt99141_write_reg_check(0x32E0, 0x02); /* scaler 输出宽度: 0x0280 = 640 */
        nt99141_write_reg_check(0x32E1, 0x80);
        nt99141_write_reg_check(0x32E2, 0x01); /* scaler 输出高度: 0x01E0 = 480 */
        nt99141_write_reg_check(0x32E3, 0xE0);
        nt99141_write_reg_check(0x32E4, 0x00); /* 960 -> 640，缩放比例 1.5x */
        nt99141_write_reg_check(0x32E5, 0x80);
        nt99141_write_reg_check(0x32E6, 0x00); /* 720 -> 480，缩放比例 1.5x */
        nt99141_write_reg_check(0x32E7, 0x80);
        nt99141_write_reg_check(0x3200, 0x3E);
        nt99141_write_reg_check(0x3201, 0x7F);
        nt99141_write_reg_check(0x3069, 0x05);
        nt99141_write_reg_check(0x306A, 0x05);
        nt99141_write_reg(0x3021, 0x06);
        nt99141_write_reg(0x3025, 0x00);
        nt99141_write_reg(0x3060, 0x01);
        delay_ms(20);

        printf("NT99141 YUV scaler: 640 x 480, center 960x720 crop, XCLK = 20MHz\r\n");
        printf("  scaler 32E0-32E7=%02X %02X %02X %02X %02X %02X %02X %02X, 3200=%02X 3201=%02X 32F0=%02X clk=%02X drive=%02X/%02X\r\n",
               nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
               nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
               nt99141_read_reg_stable(0x32E4), nt99141_read_reg_stable(0x32E5),
               nt99141_read_reg_stable(0x32E6), nt99141_read_reg_stable(0x32E7),
               nt99141_read_reg_stable(0x3200), nt99141_read_reg_stable(0x3201),
               nt99141_read_reg_stable(0x32F0),
               nt99141_read_reg_stable(0x3108),
               nt99141_read_reg_stable(0x3069), nt99141_read_reg_stable(0x306A));
        return 0;
    }

    if (width == 800 && height == 600)
    {
        /* 800x600 输入配置：
         * 从 720p 读出区域中居中裁剪 960x720，再缩放到 800x600。
         * LCD 端由软件从 800x600 中心裁出 320x240，提高裁剪显示的有效细节。
         */
        nt99141_write_reg_check(0x3108, 0x00);
        nt99141_write_reg_check(0x3028, 0x13);
        nt99141_write_reg_check(0x3029, 0x20);
        nt99141_write_reg_check(0x302A, 0x00);
        nt99141_write_reg_check(0x3022, 0x24);
        nt99141_write_reg_check(0x3023, 0x24);

        nt99141_write_reg_check(0x3002, 0x00);
        nt99141_write_reg_check(0x3003, 0xA0);
        nt99141_write_reg_check(0x3004, 0x00);
        nt99141_write_reg_check(0x3005, 0x04);
        nt99141_write_reg_check(0x3006, 0x04);
        nt99141_write_reg_check(0x3007, 0x5F);
        nt99141_write_reg_check(0x3008, 0x02);
        nt99141_write_reg_check(0x3009, 0xD3);
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x03);
        nt99141_write_reg_check(0x300F, 0xC0);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        nt99141_write_reg_check(0x32E0, 0x03); /* scaler 输出宽度: 0x0320 = 800 */
        nt99141_write_reg_check(0x32E1, 0x20);
        nt99141_write_reg_check(0x32E2, 0x02); /* scaler 输出高度: 0x0258 = 600 */
        nt99141_write_reg_check(0x32E3, 0x58);
        nt99141_write_reg_check(0x32E4, 0x00); /* 960 -> 800，缩放比例约 1.2x */
        nt99141_write_reg_check(0x32E5, 0x33);
        nt99141_write_reg_check(0x32E6, 0x00); /* 720 -> 600，缩放比例约 1.2x */
        nt99141_write_reg_check(0x32E7, 0x33);
        nt99141_write_reg_check(0x3200, 0x3E);
        nt99141_write_reg_check(0x3201, 0x7F);
        nt99141_write_reg_check(0x3069, 0x05);
        nt99141_write_reg_check(0x306A, 0x05);
        nt99141_write_reg(0x3021, 0x06);
        nt99141_write_reg(0x3025, 0x00);
        nt99141_write_reg(0x3060, 0x01);
        delay_ms(20);

        printf("NT99141 YUV scaler: 800 x 600, center 960x720 crop, XCLK = 20MHz\r\n");
        printf("  scaler 32E0-32E7=%02X %02X %02X %02X %02X %02X %02X %02X, 3200=%02X 3201=%02X 32F0=%02X clk=%02X drive=%02X/%02X\r\n",
               nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
               nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
               nt99141_read_reg_stable(0x32E4), nt99141_read_reg_stable(0x32E5),
               nt99141_read_reg_stable(0x32E6), nt99141_read_reg_stable(0x32E7),
               nt99141_read_reg_stable(0x3200), nt99141_read_reg_stable(0x3201),
               nt99141_read_reg_stable(0x32F0),
               nt99141_read_reg_stable(0x3108),
               nt99141_read_reg_stable(0x3069), nt99141_read_reg_stable(0x306A));
        return 0;
    }

    if (width == 360 && height == 240)
    {
        /* 当前主流程使用的输出尺寸：
         * 先从 720p 读出区域中裁剪 1080x720，再通过 SOC scaler 缩放到 360x240。
         * 这样 DCMI 接收数据量较低，CPU 软件 YUV->RGB565 转换压力也较小。
         */
        nt99141_write_reg_check(0x3108, 0x00);
        nt99141_write_reg_check(0x3028, 0x13);
        nt99141_write_reg_check(0x3029, 0x20);
        nt99141_write_reg_check(0x302A, 0x00);
        nt99141_write_reg_check(0x3022, 0x24);
        nt99141_write_reg_check(0x3023, 0x24);

        /* 从 720p 读出区域中居中裁剪 1080x720。 */
        nt99141_write_reg_check(0x3002, 0x00);
        nt99141_write_reg_check(0x3003, 0x68);
        nt99141_write_reg_check(0x3004, 0x00);
        nt99141_write_reg_check(0x3005, 0x04);
        nt99141_write_reg_check(0x3006, 0x04);
        nt99141_write_reg_check(0x3007, 0x9F);
        nt99141_write_reg_check(0x3008, 0x02);
        nt99141_write_reg_check(0x3009, 0xD3);
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x04);
        nt99141_write_reg_check(0x300F, 0x38);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        nt99141_write_reg_check(0x32E0, 0x01); /* scaler 输出宽度高字节: 0x0168 = 360 */
        nt99141_write_reg_check(0x32E1, 0x68); /* scaler 输出宽度低字节 */
        nt99141_write_reg_check(0x32E2, 0x00); /* scaler 输出高度高字节: 0x00F0 = 240 */
        nt99141_write_reg_check(0x32E3, 0xF0); /* scaler 输出高度低字节 */
        nt99141_write_reg_check(0x32E4, 0x02); /* 水平缩放整数部分 */
        nt99141_write_reg_check(0x32E5, 0x00); /* 水平缩放小数部分 */
        nt99141_write_reg_check(0x32E6, 0x02); /* 垂直缩放整数部分 */
        nt99141_write_reg_check(0x32E7, 0x00); /* 垂直缩放小数部分 */
        nt99141_write_reg_check(0x3200, 0x3E); /* ISP 功能控制，保留当前稳定配置 */
        nt99141_write_reg_check(0x3201, 0x7F); /* AWB/颜色处理控制，保留初始化配置 */
        nt99141_write_reg_check(0x3069, 0x05); /* DVP 输出驱动能力 */
        nt99141_write_reg_check(0x306A, 0x05); /* DVP 输出驱动能力 */
        nt99141_write_reg(0x3021, 0x06);       /* 退出 standby，启动输出 */
        nt99141_write_reg(0x3025, 0x00);       /* 关闭内部测试图 */
        nt99141_write_reg(0x3060, 0x01);       /* 加载 scaler/ISP 配置 */
        delay_ms(20);

        printf("NT99141 YUV scaler: 360 x 240, center 1080x720 crop, XCLK = 20MHz\r\n");
        printf("  scaler 32E0-32E7=%02X %02X %02X %02X %02X %02X %02X %02X, 3200=%02X 3201=%02X 32F0=%02X clk=%02X drive=%02X/%02X\r\n",
               nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
               nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
               nt99141_read_reg_stable(0x32E4), nt99141_read_reg_stable(0x32E5),
               nt99141_read_reg_stable(0x32E6), nt99141_read_reg_stable(0x32E7),
               nt99141_read_reg_stable(0x3200), nt99141_read_reg_stable(0x3201),
               nt99141_read_reg_stable(0x32F0),
               nt99141_read_reg_stable(0x3108),
               nt99141_read_reg_stable(0x3069), nt99141_read_reg_stable(0x306A));
        return 0;
    }

    if (width == 320 && height == 240)
    {
        /* 320x240 RGB565 配置：
         * 保留2017年参考表的颜色参数，恢复此前稳定的960x720中心读出时序，
         * 再由SOC scaler缩放到320x240。
         *
         * 当前PLL与PCLK计算公式：
         *   PLL_M = 0x3028 = 0x13 = 19
         *   PLL_N = 0x3029 = 0x20 = 32
         *   0x302A=0x00、0x3108=0x00，不做额外PCLK分频
         *   PCLK = XCLK * PLL_N / PLL_M
         *        = 20MHz * 32 / 19
         *        ≈ 33.68MHz
         *
         * 当前理论帧率：
         *   HTS = 0x300A/0x300B = 0x067C = 1660
         *   VTS = 0x300C/0x300D = 0x0323 = 803
         *   FPS = PCLK / (HTS * VTS)
         *       = 33.68MHz / (1660 * 803)
         *       ≈ 25.27fps
        */
        nt99141_write_reg_check(0x3108, 0x00);
        /*
         * 保留RGB565参考表的0x3024=0x08。
         * 当前DCMI使用PCLK上升沿采样，改成0x00会移动相机数据更新边沿，
         * 在20MHz XCLK下容易造成整帧字节采样不稳定。
         */
        nt99141_write_reg_check(0x3024, 0x08);
        nt99141_write_reg_check(0x3028, 0x13);
        nt99141_write_reg_check(0x3029, 0x20);
        nt99141_write_reg_check(0x302A, 0x00);
        nt99141_write_reg_check(0x3022, 0x24);
        nt99141_write_reg_check(0x3023, 0x24);

        nt99141_write_reg_check(0x3002, 0x00);
        nt99141_write_reg_check(0x3003, 0xA0);
        nt99141_write_reg_check(0x3004, 0x00);
        nt99141_write_reg_check(0x3005, 0x04);
        nt99141_write_reg_check(0x3006, 0x04);
        nt99141_write_reg_check(0x3007, 0x5F);
        nt99141_write_reg_check(0x3008, 0x02);
        nt99141_write_reg_check(0x3009, 0xD3);
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x03);
        nt99141_write_reg_check(0x300F, 0xC0);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        /* 恢复与此前960x720时序匹配的AE/抗频闪参数。 */
        nt99141_write_reg_check(0x32BF, 0x60);
        nt99141_write_reg_check(0x32C0, 0x5A);
        nt99141_write_reg_check(0x32C1, 0x5A);
        nt99141_write_reg_check(0x32C2, 0x5A);
        nt99141_write_reg_check(0x32C3, 0x00);
        nt99141_write_reg_check(0x32C4, 0x20);
        nt99141_write_reg_check(0x32C5, 0x20);
        nt99141_write_reg_check(0x32C6, 0x20);
        nt99141_write_reg_check(0x32C7, 0x00);
        nt99141_write_reg_check(0x32C8, 0xF1);
        nt99141_write_reg_check(0x32C9, 0x5A);
        nt99141_write_reg_check(0x32CA, 0x7A);
        nt99141_write_reg_check(0x32CB, 0x7A);
        nt99141_write_reg_check(0x32CC, 0x7A);
        nt99141_write_reg_check(0x32CD, 0x7A);
        nt99141_write_reg_check(0x32DB, 0x7E);

        nt99141_write_reg_check(0x32E0, 0x01);
        nt99141_write_reg_check(0x32E1, 0x40);
        nt99141_write_reg_check(0x32E2, 0x00);
        nt99141_write_reg_check(0x32E3, 0xF0);
        nt99141_write_reg_check(0x32E4, 0x02);
        nt99141_write_reg_check(0x32E5, 0x00);
        nt99141_write_reg_check(0x32E6, 0x02);
        nt99141_write_reg_check(0x32E7, 0x00);
        nt99141_write_reg_check(0x3200, 0x3E);
        nt99141_write_reg_check(0x3201, 0x7F); /* YUV版本默认状态：启用AE、AWB和颜色处理 */
        nt99141_write_reg_check(0x3069, 0x05);
        nt99141_write_reg_check(0x306A, 0x05);
        nt99141_write_reg(0x3021, 0x06);
        nt99141_write_reg(0x3025, 0x00);
        nt99141_write_reg(0x3060, 0x01);
        /* 不等待AE/AWB收敛，立即启动采集；开机前几帧允许暂时偏色。 */

        printf("NT99141 RGB565 scaler: center 960x720 -> 320x240, XCLK = 20MHz, PCLK ~= 33.68MHz, target ~= 25.27fps\r\n");
        printf("  scaler 32E0-32E7=%02X %02X %02X %02X %02X %02X %02X %02X, 3200=%02X 3201=%02X 32F0=%02X clk=%02X drive=%02X/%02X\r\n",
               nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
               nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3),
               nt99141_read_reg_stable(0x32E4), nt99141_read_reg_stable(0x32E5),
               nt99141_read_reg_stable(0x32E6), nt99141_read_reg_stable(0x32E7),
               nt99141_read_reg_stable(0x3200), nt99141_read_reg_stable(0x3201),
               nt99141_read_reg_stable(0x32F0),
               nt99141_read_reg_stable(0x3108),
               nt99141_read_reg_stable(0x3069), nt99141_read_reg_stable(0x306A));

        return 0;
    }

    if (width < 56) width = 56;
    if (height < 42) height = 42;
    if (width > 1280) width = 1280;
    if (height > 720) height = 720;

    width &= 0xFFFE;
    height &= 0xFFFE;

    /* 通用尺寸分支：只写 scaler 输出宽高。 */
    nt99141_write_reg(0x32E0, width >> 8);
    nt99141_write_reg(0x32E1, width & 0xFF);
    nt99141_write_reg(0x32E2, height >> 8);
    nt99141_write_reg(0x32E3, height & 0xFF);

    /* 加载配置 */
    nt99141_write_reg(0x3060, 0x01);

    printf("NT99141 scaler out: %u x %u (32E0-32E3=%02X %02X %02X %02X)\r\n",
           width, height,
           nt99141_read_reg_stable(0x32E0), nt99141_read_reg_stable(0x32E1),
           nt99141_read_reg_stable(0x32E2), nt99141_read_reg_stable(0x32E3));

    return 0;
}

/* ======================================================================================== */
/* 图像参数控制函数                                                                           */
/* NT99141 的亮度、对比度、饱和度等寄存器与 OV5640 不同。                                     */
/* 这些映射主要参考 ESP32-Camera 的 NT99141 驱动，当前主显示路径主要使用软件饱和度调节。       */
/* ======================================================================================== */

/**
 * @brief       设置 NT99141 亮度
 * @param       bright : 0~8，对应 -4 ~ +4，4 为默认值
 * @retval      无
 */
void nt99141_brightness(uint8_t bright)
{
    static const uint8_t bright_tbl[9] = {0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98, 0xA0};
    uint8_t value;

    if (bright > 8) bright = 4;     /* 非法参数回到默认亮度 */
    value = bright_tbl[bright];

    nt99141_write_reg(0x32F2, value);
    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/**
 * @brief       设置 NT99141 对比度
 * @param       contrast : 0~6，对应 -3 ~ +3，3 为默认值
 * @retval      无
 */
void nt99141_contrast(uint8_t contrast)
{
    uint8_t val1 = 0x00, val2 = 0x80;   /* 默认对比度 */

    if (contrast > 6) contrast = 3;     /* 非法参数回到默认对比度 */

    switch (contrast)
    {
        case 0: val1 = 0x30; val2 = 0x50; break;  /* -3 */
        case 1: val1 = 0x20; val2 = 0x60; break;  /* -2 */
        case 2: val1 = 0x10; val2 = 0x70; break;  /* -1 */
        case 3: val1 = 0x00; val2 = 0x80; break;  /*  0 */
        case 4: val1 = 0xF0; val2 = 0x90; break;  /* +1 */
        case 5: val1 = 0xE0; val2 = 0xA0; break;  /* +2 */
        case 6: val1 = 0xD0; val2 = 0xB0; break;  /* +3 */
    }

    nt99141_write_reg(0x32FC, val1);
    nt99141_write_reg(0x32F2, val2);
    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/**
 * @brief       设置 NT99141 硬件饱和度
 * @note        当前显示路径优先使用 camera_yuv.c 中的软件饱和度调节。
 * @param       sat : 0~6，对应 -3 ~ +3，3 为默认值
 * @retval      无
 */
void nt99141_color_saturation(uint8_t sat)
{
    /* 0~6 映射到寄存器偏移值，3 表示 0 偏移。 */
    uint8_t level = sat;
    uint8_t value;

    if (level > 6) level = 3;           /* 非法参数回到默认饱和度 */

    if (level <= 3)
        value = 0x80 - (3 - level) * 8;  /* 降低饱和度 */
    else
        value = 0x80 + (level - 3) * 8;  /* 提高饱和度 */

    nt99141_write_reg(0x32F3, value);
    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/**
 * @brief       设置 NT99141 边缘增强锐度
 * @note        0x3201 bit2 为 Edge enhancement 使能；
 *              0x3300[7:6] + 0x3301 为 10 位 Edge_Enhancement 强度。
 *              这里只做轻量锐化，避免把噪声和 DVP 偶发干扰一起放大。
 * @param       sharp : 0~6，0 关闭，3 接近默认，4 为轻微增强
 * @retval      无
 */
void nt99141_sharpness(uint8_t sharp)
{
    uint16_t edge_tbl[7] = {0x000, 0x050, 0x070, 0x080, 0x0A0, 0x0C0, 0x100};
    uint16_t edge;
    uint8_t ctrl;
    uint8_t noise_bits;

    if (sharp > 6) sharp = 3;

    ctrl = nt99141_read_reg(0x3201);

    if (sharp == 0)
    {
        nt99141_write_reg(0x3201, ctrl & (uint8_t)~0x04U);
    }
    else
    {
        edge = edge_tbl[sharp];
        noise_bits = nt99141_read_reg(0x3300) & 0x3FU;

        nt99141_write_reg(0x3201, ctrl | 0x04U);
        nt99141_write_reg(0x3300, noise_bits | (uint8_t)(((edge >> 8) & 0x03U) << 6));
        nt99141_write_reg(0x3301, (uint8_t)(edge & 0xFFU));
    }

    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/* ======================================================================================== */
/* 测试图和特殊效果                                                                          */
/* 特效寄存器映射：                                                                          */
/*   0x32F1: 特效类型                                                                        */
/*   0x32F4: U/Cb 分量偏置或饱和度                                                           */
/*   0x32F5: V/Cr 分量偏置或饱和度                                                           */
/* ======================================================================================== */

/* 特效表：{特效类型, U/Cb 参数, V/Cr 参数} */
const static uint8_t NT99141_EFFECTS_TBL[7][3] =
{
    {0x00, 0x80, 0x80},     /* 正常 */
    {0x03, 0x80, 0x80},     /* 冷色/负片类效果 */
    {0x02, 0x80, 0x80},     /* 暖色/棕褐类效果 */
    {0x01, 0x80, 0x80},     /* 黑白/灰度 */
    {0x05, 0x2A, 0xF0},     /* 偏黄/偏红 */
    {0x05, 0xF0, 0x80},     /* 偏蓝 */
    {0x05, 0x60, 0x20},     /* 偏绿 */
};

/**
 * @brief       设置 NT99141 特殊效果
 * @param       eft : 0~6
 *   @arg       0: 正常
 *   @arg       1: 冷色
 *   @arg       2: 暖色
 *   @arg       3: 黑白
 *   @arg       4: 偏黄/偏红
 *   @arg       5: 偏蓝
 *   @arg       6: 偏绿
 * @retval      无
 */
void nt99141_special_effects(uint8_t eft)
{
    if (eft > 6) eft = 0;               /* 非法参数回到正常效果 */

    nt99141_write_reg(0x32F1, NT99141_EFFECTS_TBL[eft][0]);
    nt99141_write_reg(0x32F4, NT99141_EFFECTS_TBL[eft][1]);
    nt99141_write_reg(0x32F5, NT99141_EFFECTS_TBL[eft][2]);
    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/**
 * @brief       设置 NT99141 内部测试图
 * @param       mode : 0~2
 *   @arg       0: 关闭测试图，输出真实图像
 *   @arg       1: 输出内部彩条
 *   @arg       2: 保留
 * @retval      无
 */
void nt99141_test_pattern(uint8_t mode)
{
    if (mode > 1) mode = 0;             /* 只保留真实图像和内部彩条两个模式 */

    if (mode == 0)
    {
        nt99141_write_reg(0x3025, 0x00);    /* 关闭测试图 */
    }
    else if (mode == 1)
    {
        nt99141_write_reg(0x3025, 0x02);    /* 打开内部彩条 */
    }
}

/**
 * @brief       设置 NT99141 曝光目标，数值越低越偏短曝光
 * @param       exposure : 0~6，0 最暗/短曝光，6 最亮/长曝光
 * @retval      无
 */
void nt99141_exposure(uint8_t exposure)
{
    /* 通过 AE target 寄存器压低目标亮度，优先减少快速移动时的拖影。 */
    uint8_t ae_targets[7] = {0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38};

    if (exposure > 6) exposure = 0;     /* 非法参数回到短曝光 */

    nt99141_write_reg(0x32BC, ae_targets[exposure]);
    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

/**
 * @brief       设置 NT99141 白平衡模式
 * @param       mode : 0~4
 *   @arg       0: 自动白平衡
 *   @arg       1: 晴天
 *   @arg       2: 办公室/荧光灯
 *   @arg       3: 阴天
 *   @arg       4: 家庭/白炽灯
 * @retval      无
 */
void nt99141_light_mode(uint8_t mode)
{
    uint8_t ctrl;

    if (mode > 4) mode = 0;             /* 非法参数回到自动白平衡 */

    ctrl = nt99141_read_reg(0x3201);

    if (mode == 0)
    {
        /* 自动白平衡 */
        nt99141_write_reg(0x3201, ctrl | 0x10U); /* 只置位AWB，保留缩放和颜色链路状态 */
    }
    else
    {
        /* 手动白平衡预设 */
        nt99141_write_reg(0x3201, ctrl & (uint8_t)~0x10U); /* 只关闭AWB */

        /* 根据模式设置白平衡增益。 */
        switch (mode)
        {
            case 1: /* 晴天 */
                nt99141_write_reg(0x3290, 0x01);
                nt99141_write_reg(0x3291, 0x38);
                nt99141_write_reg(0x3296, 0x01);
                nt99141_write_reg(0x3297, 0x68);
                break;

            case 2: /* 办公室/荧光灯 */
                nt99141_write_reg(0x3290, 0x01);
                nt99141_write_reg(0x3291, 0x51);
                nt99141_write_reg(0x3296, 0x01);
                nt99141_write_reg(0x3297, 0x00);
                break;

            case 3: /* 阴天 */
                nt99141_write_reg(0x3290, 0x01);
                nt99141_write_reg(0x3291, 0x51);
                nt99141_write_reg(0x3296, 0x01);
                nt99141_write_reg(0x3297, 0x00);
                break;

            case 4: /* 家庭/白炽灯 */
                nt99141_write_reg(0x3290, 0x01);
                nt99141_write_reg(0x3291, 0x30);
                nt99141_write_reg(0x3296, 0x01);
                nt99141_write_reg(0x3297, 0xCB);
                break;
        }
    }

    nt99141_write_reg(0x3060, 0x01);    /* 加载配置 */
}

