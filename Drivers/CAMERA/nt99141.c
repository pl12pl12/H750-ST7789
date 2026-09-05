/**
 ****************************************************************************************************
 * @file        nt99141.c
 * @brief       STM32H750 平台 NT99141 摄像头驱动（HAL 移植版）
 * @note        相比正点原子示例做的改动：
 *              1. 去除 SYS / delay / usart / 软件 SCCB 依赖，改用 CubeMX HAL + 本项目 sccb_hal。
 *              2. PWDN(PC4)/RESET(PA7) 直接用 CubeMX 生成的 GPIO 宏控制。
 *              3. XCLK 不再由 TIM1 产生，改用 MCU MCO1（PA8 = HSI48/2 = 24MHz），
 *                 时钟已在 SystemClock_Config() 中通过 HAL_RCC_MCOConfig 配置好。
 *              4. SCCB 走硬件 I2C2（hi2c2）。
 *              5. 调试串口打印默认关闭（避免无 retarget 时链接报错），
 *                 需要时用 -D NT99141_DEBUG 打开。
 ****************************************************************************************************
 */

#include "nt99141.h"
#include "nt99141cfg.h"
#include "sccb_hal.h"

/* 调试打印开关：定义 NT99141_DEBUG 才会输出，避免无 printf retarget 时链接失败 */
#ifdef NT99141_DEBUG
#include <stdio.h>
#define NT99141_LOG(...)   printf(__VA_ARGS__)
#else
#define NT99141_LOG(...)   ((void)0)
#endif

/* XCLK 频率(MHz)：当前由 MCO1 = HSI48/2 提供 = 24MHz。
 * 若抓取始终不稳/无帧，怀疑 PCLK 偏高时，把它改成 20 即可一键切回例程的 20MHz 验证
 * （前提是 CubeMX 里 PA8 的 MCO 分频也相应改回 1 分频）。寄存器表里 PLL(0x3028/29/2A)
 * 给出的 PCLK = XCLK * 32 / 19，故 24MHz->~40.4MHz，20MHz->~33.7MHz。 */
#ifndef NT99141_XCLK_MHZ
#define NT99141_XCLK_MHZ   24U
#endif

/* 实际使用的 7 位 SCCB/I2C 地址，初始化自动扫描后更新 */
uint8_t g_nt99141_addr = NT99141_ADDR_7BIT;

/**
 * @brief  读取 NT99141 寄存器（16 位地址，8 位数据）
 */
uint8_t nt99141_read_reg(uint16_t reg)
{
    uint8_t data = 0;
    sccb_hal_read_reg(g_nt99141_addr, reg, &data);
    return data;
}

/**
 * @brief  多次读同一寄存器取稳定值（过滤偶发错误）
 */
static uint8_t nt99141_read_reg_stable(uint16_t reg)
{
    uint8_t a = nt99141_read_reg(reg);
    uint8_t b = nt99141_read_reg(reg);

    if (a == b) return a;

    uint8_t c = nt99141_read_reg(reg);
    if (a == c) return a;
    if (b == c) return b;
    if (a != 0xFF) return a;
    if (b != 0xFF) return b;
    return c;
}

/**
 * @brief  写入 NT99141 寄存器（带重试）
 * @retval 0 成功，1 失败
 */
uint8_t nt99141_write_reg(uint16_t reg, uint8_t data)
{
    return (sccb_hal_write_reg(g_nt99141_addr, reg, data) == 0) ? 0U : 1U;
}

/**
 * @brief  写寄存器并回读校验（关键尺寸/时钟寄存器用，最多重试 5 次）
 * @retval 0 成功，1 失败
 */
static uint8_t nt99141_write_reg_check(uint16_t reg, uint8_t data)
{
    uint8_t i;
    uint8_t rd;

    for (i = 0U; i < 5U; i++)
    {
        if (nt99141_write_reg(reg, data) == 0U)
        {
            HAL_Delay(1);
            rd = nt99141_read_reg_stable(reg);
            if (rd == data)
            {
                return 0U;
            }
        }
        HAL_Delay(5);
    }

    HAL_Delay(5);
    rd = nt99141_read_reg_stable(reg);
    if (rd == data)
    {
        return 0U;
    }

    NT99141_LOG("NT99141 write verify fail: reg=0x%04X wr=0x%02X rd=0x%02X\r\n", reg, data, rd);
    return 1U;
}

/**
 * @brief  初始化 NT99141
 * @note   流程：PWDN/RESET 时序 -> 扫描 SCCB 地址 -> 读芯片 ID -> 写初始化表。
 *          XCLK 由 MCU MCO1 提供，此处不再配置。
 * @retval 0 成功，1 失败
 */
uint8_t nt99141_init(void)
{
    uint16_t i = 0;
    uint16_t reg;

    /* NT99141 上电时序：
     * 释放 RESET 前必须已经有 MCLK(MCO1 24MHz)，且 T1 > 300 个 MCLK 周期。
     * 1. RESET 拉低、PWDN 拉高：保持复位与掉电
     * 2. PWDN 拉低：上电
     * 3. 等待内部电源稳定
     * 4. RESET 拉高：退出复位
     * 5. 等待传感器启动与 SCCB 接口就绪
     */
    NT99141_RST(0);         /* 保持复位 */
    NT99141_PWDN(1);        /* 先进入掉电 */
    HAL_Delay(1);
    NT99141_PWDN(0);        /* 退出掉电，上电 */
    HAL_Delay(20);          /* 等待电源稳定 */
    NT99141_RST(1);         /* 释放复位 */
    HAL_Delay(50);          /* 等待传感器启动与 SCCB 就绪 */

    /* 初始化 SCCB/I2C（硬件 I2C2 已由 CubeMX 初始化） */
    sccb_hal_init();
    HAL_Delay(1);

    /* 自动扫描 7 位 SCCB/I2C 地址：先写 0x3008=0x01 唤醒寄存器接口，
     * 再读 0x3000/0x3001 的芯片 ID，读到 0x1410 即认为找到 NT99141。 */
    {
        /* 由示例 8 位地址表右移 1 位得到的 7 位地址候选 */
        static const uint8_t addr_list[] =
        {
            0x2A, 0x54, 0x15, 0x3C, 0x30, 0x36, 0x5A, 0x20,
            0x18, 0x10, 0x1A, 0x1C, 0x1E, 0x21, 0x2D, 0x37,
            0x48, 0x5D, 0x60, 0x1B, 0x24, 0x25, 0x26, 0x28
        };
        uint8_t addr_found = 0;
        uint8_t detected_addr = 0;
        uint8_t k;

        for (k = 0U; k < (uint8_t)(sizeof(addr_list) / sizeof(addr_list[0])); k++)
        {
            uint8_t test_addr = addr_list[k];

            /* 写 0x3008=0x01，唤醒/切到可读 ID 的寄存器状态 */
            if (sccb_hal_write_reg(test_addr, 0x3008, 0x01) != 0)
            {
                continue;   /* 无响应则跳过 */
            }
            HAL_Delay(1);

            /* 读取芯片 ID 高字节 0x3000 和低字节 0x3001 */
            {
                uint8_t hi = 0, lo = 0;
                if (sccb_hal_read_reg(test_addr, 0x3000, &hi) != 0) continue;
                if (sccb_hal_read_reg(test_addr, 0x3001, &lo) != 0) continue;
                reg = ((uint16_t)hi << 8) | lo;
            }

            NT99141_LOG("Scan addr 0x%02X: ID=0x%04X\r\n", test_addr, reg);

            if (reg == NT99141_ID)
            {
                detected_addr = test_addr;
                addr_found = 1;
                break;
            }
        }

        if (!addr_found)
        {
            NT99141_LOG("NT99141 not found! Tried %d addresses.\r\n",
                        (int)(sizeof(addr_list) / sizeof(addr_list[0])));
            return 1U;
        }

        g_nt99141_addr = detected_addr;
        NT99141_LOG("NT99141 found at addr 0x%02X, ID=0x%04X\r\n", detected_addr, reg);
    }

    /* 写入初始化寄存器表：
     * 数据手册要求写 0x3021=0x00 进入 standby 后延时 100ms。
     * 配置表第一个元素就是 {0x3021, 0x00}，这里单独写并延时，后面再从第二项开始写。 */
    nt99141_write_reg(0x3021, 0x00);    /* 进入 standby */
    HAL_Delay(100);                     /* 数据手册要求 100ms */

    for (i = 1U; i < (uint16_t)(sizeof(nt99141_init_reg_tbl) / sizeof(nt99141_init_reg_tbl[0])); i++)
    {
        nt99141_write_reg(nt99141_init_reg_tbl[i][0], (uint8_t)nt99141_init_reg_tbl[i][1]);
    }

    HAL_Delay(10);

    NT99141_LOG("NT99141 init done. Key registers:\r\n");
    NT99141_LOG("  0x3021:0x%02X 0x3024:0x%02X 0x32F0:0x%02X 0x3000:0x%02X 0x3001:0x%02X\r\n",
                nt99141_read_reg_stable(0x3021), nt99141_read_reg_stable(0x3024),
                nt99141_read_reg_stable(0x32F0), nt99141_read_reg_stable(0x3000),
                nt99141_read_reg_stable(0x3001));

    return 0U;   /* 初始化成功 */
}

/**
 * @brief  按 2017 RGB565 参考表加载颜色和 ISP 参数
 */
void nt99141_rgb565_mode(void)
{
    uint16_t i;

    nt99141_write_reg(0x3024, 0x08);    /* 保持现有 PCLK 极性和 DCMI 采样边沿 */

    for (i = 0U; i < (uint16_t)(sizeof(nt99141_rgb565_reg_tbl) / sizeof(nt99141_rgb565_reg_tbl[0])); i++)
    {
        nt99141_write_reg(nt99141_rgb565_reg_tbl[i][0], (uint8_t)nt99141_rgb565_reg_tbl[i][1]);
    }

    nt99141_write_reg(0x3060, 0x01);    /* 在下一帧边界加载颜色配置 */
}

/**
 * @brief  切换 NT99141 到 JPEG 输出模式（仅保留作驱动兼容接口）
 */
void nt99141_jpeg_mode(void)
{
    uint16_t i = 0;

    for (i = 0U; i < (uint16_t)(sizeof(nt99141_jpeg_reg_tbl) / sizeof(nt99141_jpeg_reg_tbl[0])); i++)
    {
        nt99141_write_reg(nt99141_jpeg_reg_tbl[i][0], (uint8_t)nt99141_jpeg_reg_tbl[i][1]);
    }
}

/**
 * @brief  设置 NT99141 输出尺寸
 * @note   通过 SOC scaler 设置输出：0x32E0~0x32E3 输出宽高，0x32E4~0x32E7 缩放比例，
 *         最后写 0x3060=0x01 让配置生效。
 * @param  offx, offy : 保留参数，当前未使用
 * @param  width,height: 目标输出宽高
 * @retval 0 设置完成
 */
uint8_t nt99141_outsize_set(uint16_t offx, uint16_t offy, uint16_t width, uint16_t height)
{
    (void)offx;
    (void)offy;

    if (width == 320U && height == 240U)
    {
        /* 320x240 RGB565 配置：
         * 保留 2017 参考表的颜色参数，恢复 960x720 中心读出时序，再经 scaler 缩放到 320x240。
         * PCLK = XCLK(默认 24MHz) * PLL_N(32) / PLL_M(19) ≈ 40.4MHz（20MHz XCLK 时 ≈33.7MHz）。
         */
        nt99141_write_reg_check(0x3108, 0x00);
        nt99141_write_reg_check(0x3024, 0x08);    /* 上升沿，与 DCMI 采样边沿一致 */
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
        nt99141_write_reg_check(0x3008, 0x02);    /* 传感器 Y 终点高字节 */
        nt99141_write_reg_check(0x3009, 0xD3);    /* 传感器 Y 终点低字节，0x02D3 = 723 */
        nt99141_write_reg_check(0x300A, 0x06);
        nt99141_write_reg_check(0x300B, 0x7C);
        nt99141_write_reg_check(0x300C, 0x03);
        nt99141_write_reg_check(0x300D, 0x23);
        nt99141_write_reg_check(0x300E, 0x03);
        nt99141_write_reg_check(0x300F, 0xC0);
        nt99141_write_reg_check(0x3010, 0x02);
        nt99141_write_reg_check(0x3011, 0xD0);

        /* AE/抗频闪参数（保持与此前 960x720 时序匹配的通用值）。
         * 注：曾尝试把 0x32C0~0x32CD 改成原厂 RGB565 直出的 0x84..0xA4，结果画面"特别绿"，
         * 说明该组并非单纯的 R/B 通道增益（含 AE/AGC 成分），盲目改动会劣化色彩 → 已回退。
         * 真正的色彩问题改走【YUV422 + 软件转换】解决，与例程一致，见下方 0x32F0。 */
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
        nt99141_write_reg_check(0x3201, 0x7F);
        nt99141_write_reg_check(0x3069, 0x05);
        nt99141_write_reg_check(0x306A, 0x05);
        /* 输出格式改为 YUV422（高 4 位 0 = YCbCr），与例程"颜色正常"的方案一致。
         * RGB565 直出会绕过传感器 ISP 在 YUV 域做的 AWB/CCM 色彩处理而发绿；
         * 改 YUV422 后由 MCU 用标准 BT.601 系数转 RGB565（见 camera_display.c 的
         * cam_producer），色彩交给传感器，转换是标准数学，颜色才正常。
         * 注意帧大小不变：YUV422 与 RGB565 同为 2 字节/像素 = 153600 字节。 */
        nt99141_write_reg_check(0x32F0, 0x01);
        nt99141_write_reg(0x3021, 0x06);
        nt99141_write_reg(0x3025, 0x00);
        nt99141_write_reg(0x3060, 0x01);

        NT99141_LOG("NT99141 RGB565 scaler: 960x720 -> 320x240, XCLK=%uMHz, PCLK~=%uMHz\r\n",
                    (unsigned)NT99141_XCLK_MHZ,
                    (unsigned)(NT99141_XCLK_MHZ * 32U / 19U));
        return 0U;
    }

    if (width < 56U) width = 56U;
    if (height < 42U) height = 42U;
    if (width > 1280U) width = 1280U;
    if (height > 720U) height = 720U;

    width &= 0xFFFEU;
    height &= 0xFFFEU;

    /* 通用尺寸分支：只写 scaler 输出宽高 */
    nt99141_write_reg(0x32E0, (uint8_t)(width >> 8));
    nt99141_write_reg(0x32E1, (uint8_t)(width & 0xFFU));
    nt99141_write_reg(0x32E2, (uint8_t)(height >> 8));
    nt99141_write_reg(0x32E3, (uint8_t)(height & 0xFFU));
    nt99141_write_reg(0x3060, 0x01);

    NT99141_LOG("NT99141 scaler out: %u x %u\r\n", width, height);
    return 0U;
}

/* ======================================================================================== */
/* 图像参数控制函数（亮度/对比度/饱和度/锐度/特效/测试图/曝光/白平衡）                          */
/* 寄存器映射参照 ESP32-Camera 的 NT99141 驱动，与 OV5640 不同。                              */
/* ======================================================================================== */

void nt99141_brightness(uint8_t bright)
{
    static const uint8_t bright_tbl[9] = {0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98, 0xA0};
    uint8_t value;

    if (bright > 8U) bright = 4U;
    value = bright_tbl[bright];

    nt99141_write_reg(0x32F2, value);
    nt99141_write_reg(0x3060, 0x01);
}

void nt99141_contrast(uint8_t contrast)
{
    uint8_t val1 = 0x00, val2 = 0x80;

    if (contrast > 6U) contrast = 3U;

    switch (contrast)
    {
        case 0: val1 = 0x30; val2 = 0x50; break;
        case 1: val1 = 0x20; val2 = 0x60; break;
        case 2: val1 = 0x10; val2 = 0x70; break;
        case 3: val1 = 0x00; val2 = 0x80; break;
        case 4: val1 = 0xF0; val2 = 0x90; break;
        case 5: val1 = 0xE0; val2 = 0xA0; break;
        case 6: val1 = 0xD0; val2 = 0xB0; break;
        default: break;
    }

    nt99141_write_reg(0x32FC, val1);
    nt99141_write_reg(0x32F2, val2);
    nt99141_write_reg(0x3060, 0x01);
}

void nt99141_color_saturation(uint8_t sat)
{
    uint8_t level = sat;
    uint8_t value;

    if (level > 6U) level = 3U;

    if (level <= 3U)
        value = 0x80U - (3U - level) * 8U;
    else
        value = 0x80U + (level - 3U) * 8U;

    nt99141_write_reg(0x32F3, value);
    nt99141_write_reg(0x3060, 0x01);
}

void nt99141_sharpness(uint8_t sharp)
{
    static const uint16_t edge_tbl[7] = {0x000, 0x050, 0x070, 0x080, 0x0A0, 0x0C0, 0x100};
    uint16_t edge;
    uint8_t ctrl;
    uint8_t noise_bits;

    if (sharp > 6U) sharp = 3U;

    ctrl = nt99141_read_reg(0x3201);

    if (sharp == 0U)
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

    nt99141_write_reg(0x3060, 0x01);
}

/* 特效表：{特效类型, U/Cb 参数, V/Cr 参数} */
static const uint8_t NT99141_EFFECTS_TBL[7][3] =
{
    {0x00, 0x80, 0x80},
    {0x03, 0x80, 0x80},
    {0x02, 0x80, 0x80},
    {0x01, 0x80, 0x80},
    {0x05, 0x2A, 0xF0},
    {0x05, 0xF0, 0x80},
    {0x05, 0x60, 0x20},
};

void nt99141_special_effects(uint8_t eft)
{
    if (eft > 6U) eft = 0U;

    nt99141_write_reg(0x32F1, NT99141_EFFECTS_TBL[eft][0]);
    nt99141_write_reg(0x32F4, NT99141_EFFECTS_TBL[eft][1]);
    nt99141_write_reg(0x32F5, NT99141_EFFECTS_TBL[eft][2]);
    nt99141_write_reg(0x3060, 0x01);
}

void nt99141_test_pattern(uint8_t mode)
{
    if (mode > 1U) mode = 0U;

    if (mode == 0U)
    {
        nt99141_write_reg(0x3025, 0x00);
    }
    else if (mode == 1U)
    {
        nt99141_write_reg(0x3025, 0x02);
    }
}

void nt99141_exposure(uint8_t exposure)
{
    static const uint8_t ae_targets[7] = {0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38};

    if (exposure > 6U) exposure = 0U;

    nt99141_write_reg(0x32BC, ae_targets[exposure]);
    nt99141_write_reg(0x3060, 0x01);
}

void nt99141_light_mode(uint8_t mode)
{
    uint8_t ctrl;

    if (mode > 4U) mode = 0U;

    ctrl = nt99141_read_reg(0x3201);

    if (mode == 0U)
    {
        nt99141_write_reg(0x3201, ctrl | 0x10U);
    }
    else
    {
        nt99141_write_reg(0x3201, ctrl & (uint8_t)~0x10U);

        switch (mode)
        {
            case 1:
                nt99141_write_reg(0x3290, 0x01); nt99141_write_reg(0x3291, 0x38);
                nt99141_write_reg(0x3296, 0x01); nt99141_write_reg(0x3297, 0x68);
                break;
            case 2:
                nt99141_write_reg(0x3290, 0x01); nt99141_write_reg(0x3291, 0x51);
                nt99141_write_reg(0x3296, 0x01); nt99141_write_reg(0x3297, 0x00);
                break;
            case 3:
                nt99141_write_reg(0x3290, 0x01); nt99141_write_reg(0x3291, 0x51);
                nt99141_write_reg(0x3296, 0x01); nt99141_write_reg(0x3297, 0x00);
                break;
            case 4:
                nt99141_write_reg(0x3290, 0x01); nt99141_write_reg(0x3291, 0x30);
                nt99141_write_reg(0x3296, 0x01); nt99141_write_reg(0x3297, 0xCB);
                break;
            default: break;
        }
    }

    nt99141_write_reg(0x3060, 0x01);
}
