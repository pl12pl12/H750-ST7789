# STM32H750 ST7789 屏幕驱动例程

一个基于 **STM32H750VBT6** + **ST7789 2.4 寸 IPS 屏（240×320）** 的 Keil MDK 工程示例。  
使用硬件 SPI2 全双工通信，支持 **DMA 全传输**，并包含常用的填色、像素、直线、矩形、圆、三角形、文字等绘图 API。

---

## 功能特性

- 240 × 320 分辨率、RGB565 16 位色深
- 硬件 SPI2 + 软件片选（CS）+ DMA 发送
- 公共 API 向后兼容常见 ST7789 开源驱动
- 已修复颜色字节序、首字符丢失、DMA 完成判断等典型坑点
- `ST7789_Test()` 开机自检：填色 + 文字 + 基础图形

---

## 硬件接线

| 屏幕引脚 | STM32 引脚 | 说明 |
|---------|-----------|------|
| VCC     | 3.3V      | 供电 |
| GND     | GND       | 地 |
| SCL/SCK | PB13      | SPI2_SCK |
| SDA/MOSI| PB15      | SPI2_MOSI |
| RES/RST | PE0       | 复位，GPIO 推挽输出 |
| DC      | PB14      | 数据/命令选择，GPIO 推挽输出 |
| CS      | PB12      | 软件片选，GPIO 推挽输出 |
| BLK/LED | 3.3V / PWM | 背光，可直接接 3.3V |

> 引脚定义在 `ST7789/st7789.h` 中直接指定，不依赖 CubeMX 生成的宏名。

---

## 开发环境

- **IDE**: Keil µVision 5.38+（ARM Compiler 5.06 update 7）
- **CubeMX**: STM32CubeMX 6.x（可选，用于重新生成 HAL 代码）
- **芯片包**: Keil.STM32H7xx_DFP 3.x+
- **调试器**: J-Link / ST-Link（工程已配置 J-Link）

---

## 工程结构

```text
H750Test/
├── Core/                    # CubeMX 生成的 HAL 核心代码
│   ├── Inc/main.h
│   └── Src/main.c           # 调用 ST7789_Init() 与 ST7789_Test()
├── Drivers/                 # STM32H7xx HAL 库与 CMSIS
├── MDK-ARM/
│   ├── H750Test.uvprojx     # Keil 工程文件
│   └── H750Test.sct         # 分散加载文件（DMA 缓冲放到 AXI SRAM）
├── ST7789/
│   ├── st7789.c             # ST7789 驱动实现
│   ├── st7789.h             # 硬件配置、命令常量、API 声明
│   ├── fonts.c              # 字体数据（已裁剪）
│   └── fonts.h
├── H750Test.ioc             # STM32CubeMX 配置文件
└── README.md                # 本文件
```

---

## 快速开始

1. 用 Keil 打开 `MDK-ARM/H750Test.uvprojx`。
2. 点击 **Rebuild** 编译（预期 0 Error / 0 Warning）。
3. 连接 J-Link 或 ST-Link，选择对应调试器。
4. 点击 **Download / Debug** 烧录。
5. 复位后屏幕会运行 `ST7789_Test()` 自检，随后主循环交替显示文字与纯色。

---

## 关键配置

所有屏幕相关配置集中在 `ST7789/st7789.h`：

```c
#define ST7789_SPI_PORT hspi2      /* 使用 SPI2 */
#define USE_DMA                    /* 启用 DMA */

#define ST7789_RST_PORT GPIOE
#define ST7789_RST_PIN  GPIO_PIN_0
#define ST7789_DC_PORT  GPIOB
#define ST7789_DC_PIN   GPIO_PIN_14
#define ST7789_CS_PORT  GPIOB
#define ST7789_CS_PIN   GPIO_PIN_12

#define USING_240X320              /* 240x320 2.4 寸屏 */
#define ST7789_ROTATION 0          /* 旋转角度 0-3 */
```

如果你使用其他分辨率或旋转方向，修改对应的宏即可；公共 API 签名保持不变。

---

## 常用 API 示例

```c
ST7789_Init();                                      /* 初始化 */
ST7789_Fill_Color(BLACK);                          /* 全屏清黑 */
ST7789_WriteString(20, 80, "Hello!", Font_11x18, WHITE, BLACK);
ST7789_DrawRectangle(10, 10, 100, 50, RED);       /* 空心矩形 */
ST7789_DrawFilledCircle(120, 160, 30, BLUE);       /* 实心圆 */
```

---

## 注意事项

1. **H750 内置 Flash 仅 128KB**：原例程字体/图片数组可能超出 Flash，本项目 `fonts.c` 已裁剪为 3 个常用字体。
2. **SPI2 软件 CS**：PB12 在 CubeMX 中配置为 GPIO 输出，由驱动代码控制拉低/拉高；发送像素数据期间 CS 必须保持低电平，否则 ST7789 会丢数据。
3. **DMA 完成判断**：使用 `HAL_SPI_TxCpltCallback` 标志等待 SPI 真正发送完毕（EOT），而不是仅等待 DMA 就绪。
4. **字节序**：ST7789 通过 SPI 接收 RGB565 大端数据，驱动内部已完成小端到大端的转换。
5. **CubeMX 重新生成**：重新生成后请检查 `spi.c` 中 PB13/PB15 速率是否为 Very High，NSS 是否为 Soft。

---

## 版本记录

| 版本 | 日期 | 说明 |
|------|------|------|
| v1.0.0 | 2026-08-21 | 初始版本：H750 + ST7789 240×320，SPI2 DMA，字体裁剪，驱动重构 |

---

## 参考

- ST7789V/V2 Datasheet
- STM32H7xx HAL 库官方例程
- 本工程基于开源 ST7789 STM32 驱动二次开发
