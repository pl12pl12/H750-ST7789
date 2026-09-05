/**
 ****************************************************************************************************
 * @file        sccb.c
 * @author      正点原子团队，当前工程用于 NT99141 寄存器读写
 * @version     V1.0
 * @date        2020-04-03
 * @brief       SCCB 软件模拟总线驱动
 ****************************************************************************************************
 */

#include "./BSP/OV5640/sccb.h"
#include "./SYSTEM/delay/delay.h"

/**
 * @brief       初始化 SCCB 引脚
 */
void sccb_init(void)
{
    SCCB_SCL_GPIO_CLK_ENABLE();     /* 使能 SCL 端口时钟 */
    SCCB_SDA_GPIO_CLK_ENABLE();     /* 使能 SDA 端口时钟 */

    sys_gpio_set(SCCB_SCL_GPIO_PORT, SCCB_SCL_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_OD, SYS_GPIO_SPEED_LOW, SYS_GPIO_PUPD_PU);

    sys_gpio_set(SCCB_SDA_GPIO_PORT, SCCB_SDA_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_OD, SYS_GPIO_SPEED_LOW, SYS_GPIO_PUPD_PU);

    sccb_stop();                    /* 总线空闲，发送停止条件 */
}

/**
 * @brief       SCCB 时序延时
 */
static void sccb_delay(void)
{
    delay_us(100);
}

/**
 * @brief       主机主动驱动 SDA 输出
 */
static void sccb_sda_drive(void)
{
    sys_gpio_set(SCCB_SDA_GPIO_PORT, SCCB_SDA_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_PP, SYS_GPIO_SPEED_LOW, SYS_GPIO_PUPD_PU);
}

/**
 * @brief       释放 SDA，由上拉或从机驱动
 */
static void sccb_sda_release(void)
{
    sys_gpio_set(SCCB_SDA_GPIO_PORT, SCCB_SDA_GPIO_PIN,
                 SYS_GPIO_MODE_OUT, SYS_GPIO_OTYPE_OD, SYS_GPIO_SPEED_LOW, SYS_GPIO_PUPD_PU);
    SCCB_SDA(1);
}

/**
 * @brief       产生 SCCB 起始条件
 */
void sccb_start(void)
{
    SCCB_SDA(1);
    SCCB_SCL(1);
    sccb_delay();
    SCCB_SDA(0);    /* SCL 为高时，SDA 从高到低表示 START */
    sccb_delay();
    SCCB_SCL(0);    /* 拉低 SCL，准备传输数据 */
    sccb_delay();
}

/**
 * @brief       产生 SCCB 停止条件
 */
void sccb_stop(void)
{
    SCCB_SDA(0);
    sccb_delay();
    SCCB_SCL(1);
    sccb_delay();
    SCCB_SDA(1);    /* SCL 为高时，SDA 从低到高表示 STOP */
    sccb_delay();
}

/**
 * @brief       发送 NACK 应答
 */
void sccb_nack(void)
{
    sccb_sda_release();
    sccb_delay();
    SCCB_SCL(1);    /* 产生一个时钟周期 */
    sccb_delay();
    SCCB_SCL(0);
    sccb_delay();
}

/**
 * @brief       SCCB 发送一个字节
 * @param       data: 要发送的数据
 * @retval      0=收到 ACK，1=未收到 ACK
 */
uint8_t sccb_send_byte(uint8_t data)
{
    uint8_t t, res;

    sccb_sda_drive();

    for (t = 0; t < 8; t++)
    {
        SCCB_SDA((data & 0x80) >> 7);   /* 先发送最高位 */
        sccb_delay();
        SCCB_SCL(1);
        sccb_delay();
        SCCB_SCL(0);
        data <<= 1;
    }

    sccb_sda_release();                 /* 第 9 个时钟读取从机 ACK */
    sccb_delay();
    SCCB_SCL(1);
    sccb_delay();

    if (SCCB_READ_SDA)
    {
        res = 1;                        /* SDA=1 表示未应答 */
    }
    else
    {
        res = 0;                        /* SDA=0 表示应答成功 */
    }

    SCCB_SCL(0);
    return res;
}

/**
 * @brief       SCCB 读取一个字节
 * @retval      读取到的数据
 */
uint8_t sccb_read_byte(void)
{
    uint8_t i, receive = 0;

    sccb_sda_release();

    for (i = 0; i < 8; i++)
    {
        receive <<= 1;
        SCCB_SCL(1);
        sccb_delay();

        if (SCCB_READ_SDA)
        {
            receive++;
        }

        SCCB_SCL(0);
        sccb_delay();
    }

    return receive;
}
