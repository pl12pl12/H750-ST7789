#include "./USMART/usmart.h"
#include "./USMART/usmart_str.h"

/******************************************************************************************/
/* USMART 用户配置文件
 * 这里注册串口调试时允许调用的函数。
 * 命令示例：
 *   nt99141_light_mode(0)
 *   nt99141_exposure(3)
 *   nt99141_test_pattern(1)
 *   yuv_restart()
 */

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/OV5640/sccb.h"
#include "./BSP/NT99141/nt99141.h"
#include "./BSP/DCMI/dcmi.h"
#include "./BSP/CAMERA_YUV/camera_yuv.h"


/* 可被 USMART 串口命令调用的函数列表 */
struct _m_usmart_nametab usmart_nametab[] =
{
#if USMART_USE_WRFUNS == 1      /* 允许串口直接读写内存地址 */
    (void *)read_addr, "uint32_t read_addr(uint32_t addr)",
    (void *)write_addr, "void write_addr(uint32_t addr,uint32_t val)",
#endif
    (void *)delay_ms, "void delay_ms(uint16_t nms)",
    (void *)delay_us, "void delay_us(uint32_t nus)",

    (void *)nt99141_sharpness, "void nt99141_sharpness(uint8_t sharp)",
    (void *)nt99141_brightness, "void nt99141_brightness(uint8_t bright)",
    (void *)nt99141_contrast, "void nt99141_contrast(uint8_t contrast)",
    (void *)nt99141_exposure, "void nt99141_exposure(uint8_t exposure)",
    (void *)nt99141_light_mode, "void nt99141_light_mode(uint8_t mode)",
    (void *)nt99141_special_effects, "void nt99141_special_effects(uint8_t eft)",
    (void *)nt99141_color_saturation, "void nt99141_color_saturation(uint8_t sat)",
    (void *)nt99141_test_pattern, "void nt99141_test_pattern(uint8_t mode)",
    (void *)nt99141_outsize_set, "uint8_t nt99141_outsize_set(uint16_t offx,uint16_t offy,uint16_t width,uint16_t height)",
    (void *)nt99141_read_reg, "uint8_t nt99141_read_reg(uint16_t reg)",
    (void *)nt99141_write_reg, "uint8_t nt99141_write_reg(uint16_t reg,uint8_t data)",

    (void *)yuv_restart, "void yuv_restart(void)",
    (void *)camera_yuv_restart, "void camera_yuv_restart(void)",

    (void *)dcmi_cr_set, "void dcmi_cr_set(uint8_t pclk,uint8_t hsync,uint8_t vsync)",
    (void *)dcmi_set_window, "void dcmi_set_window(uint16_t sx,uint16_t sy,uint16_t width,uint16_t height)",
};

/******************************************************************************************/

/* USMART 控制器对象 */
struct _m_usmart_dev usmart_dev =
{
    usmart_nametab,
    usmart_init,
    usmart_cmd_rec,
    usmart_exe,
    usmart_scan,
    sizeof(usmart_nametab) / sizeof(struct _m_usmart_nametab), /* 已注册函数数量 */
    0,      /* 当前参数数量 */
    0,      /* 当前函数 ID */
    1,      /* 参数显示格式：0=十进制，1=十六进制 */
    0,      /* 参数类型位图：0=数字，1=字符串 */
    0,      /* 每个参数的长度 */
    0,      /* 参数缓冲区 */
};
