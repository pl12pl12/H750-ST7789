#ifndef __FONT_H
#define __FONT_H

#include "stdint.h"

typedef struct {
    const uint8_t width;
    uint8_t height;
    const uint16_t *data;
} FontDef;

//Font lib.
extern FontDef Font_7x10;
extern FontDef Font_11x18;
extern FontDef Font_16x26;

/* 128x128 pixel RGB565 image */
extern const unsigned char gImage_keil_icon[7200] ;


/* 图片数据已裁剪(H750 Flash 只有 128KB), 如需显示图片请自行转换 RGB565 数据 */
#endif
