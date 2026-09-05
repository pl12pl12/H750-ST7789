#ifndef NT99141_CONFIG_H
#define NT99141_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT99141_CHIP_ID              0x1410U
#define NT99141_SATURATION_MIDDLE    3U
#define NT99141_SHARPNESS_LIGHT      4U

typedef enum
{
    NT99141_OK = 0,
    NT99141_ERROR_ARGUMENT = -1,
    NT99141_ERROR_IO = -2,
    NT99141_ERROR_CHIP_ID = -3
} nt99141_status_t;

typedef enum
{
    NT99141_SIZE_320X240 = 0,
    NT99141_SIZE_640X480,
    NT99141_SIZE_800X600
} nt99141_size_t;

typedef enum
{
    NT99141_RGB565_F10 = 0x10,
    NT99141_RGB565_F11 = 0x11,
    NT99141_RGB565_F12 = 0x12,
    NT99141_RGB565_F13 = 0x13
} nt99141_rgb565_format_t;

typedef struct
{
    nt99141_size_t size;
    nt99141_rgb565_format_t format;
    uint8_t auto_exposure;
    uint8_t auto_white_balance;
    uint8_t saturation;
    uint8_t sharpness;
} nt99141_config_t;

nt99141_config_t nt99141_config_default(void);
int nt99141_probe(uint16_t *chip_id);
int nt99141_configure(const nt99141_config_t *config);
int nt99141_set_size(nt99141_size_t size);
int nt99141_set_rgb565_format(nt99141_rgb565_format_t format);
int nt99141_set_auto_exposure(uint8_t enable);
int nt99141_set_auto_white_balance(uint8_t enable);
int nt99141_set_saturation(uint8_t level);
int nt99141_set_sharpness(uint8_t level);
int nt99141_set_test_pattern(uint8_t enable);
int nt99141_write_register(uint16_t reg, uint8_t value);
int nt99141_read_register(uint16_t reg, uint8_t *value);

#ifdef __cplusplus
}
#endif

#endif
