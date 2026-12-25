#include "bmp280.h"
#include "iot_i2c.h"
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define BMP280_I2C_ID 0

static unsigned char g_addr8 = 0;
static uint16_t T1;
static int16_t  T2, T3;
static uint16_t P1;
static int16_t  P2, P3, P4, P5, P6, P7, P8, P9;

static int bmp_write(unsigned char reg, unsigned char val)
{
    unsigned char b[2] = {reg, val};
    return (IoTI2cWrite(BMP280_I2C_ID, g_addr8, b, 2) == 0) ? 0 : -1;
}

static int bmp_read(unsigned char reg, unsigned char *buf, unsigned int len)
{
    if (IoTI2cWrite(BMP280_I2C_ID, g_addr8, &reg, 1) != 0) {
        return -1;
    }
    if (IoTI2cRead(BMP280_I2C_ID, g_addr8, buf, len) != 0) {
        return -1;
    }
    return 0;
}

static uint16_t u16(const unsigned char *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static int16_t s16(const unsigned char *p)
{
    return (int16_t)u16(p);
}

int bmp280_init(void)
{
    static const unsigned char cand[2] = {0x76, 0x77};
    unsigned char id = 0;
    int found = 0;
    for (int i = 0; i < 2; i++) {
        g_addr8 = (unsigned char)(cand[i] << 1);
        if (bmp_read(0xD0, &id, 1) == 0 && id == 0x58) {
            found = 1;
            printf("[BMP280] found at 0x%02X, id=0x%02X\r\n", cand[i], id);
            break;
        }
    }
    if (!found) {
        printf("[BMP280] not found (0x76/0x77) id=0x%02X\r\n", id);
        return -1;
    }

    unsigned char c[24] = {0};
    if (bmp_read(0x88, c, 24) != 0) {
        printf("[BMP280] read calibration failed\r\n");
        return -1;
    }
    T1 = u16(c + 0);  T2 = s16(c + 2);  T3 = s16(c + 4);
    P1 = u16(c + 6);  P2 = s16(c + 8);  P3 = s16(c + 10);
    P4 = s16(c + 12); P5 = s16(c + 14); P6 = s16(c + 16);
    P7 = s16(c + 18); P8 = s16(c + 20); P9 = s16(c + 22);

    bmp_write(0xF5, 0xA0);  // config: standby 1000ms
    bmp_write(0xF4, 0x27);  // osrs_t x1, osrs_p x1, normal mode
    usleep(50 * 1000);
    printf("[BMP280] init ok\r\n");
    return 0;
}

int bmp280_read(float *temp, float *press)
{
    unsigned char d[6] = {0};
    if (bmp_read(0xF7, d, 6) != 0) {
        return -1;
    }
    int32_t adc_p = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
    int32_t adc_t = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);

    int32_t var1 = ((((adc_t >> 3) - ((int32_t)T1 << 1))) * ((int32_t)T2)) >> 11;
    int32_t var2 = (((((adc_t >> 4) - ((int32_t)T1)) * ((adc_t >> 4) - ((int32_t)T1))) >> 12) * ((int32_t)T3)) >> 14;
    int32_t t_fine = var1 + var2;
    *temp = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t pvar1 = (int64_t)t_fine - 128000;
    int64_t pvar2 = pvar1 * pvar1 * (int64_t)P6;
    pvar2 = pvar2 + ((pvar1 * (int64_t)P5) << 17);
    pvar2 = pvar2 + (((int64_t)P4) << 35);
    pvar1 = ((pvar1 * pvar1 * (int64_t)P3) >> 8) + ((pvar1 * (int64_t)P2) << 12);
    pvar1 = (((((int64_t)1) << 47) + pvar1) * (int64_t)P1) >> 33;
    if (pvar1 == 0) {
        printf("[BMP280] invalid pressure\r\n");
        *press = 0.0f;
        return -1;
    }
    int64_t p = 1048576 - adc_p;
    p = (((p << 31) - pvar2) * 3125) / pvar1;
    int64_t v1 = ((int64_t)P9 * (p >> 13) * (p >> 13)) >> 25;
    int64_t v2 = ((int64_t)P8 * p) >> 19;
    p = ((p + v1 + v2) >> 8) + (((int64_t)P7) << 4);
    *press = (float)p / 256.0f / 100.0f;  // hPa
    return 0;
}
