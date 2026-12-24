#include "aht20.h"
#include "iot_i2c.h"
#include <stdio.h>
#include <unistd.h>

#define AHT20_I2C_ID 0
#define AHT20_ADDR8  (0x38 << 1)

int aht20_init(void)
{
    unsigned char st = 0;
    unsigned int ret = IoTI2cRead(AHT20_I2C_ID, AHT20_ADDR8, &st, 1);
    if (ret != 0) {
        printf("[AHT20] no ack (0x%x)\r\n", ret);
        return -1;
    }
    if ((st & 0x08) == 0) {
        unsigned char cmd[3] = {0xBE, 0x08, 0x00};
        ret = IoTI2cWrite(AHT20_I2C_ID, AHT20_ADDR8, cmd, 3);
        if (ret != 0) {
            printf("[AHT20] init cmd failed: 0x%x\r\n", ret);
            return -1;
        }
        usleep(10 * 1000);
    }
    printf("[AHT20] init ok, status=0x%02X\r\n", st);
    return 0;
}

int aht20_read(float *temp, float *humi)
{
    unsigned char cmd[3] = {0xAC, 0x33, 0x00};
    unsigned int ret = IoTI2cWrite(AHT20_I2C_ID, AHT20_ADDR8, cmd, 3);
    if (ret != 0) {
        printf("[AHT20] trigger failed: 0x%x\r\n", ret);
        return -1;
    }
    usleep(80 * 1000);

    unsigned char d[6] = {0};
    ret = IoTI2cRead(AHT20_I2C_ID, AHT20_ADDR8, d, 6);
    if (ret != 0) {
        printf("[AHT20] read failed: 0x%x\r\n", ret);
        return -1;
    }
    if (d[0] & 0x80) {
        printf("[AHT20] busy, status=0x%02X\r\n", d[0]);
        return -1;
    }
    unsigned int rh_raw = (((unsigned int)d[1] << 16) | ((unsigned int)d[2] << 8) | d[3]) >> 4;
    unsigned int t_raw = (((unsigned int)(d[3] & 0x0F)) << 16) | ((unsigned int)d[4] << 8) | d[5];
    *humi = (float)rh_raw * 100.0f / 1048576.0f;
    *temp = (float)t_raw * 200.0f / 1048576.0f - 50.0f;
    return 0;
}
