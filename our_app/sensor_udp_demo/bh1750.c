#include "bh1750.h"
#include "iot_i2c.h"
#include <stdio.h>
#include <unistd.h>

#define BH1750_I2C_ID 0

int bh1750_init(void)
{
    unsigned char cmd = BH1750_CMD_POWER_ON;
    unsigned int ret = IoTI2cWrite(BH1750_I2C_ID, BH1750_I2C_ADDR8, &cmd, 1);
    if (ret != 0) {
        printf("[BH1750] power on failed: 0x%x\r\n", ret);
        return -1;
    }
    usleep(10000);

    cmd = BH1750_CMD_CONT_H_RES;
    ret = IoTI2cWrite(BH1750_I2C_ID, BH1750_I2C_ADDR8, &cmd, 1);
    if (ret != 0) {
        printf("[BH1750] mode set failed: 0x%x\r\n", ret);
        return -1;
    }

    // Wait for first measurement to complete (H-res max ~180ms)
    usleep(200000);
    printf("[BH1750] init ok (continuous H-res)\r\n");
    return 0;
}

int bh1750_read(float *lux)
{
    unsigned char data[2] = {0};
    unsigned int ret = IoTI2cRead(BH1750_I2C_ID, BH1750_I2C_ADDR8, data, 2);
    if (ret != 0) {
        printf("[BH1750] read failed: 0x%x\r\n", ret);
        return -1;
    }

    unsigned short raw = (unsigned short)((data[0] << 8) | data[1]);
    // Datasheet: lux = raw / 1.2  (H-resolution mode)
    *lux = (float)raw / 1.2f;
    return 0;
}
