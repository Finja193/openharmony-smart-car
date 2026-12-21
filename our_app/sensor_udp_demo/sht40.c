#include "sht40.h"
#include "iot_i2c.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define SHT40_I2C_ID 0

// CRC-8 with polynomial 0x31, init 0xFF (Sensirion standard)
static unsigned char sht40_crc(const unsigned char *data, unsigned int len)
{
    unsigned char crc = 0xFF;
    for (unsigned int i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned char bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (unsigned char)((crc << 1) ^ 0x31);
            } else {
                crc = (unsigned char)(crc << 1);
            }
        }
    }
    return crc;
}

int sht40_init(void)
{
    unsigned char cmd = SHT40_CMD_SOFT_RESET;
    unsigned int ret = IoTI2cWrite(SHT40_I2C_ID, SHT40_I2C_ADDR8, &cmd, 1);
    if (ret != 0) {
        printf("[SHT40] soft reset failed: 0x%x\r\n", ret);
        return -1;
    }
    usleep(1000);
    printf("[SHT40] init ok (soft reset sent)\r\n");
    return 0;
}

int sht40_read(float *temp_c, float *humi_pct)
{
    // Trigger medium-precision measurement (both T and H)
    unsigned char cmd = SHT40_CMD_MEAS_MED;
    unsigned int ret = IoTI2cWrite(SHT40_I2C_ID, SHT40_I2C_ADDR8, &cmd, 1);
    if (ret != 0) {
        printf("[SHT40] meas cmd write failed: 0x%x\r\n", ret);
        return -1;
    }

    // Wait for measurement to complete (generous, covers all precision levels)
    usleep(20000);

    // Read 6 bytes: temp(2) + crc(1) + humi(2) + crc(1)
    unsigned char data[6] = {0};
    ret = IoTI2cRead(SHT40_I2C_ID, SHT40_I2C_ADDR8, data, 6);
    if (ret != 0) {
        printf("[SHT40] read failed: 0x%x\r\n", ret);
        return -1;
    }

    // Verify CRC
    if (data[2] != sht40_crc(&data[0], 2) || data[5] != sht40_crc(&data[3], 2)) {
        printf("[SHT40] CRC fail: %02X %02X %02X %02X %02X %02X\r\n",
            data[0], data[1], data[2], data[3], data[4], data[5]);
        return -1;
    }

    unsigned short rawT = (unsigned short)((data[0] << 8) | data[1]);
    unsigned short rawH = (unsigned short)((data[3] << 8) | data[4]);

    // Datasheet conversion formulas
    // T = -45 + 175 * raw / 65535
    // RH = 100 * raw / 65535  (clamp 0..100)
    *temp_c = -45.0f + 175.0f * (float)rawT / 65535.0f;
    float rh = 100.0f * (float)rawH / 65535.0f;
    if (rh < 0.0f) rh = 0.0f;
    if (rh > 100.0f) rh = 100.0f;
    *humi_pct = rh;

    return 0;
}
