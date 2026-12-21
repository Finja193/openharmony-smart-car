#ifndef SHT40_H
#define SHT40_H

// SHT40 temperature & humidity sensor
// 7-bit I2C address: 0x44, 8-bit: 0x88
#define SHT40_I2C_ADDR7   0x44
#define SHT40_I2C_ADDR8   (0x44 << 1)

// Measurement commands (clock stretching enabled)
// 0x30 = high repeatability, 0x31 = medium (default), 0x32 = low
#define SHT40_CMD_MEAS_HIGH   0x30
#define SHT40_CMD_MEAS_MED    0x31
#define SHT40_CMD_MEAS_LOW    0x32
#define SHT40_CMD_SOFT_RESET  0x94

// Initialize: send soft reset. Returns 0 on success, -1 on failure.
int sht40_init(void);

// Read temperature and humidity.
// On success returns 0 and fills temp_c / humi_pct.
// On failure returns -1.
int sht40_read(float *temp_c, float *humi_pct);

#endif // SHT40_H
