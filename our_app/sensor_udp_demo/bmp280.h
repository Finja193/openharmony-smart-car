#ifndef BMP280_H
#define BMP280_H

// BMP280 barometric pressure sensor (I2C 0x76 or 0x77)
int bmp280_init(void);

// Returns 0 on success and fills temp (C) and press (hPa).
int bmp280_read(float *temp, float *press);

#endif // BMP280_H
