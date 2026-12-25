#ifndef AHT20_H
#define AHT20_H

// AHT20 digital temperature & humidity sensor (I2C address 0x38)
int aht20_init(void);

// Returns 0 on success and fills temp (C) and humi (%RH).
int aht20_read(float *temp, float *humi);

#endif // AHT20_H
