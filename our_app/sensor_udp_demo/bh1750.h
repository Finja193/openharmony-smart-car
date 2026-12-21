#ifndef BH1750_H
#define BH1750_H

// BH1750 digital ambient light sensor
// 7-bit I2C address: 0x23, 8-bit: 0x46
#define BH1750_I2C_ADDR7   0x23
#define BH1750_I2C_ADDR8   (0x23 << 1)

// Commands
#define BH1750_CMD_POWER_ON        0x01
#define BH1750_CMD_CONT_H_RES      0x10  // continuous, high resolution (0.5 lux)
#define BH1750_CMD_ONE_TIME_H_RES  0x40  // one-time, high resolution

// Initialize: power on + continuous H-resolution mode.
// Returns 0 on success, -1 on failure.
int bh1750_init(void);

// Read ambient light in lux.
// On success returns 0 and fills lux. On failure returns -1.
int bh1750_read(float *lux);

#endif // BH1750_H
