#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"

#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"
#include "iot_i2c.h"

#define I2C_ID 0
#define I2C_BAUDRATE (400 * 1000)
#define GPIO13 13
#define GPIO14 14
#define FUNC_SDA 6
#define FUNC_SCL 6

#define GPIO_LEFT_IR 11
#define GPIO_RIGHT_IR 12

static void i2c_init(void)
{
    hi_io_set_func(GPIO13, FUNC_SDA);
    hi_io_set_func(GPIO14, FUNC_SCL);
    unsigned int ret = IoTI2cInit(I2C_ID, I2C_BAUDRATE);
    if (ret != 0) {
        printf("[DIAG] I2C init failed: 0x%x\r\n", ret);
        return;
    }
    usleep(20 * 1000);
    printf("[DIAG] I2C init ok\r\n");
}

static void i2c_full_scan(void)
{
    printf("[DIAG] I2C full scan start (read probe)\r\n");
    int found = 0;

    for (int addr7 = 0x03; addr7 <= 0x77; addr7++) {
        unsigned char addr8 = (unsigned char)(addr7 << 1);
        unsigned char buf = 0;
        unsigned int ret = IoTI2cRead(I2C_ID, addr8, &buf, 1);
        if (ret == 0) {
            printf("[DIAG] I2C ACK at 7bit=0x%02X (8bit=0x%02X)\r\n", addr7, addr8);
            found++;
        }
    }

    printf("[DIAG] I2C scan done, %d device(s)\r\n", found);
}

static void gpio_init(void)
{
    IoTGpioInit(GPIO_LEFT_IR);
    hi_io_set_func(GPIO_LEFT_IR, 0);
    IoTGpioSetDir(GPIO_LEFT_IR, IOT_GPIO_DIR_IN);
    hi_io_set_pull(GPIO_LEFT_IR, 1);

    IoTGpioInit(GPIO_RIGHT_IR);
    hi_io_set_func(GPIO_RIGHT_IR, 0);
    IoTGpioSetDir(GPIO_RIGHT_IR, IOT_GPIO_DIR_IN);
    hi_io_set_pull(GPIO_RIGHT_IR, 1);

    printf("[DIAG] GPIO IR init ok: left=GPIO%d right=GPIO%d\r\n",
        GPIO_LEFT_IR, GPIO_RIGHT_IR);
}

static void read_ir(void)
{
    IotGpioValue left = IOT_GPIO_VALUE1;
    IotGpioValue right = IOT_GPIO_VALUE1;

    IoTGpioGetInputVal(GPIO_LEFT_IR, &left);
    IoTGpioGetInputVal(GPIO_RIGHT_IR, &right);

    printf("[DIAG] IR left=%s right=%s\r\n",
        (left == IOT_GPIO_VALUE0) ? "black" : "white",
        (right == IOT_GPIO_VALUE0) ? "black" : "white");
}

static void SensorDiagTask(void)
{
    printf("[APP] sensor_diag_demo start\r\n");

    i2c_init();
    i2c_full_scan();
    gpio_init();

    while (1) {
        read_ir();
        sleep(1);
    }
}

static void SensorDiagEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "sensor_diag_demo";
    attr.stack_size = 8192;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)SensorDiagTask, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(SensorDiagEntry);
