// HC-SR04 超声波测距测试（按官方小车样例：Trig=GPIO7，Echo=GPIO8）
#include <stdio.h>

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"

#define GPIO_TRIG 7
#define GPIO_ECHO 8

static void hcsr04_init(void)
{
    IoTGpioInit(GPIO_TRIG);
    IoTGpioInit(GPIO_ECHO);
    hi_io_set_func(GPIO_TRIG, HI_IO_FUNC_GPIO_7_GPIO);
    hi_io_set_func(GPIO_ECHO, HI_IO_FUNC_GPIO_8_GPIO);
    IoTGpioSetDir(GPIO_TRIG, IOT_GPIO_DIR_OUT);
    IoTGpioSetDir(GPIO_ECHO, IOT_GPIO_DIR_IN);
    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE0);
}

// 返回回波高电平时间(us)；超时返回 0
static unsigned long hcsr04_echo_us(void)
{
    IotGpioValue v = IOT_GPIO_VALUE0;
    unsigned long t0, t_high, t_low;

    // 发送 20us 触发脉冲
    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE1);
    hi_udelay(20);
    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE0);

    // 等待 Echo 变高（最多 30ms）
    t0 = (unsigned long)hi_get_us();
    while (1) {
        IoTGpioGetInputVal(GPIO_ECHO, &v);
        if (v == IOT_GPIO_VALUE1) break;
        if ((unsigned long)hi_get_us() - t0 > 30000) return 0;
    }
    t_high = (unsigned long)hi_get_us();

    // 等待 Echo 变低（最多 35ms）
    t0 = t_high;
    while (1) {
        IoTGpioGetInputVal(GPIO_ECHO, &v);
        if (v == IOT_GPIO_VALUE0) break;
        if ((unsigned long)hi_get_us() - t0 > 35000) return 0;
    }
    t_low = (unsigned long)hi_get_us();
    return t_low - t_high;
}

static void UltrasonicTask(void *arg)
{
    (void)arg;
    hcsr04_init();
    printf("[HC-SR04] test start: Trig=GPIO7(MISO) Echo=GPIO8(MOSI)\r\n");

    while (1) {
        unsigned long us = hcsr04_echo_us();
        if (us == 0) {
            printf("[HC-SR04] no echo / timeout\r\n");
        } else {
            float cm = (float)us * 0.034f / 2.0f;
            printf("[HC-SR04] echo=%lu us  distance=%.1f cm\r\n", us, cm);
        }
        osDelay(500);
    }
}

static void UltrasonicDemo(void)
{
    osThreadAttr_t attr;
    attr.name = "UltrasonicTask";
    attr.attr_bits = 0U;
    attr.cb_mem = NULL;
    attr.cb_size = 0U;
    attr.stack_mem = NULL;
    attr.stack_size = 4096;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)UltrasonicTask, NULL, &attr) == NULL) {
        printf("[HC-SR04] create task failed\r\n");
    }
}

SYS_RUN(UltrasonicDemo);
