// SG90 舵机测试：控制脚 GPIO2（底板舵机接口 / PWM 丝印）
// 20ms 周期：0.5ms 高 -> 0°，1.5ms -> 90°，2.5ms -> 180°
// 每个角度持续发送脉冲保持约 1 秒，再慢慢扫到下一个角度
#include <stdio.h>

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"

#define GPIO_SERVO 2

static void servo_pulse(unsigned int high_us)
{
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE1);
    hi_udelay(high_us);
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE0);
    hi_udelay(20000 - high_us);
}

// 持续输出脉冲保持指定角度 hold_ms 毫秒
static void servo_hold(int deg, int hold_ms)
{
    unsigned int us = (unsigned int)(500 + deg * 2000 / 180);
    unsigned long t0 = (unsigned long)hi_get_us();
    unsigned long dur = (unsigned long)hold_ms * 1000UL;
    while ((unsigned long)hi_get_us() - t0 < dur) {
        servo_pulse(us);
    }
}

static void ServoTask(void *arg)
{
    (void)arg;

    IoTGpioInit(GPIO_SERVO);
    hi_io_set_func(GPIO_SERVO, HI_IO_FUNC_GPIO_2_GPIO);
    IoTGpioSetDir(GPIO_SERVO, IOT_GPIO_DIR_OUT);
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE0);

    printf("[SERVO] test start on GPIO2 (slow sweep)\r\n");
    servo_hold(90, 800);
    printf("[SERVO] move to 0 deg\r\n");
    servo_hold(0, 1000);

    while (1) {
        printf("[SERVO] 0 deg\r\n");
        servo_hold(0, 1000);
        printf("[SERVO] 45 deg\r\n");
        servo_hold(45, 800);
        printf("[SERVO] 90 deg\r\n");
        servo_hold(90, 800);
        printf("[SERVO] 135 deg\r\n");
        servo_hold(135, 800);
        printf("[SERVO] 180 deg\r\n");
        servo_hold(180, 1000);
        printf("[SERVO] 135 deg\r\n");
        servo_hold(135, 800);
        printf("[SERVO] 90 deg\r\n");
        servo_hold(90, 800);
        printf("[SERVO] 45 deg\r\n");
        servo_hold(45, 800);
    }
}

static void ServoDemo(void)
{
    osThreadAttr_t attr = {0};
    attr.name = "ServoTask";
    attr.stack_size = 4096;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)ServoTask, NULL, &attr) == NULL) {
        printf("[SERVO] create task failed\r\n");
    }
}

SYS_RUN(ServoDemo);
