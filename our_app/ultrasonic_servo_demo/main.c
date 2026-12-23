// 超声波云台扫描：SG90 舵机左右转动 + HC-SR04 在每个角度测距
// 引脚（按通用底板丝印）：
//   舵机信号 PWM/D2 -> GPIO2
//   HC-SR04 Trig -> MISO (GPIO7)
//   HC-SR04 Echo -> MOSI (GPIO8)
//   HC-SR04 Vcc -> 5V, GND -> GND
#include <stdio.h>

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"

#define GPIO_SERVO 2
#define GPIO_TRIG  7
#define GPIO_ECHO  8

static void servo_pulse(unsigned int high_us)
{
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE1);
    hi_udelay(high_us);
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE0);
    hi_udelay(20000 - high_us);
}

// 持续发 PWM 把舵机保持在指定角度 hold_ms 毫秒
static void servo_hold(int deg, int hold_ms)
{
    unsigned int us = (unsigned int)(500 + deg * 2000 / 180);
    unsigned long t0 = (unsigned long)hi_get_us();
    unsigned long dur = (unsigned long)hold_ms * 1000UL;

    while ((unsigned long)hi_get_us() - t0 < dur) {
        servo_pulse(us);
    }
}

// 返回厘米数；超时/无回波返回 -1
static float ultrasonic_cm(void)
{
    IotGpioValue v = IOT_GPIO_VALUE0;
    unsigned long t0, t_high, t_low;

    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE1);
    hi_udelay(20);
    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE0);

    t0 = (unsigned long)hi_get_us();
    while (1) {
        IoTGpioGetInputVal(GPIO_ECHO, &v);
        if (v == IOT_GPIO_VALUE1) break;
        if ((unsigned long)hi_get_us() - t0 > 30000) return -1.0f;
    }
    t_high = (unsigned long)hi_get_us();

    while (1) {
        IoTGpioGetInputVal(GPIO_ECHO, &v);
        if (v == IOT_GPIO_VALUE0) break;
        if ((unsigned long)hi_get_us() - t_high > 35000) return -1.0f;
    }
    t_low = (unsigned long)hi_get_us();
    return (float)(t_low - t_high) * 0.034f / 2.0f;
}

static void init_gpios(void)
{
    IoTGpioInit(GPIO_SERVO);
    hi_io_set_func(GPIO_SERVO, HI_IO_FUNC_GPIO_2_GPIO);
    IoTGpioSetDir(GPIO_SERVO, IOT_GPIO_DIR_OUT);
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE0);

    IoTGpioInit(GPIO_TRIG);
    IoTGpioInit(GPIO_ECHO);
    hi_io_set_func(GPIO_TRIG, HI_IO_FUNC_GPIO_7_GPIO);
    hi_io_set_func(GPIO_ECHO, HI_IO_FUNC_GPIO_8_GPIO);
    IoTGpioSetDir(GPIO_TRIG, IOT_GPIO_DIR_OUT);
    IoTGpioSetDir(GPIO_ECHO, IOT_GPIO_DIR_IN);
    IoTGpioSetOutputVal(GPIO_TRIG, IOT_GPIO_VALUE0);
}

static void scan_at(int deg)
{
    float cm;

    servo_hold(deg, 600);          // 转到该角度并稳住
    cm = ultrasonic_cm();          // 测一次距离
    if (cm < 0.0f) {
        printf("[SCAN] angle=%3d  no echo\r\n", deg);
    } else {
        printf("[SCAN] angle=%3d  dist=%.1f cm\r\n", deg, cm);
    }
}

static void UltrasonicServoTask(void *arg)
{
    (void)arg;

    init_gpios();
    printf("[SCAN] ultrasonic servo scan start\r\n");
    printf("[SCAN] servo=GPIO2  trig=GPIO7  echo=GPIO8\r\n");
    servo_hold(90, 600);

    while (1) {
        // 从左到右
        for (int a = 0; a <= 180; a += 30) {
            scan_at(a);
        }
        // 从右到左（跳过端点避免重复打印）
        for (int a = 150; a >= 30; a -= 30) {
            scan_at(a);
        }
    }
}

static void UltrasonicServoDemo(void)
{
    osThreadAttr_t attr = {0};
    attr.name = "UltrasonicServoTask";
    attr.stack_size = 4096;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)UltrasonicServoTask, NULL, &attr) == NULL) {
        printf("[SCAN] create task failed\r\n");
    }
}

SYS_RUN(UltrasonicServoDemo);
