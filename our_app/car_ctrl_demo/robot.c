#include "iot_gpio.h"
#include "hi_io.h"

#include "robot.h"

// L9110S: GPIO0/1 control left wheel, GPIO9/10 control right wheel
#define GPIO_LEFT_A   0
#define GPIO_LEFT_B   1
#define GPIO_RIGHT_A  9
#define GPIO_RIGHT_B  10
#define GPIOFUNC 0

static void gpio_control(unsigned int gpio, IotGpioValue value)
{
    hi_io_set_func(gpio, GPIOFUNC);
    IoTGpioSetDir(gpio, IOT_GPIO_DIR_OUT);
    IoTGpioSetOutputVal(gpio, value);
}

void car_forward(void)
{
    gpio_control(GPIO_LEFT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_LEFT_B, IOT_GPIO_VALUE0);
    gpio_control(GPIO_RIGHT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_RIGHT_B, IOT_GPIO_VALUE0);
}

void car_backward(void)
{
    gpio_control(GPIO_LEFT_A, IOT_GPIO_VALUE0);
    gpio_control(GPIO_LEFT_B, IOT_GPIO_VALUE1);
    gpio_control(GPIO_RIGHT_A, IOT_GPIO_VALUE0);
    gpio_control(GPIO_RIGHT_B, IOT_GPIO_VALUE1);
}

void car_left(void)
{
    gpio_control(GPIO_LEFT_A, IOT_GPIO_VALUE0);
    gpio_control(GPIO_LEFT_B, IOT_GPIO_VALUE0);
    gpio_control(GPIO_RIGHT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_RIGHT_B, IOT_GPIO_VALUE0);
}

void car_right(void)
{
    gpio_control(GPIO_LEFT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_LEFT_B, IOT_GPIO_VALUE0);
    gpio_control(GPIO_RIGHT_A, IOT_GPIO_VALUE0);
    gpio_control(GPIO_RIGHT_B, IOT_GPIO_VALUE0);
}

void car_stop(void)
{
    gpio_control(GPIO_LEFT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_LEFT_B, IOT_GPIO_VALUE1);
    gpio_control(GPIO_RIGHT_A, IOT_GPIO_VALUE1);
    gpio_control(GPIO_RIGHT_B, IOT_GPIO_VALUE1);
}
