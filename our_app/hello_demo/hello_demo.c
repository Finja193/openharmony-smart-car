#include <stdio.h>
#include "ohos_init.h"
#include "cmsis_os2.h"
#include "unistd.h"

static void HelloTask(void)
{
    while (1) {
        printf("hello, our car\r\n");
        sleep(1);
    }
}

static void HelloDemoEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "hello_demo";
    attr.stack_size = 4096;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)HelloTask, NULL, &attr) == NULL) {
        printf("create hello task failed\r\n");
    }
}

SYS_RUN(HelloDemoEntry);
