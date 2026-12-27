// 合并版：遥测（UDP 8888 FrameMsg）+ TCP 5678 车控 + L9110S 电机驱动
//
// TCP 协议（与 RK3568 App Index.ets 一致，单字符命令）：
//   '0' 前进  '1' 后退  '2' 左转  '3' 右转  '4' 停止  'q'/'Q' 立即采样
// 安全逻辑：
//   开机即停车；TCP 断开/recv 出错立即停车；2 秒未收到任何命令自动停车
//   （AI 接管心跳 500ms，手动按键每次点击都会重置该计时）。
// 引脚：
//   I2C0: SDA=GPIO13(TX), SCL=GPIO14(RX)  -> OLED 0x3C, AHT20 0x38, BMP280 0x76/0x77
//   HC-SR04: Trig=GPIO7(MISO), Echo=GPIO8(MOSI)
//   SG90 舵机: GPIO2(PWM/D2)
//   左循迹=GPIO11(A11), 右循迹=GPIO12(A12)
//   电机 L9110S: 左轮 GPIO0/1(D0/D1), 右轮 GPIO9/10(A9/D10) —— 见 robot.c
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"

#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"
#include "iot_i2c.h"
#include "ssd1306.h"

#include "wifi_connecter.h"
#include "net_params.h"
#include "aht20.h"
#include "bmp280.h"
#include "robot.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#define I2C_ID        0
#define I2C_BAUDRATE  (400 * 1000) // 400kHz：缩短 OLED 全屏刷新的 busy 时间
#define GPIO13        13
#define GPIO14        14
#define FUNC_SDA      6
#define FUNC_SCL      6

#define GPIO_SERVO    2
#define GPIO_TRIG     7
#define GPIO_ECHO     8
#define GPIO_IR_L     11
#define GPIO_IR_R     12

#define TCP_RECV_BUF    64
#define CMD_TIMEOUT_S   2   // TCP 无命令自动停车秒数

// 由 TCP 任务写入、遥测任务读取的轻量共享标志
static volatile int g_wifi_ready = 0;      // Wi-Fi 已连上
static volatile int g_sample_request = 0;  // 收到 'q'，请求立即采样
static volatile int g_motor_state = 0;     // 0=停止 1=运动中（用于无命令超时停车）

static void fmt_f1(char *buf, int size, float value)
{
    const char *sign = "";
    if (value < 0.0f) {
        sign = "-";
        value = -value;
    }
    long scaled = (long)(value * 10.0f + 0.5f);
    snprintf(buf, size, "%s%ld.%ld", sign, scaled / 10, scaled % 10);
}

static void i2c_probe_known(void)
{
    unsigned char addrs[] = {0x38, 0x3C};
    const char *names[] = {"AHT20", "OLED "};
    for (int i = 0; i < 2; i++) {
        unsigned char addr8 = (unsigned char)(addrs[i] << 1);
        unsigned char buf = 0;
        unsigned int ret = IoTI2cRead(I2C_ID, addr8, &buf, 1);
        printf("[I2C] %s (0x%02X): %s\r\n", names[i], addrs[i],
            (ret == 0) ? "ACK" : "no-ack");
    }
}

static void i2c_init(void)
{
    hi_io_set_func(GPIO13, FUNC_SDA);
    hi_io_set_func(GPIO14, FUNC_SCL);
    unsigned int ret = IoTI2cInit(I2C_ID, I2C_BAUDRATE);
    if (ret != 0) {
        printf("[I2C] init failed: 0x%x\r\n", ret);
        return;
    }
    usleep(20 * 1000);
    printf("[I2C] init ok (id=%d, %dHz)\r\n", I2C_ID, I2C_BAUDRATE);
}

static void oled_init(void)
{
    ssd1306_Init();
    ssd1306_Fill(Black);
    printf("[OLED] init ok\r\n");
}

static void oled_show(const char *l1, const char *l2, const char *l3)
{
    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_DrawString(l1, Font_11x18, White);
    ssd1306_SetCursor(0, 22);
    ssd1306_DrawString(l2, Font_7x10, White);
    ssd1306_SetCursor(0, 38);
    ssd1306_DrawString(l3, Font_7x10, White);
    ssd1306_UpdateScreen();
}

/* ---------------- 舵机（软件 PWM，需持续发脉冲保持） ---------------- */
static void servo_pulse(unsigned int high_us)
{
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE1);
    hi_udelay(high_us);
    IoTGpioSetOutputVal(GPIO_SERVO, IOT_GPIO_VALUE0);
    hi_udelay(20000 - high_us);
}

/* 舵机角度映射（满行程 0.5~2.5ms 对应 0~180）：
 * 实物转向与地图约定相反，命令取 180-deg 镜像，
 * 使日志/地图角度 0=小车左、90=正前、180=小车右。 */
static void servo_hold(int deg, int hold_ms)
{
    int cmd_deg = 180 - deg;
    if (cmd_deg < 0) cmd_deg = 0;
    if (cmd_deg > 180) cmd_deg = 180;
    unsigned int us = (unsigned int)(500 + cmd_deg * 2000 / 180);
    unsigned long t0 = (unsigned long)hi_get_us();
    unsigned long dur = (unsigned long)hold_ms * 1000UL;

    while ((unsigned long)hi_get_us() - t0 < dur) {
        servo_pulse(us);
    }
}

/* ---------------- HC-SR04 超声波，返回 cm；-1 表示无回波/超时 ---------------- */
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

static void extra_io_init(void)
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

    IoTGpioInit(GPIO_IR_L);
    IoTGpioInit(GPIO_IR_R);
    hi_io_set_func(GPIO_IR_L, HI_IO_FUNC_GPIO_11_GPIO);
    hi_io_set_func(GPIO_IR_R, HI_IO_FUNC_GPIO_12_GPIO);
    IoTGpioSetDir(GPIO_IR_L, IOT_GPIO_DIR_IN);
    IoTGpioSetDir(GPIO_IR_R, IOT_GPIO_DIR_IN);
    hi_io_set_pull(GPIO_IR_L, HI_IO_PULL_UP);
    hi_io_set_pull(GPIO_IR_R, HI_IO_PULL_UP);
}

static void read_sensors(int aht_ok, int bmp_ok,
                         float *temp, float *humi, float *press)
{
    *temp = -999.0f;
    *humi = -999.0f;
    *press = -999.0f;
    if (aht_ok && aht20_read(temp, humi) != 0) {
        *temp = -999.0f;
        *humi = -999.0f;
    }
    float t2 = -999.0f;
    if (bmp_ok && bmp280_read(&t2, press) != 0) {
        *press = -999.0f;
    }
}

static void send_udp(int fd, unsigned int seq,
                     const char *tbuf, const char *hbuf, const char *pbuf,
                     const char *dbuf, int ir_l, int ir_r, int angle, int flag)
{
    // 字段与 RK3568 端 FrameMsg 对齐（v/dev/seq/ts/airT/airH/surfT/lux/flag），
    // 额外附带地图字段 dist/ir_l/ir_r/servo_deg 与小车自己的 press。
    char msg[288] = {0};
    unsigned long ts_ms = (unsigned long)(hi_get_us() / 1000UL);
    snprintf(msg, sizeof(msg),
        "{\"v\":1,\"dev\":\"hi3861\",\"seq\":%u,\"ts\":%lu,"
        "\"airT\":%s,\"airH\":%s,\"surfT\":-999.0,\"lux\":-1,\"flag\":%d,"
        "\"press\":%s,\"dist\":%s,\"ir_l\":%d,\"ir_r\":%d,\"servo_deg\":%d}",
        seq, ts_ms, tbuf, hbuf, flag, pbuf, dbuf, ir_l, ir_r, angle);

    struct sockaddr_in target = {0};
    target.sin_family = AF_INET;
    target.sin_port = htons(PARAM_UDP_PORT);
    target.sin_addr.s_addr = inet_addr(PARAM_UDP_TARGET);

    int ret = sendto(fd, msg, strlen(msg), 0,
        (struct sockaddr *)&target, sizeof(target));
    if (ret < 0) {
        printf("[UDP] sendto failed, errno=%d\r\n", errno);
    } else {
        printf("[UDP] sent: %s\r\n", msg);
    }
}

/* ---------------- TCP 5678 车控（协议与 App 完全一致） ---------------- */
static void handle_cmd(char c)
{
    switch (c) {
        case '0':
            car_forward();
            g_motor_state = 1;
            printf("[CMD] '0' -> FORWARD\r\n");
            break;
        case '1':
            car_backward();
            g_motor_state = 1;
            printf("[CMD] '1' -> BACKWARD\r\n");
            break;
        case '2':
            car_left();
            g_motor_state = 1;
            printf("[CMD] '2' -> LEFT\r\n");
            break;
        case '3':
            car_right();
            g_motor_state = 1;
            printf("[CMD] '3' -> RIGHT\r\n");
            break;
        case '4':
            car_stop();
            g_motor_state = 0;
            printf("[CMD] '4' -> STOP\r\n");
            break;
        case 'q':
        case 'Q':
            g_sample_request = 1;
            printf("[CMD] 'q' -> sample now\r\n");
            break;
        default:
            printf("[CMD] unknown '%c'\r\n", c);
            break;
    }
}

static void handle_client(int connfd)
{
    char buf[TCP_RECV_BUF];

    while (1) {
        fd_set rset;
        struct timeval tv = {CMD_TIMEOUT_S, 0};
        FD_ZERO(&rset);
        FD_SET(connfd, &rset);

        int ret = select(connfd + 1, &rset, NULL, NULL, &tv);
        if (ret == 0) {
            // 2 秒没有任何命令：AI 心跳是 500ms，正常驾驶不该有这么长的空窗
            if (g_motor_state != 0) {
                car_stop();
                g_motor_state = 0;
                printf("[TCP] %ds no command, auto stop\r\n", CMD_TIMEOUT_S);
            }
            continue;
        }
        if (ret < 0) {
            printf("[TCP] select error, errno=%d, stop car\r\n", errno);
            car_stop();
            break;
        }

        memset(buf, 0, sizeof(buf));
        ssize_t recvLen = recv(connfd, buf, sizeof(buf) - 1, 0);
        if (recvLen <= 0) {
            printf("[TCP] client disconnected (%d), stop car\r\n", (int)recvLen);
            car_stop();
            break;
        }

        buf[recvLen] = '\0';
        printf("[TCP] recv: %s\r\n", buf);
        for (ssize_t i = 0; i < recvLen; i++) {
            if (buf[i] != '\r' && buf[i] != '\n') {
                handle_cmd(buf[i]);
            }
        }
    }
    close(connfd);
}

static void tcp_server_task(void)
{
    // 等 Wi-Fi 连上再开监听
    while (!g_wifi_ready) {
        osDelay(10);
    }

    int serverfd = socket(AF_INET, SOCK_STREAM, 0);
    if (serverfd < 0) {
        printf("[TCP] socket failed, errno=%d\r\n", errno);
        return;
    }

    struct sockaddr_in serverAddr = {0};
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_port = htons(PARAM_TCP_PORT);
    serverAddr.sin_addr.s_addr = htonl(INADDR_ANY);

    int opt = 1;
    setsockopt(serverfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    if (bind(serverfd, (struct sockaddr *)&serverAddr, sizeof(serverAddr)) < 0) {
        printf("[TCP] bind failed, errno=%d\r\n", errno);
        close(serverfd);
        return;
    }
    if (listen(serverfd, 1) < 0) {
        printf("[TCP] listen failed, errno=%d\r\n", errno);
        close(serverfd);
        return;
    }
    printf("[TCP] server listening on port %d\r\n", PARAM_TCP_PORT);

    while (1) {
        struct sockaddr_in clientAddr = {0};
        socklen_t clientAddrLen = sizeof(clientAddr);
        int connfd = accept(serverfd, (struct sockaddr *)&clientAddr, &clientAddrLen);
        if (connfd < 0) {
            printf("[TCP] accept failed, errno=%d\r\n", errno);
            osDelay(100);
            continue;
        }
        printf("[TCP] client connected: %s:%d\r\n",
            inet_ntoa(clientAddr.sin_addr), ntohs(clientAddr.sin_port));
        handle_client(connfd);
        printf("[TCP] session ended, back to accept\r\n");
    }
}

/* ---------------- 遥测主循环（UDP 8888 + 传感器 + 舵机扫描） ---------------- */
static const int g_angles[] = {0, 30, 60, 90, 120, 150, 180, 150, 120, 90, 60, 30};

static void car_ctrl_task(void)
{
    printf("[APP] car_ctrl_demo start (telemetry UDP + TCP motor control)\r\n");

    car_stop(); // 上电安全：轮子先停

    i2c_init();
    i2c_probe_known();
    oled_init();
    extra_io_init();

    oled_show("Car Ctrl", "Init...", "");
    int aht_ok = (aht20_init() == 0);
    int bmp_ok = (bmp280_init() == 0);
    printf("[APP] AHT20 init=%s, BMP280 init=%s\r\n",
           aht_ok ? "ok" : "FAIL", bmp_ok ? "ok" : "FAIL");

    servo_hold(90, 400);

    WifiDeviceConfig apConfig = {0};
    strcpy_s(apConfig.ssid, sizeof(apConfig.ssid), PARAM_HOTSPOT_SSID);
    strcpy_s(apConfig.preSharedKey, sizeof(apConfig.preSharedKey), PARAM_HOTSPOT_PSK);
    apConfig.securityType = PARAM_HOTSPOT_TYPE;

    printf("[APP] connect ssid=%s\r\n", PARAM_HOTSPOT_SSID);
    int netId = ConnectToHotspot(&apConfig);
    int fd = -1;

    if (netId < 0) {
        printf("[APP] wifi connect failed, serial-only mode\r\n");
        oled_show("No WiFi", "Serial only", "");
    } else {
        printf("[APP] wifi connected, netId=%d\r\n", netId);
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) {
            printf("[APP] udp socket failed, errno=%d\r\n", errno);
        } else {
            printf("[APP] udp ready, target=%s:%d\r\n", PARAM_UDP_TARGET, PARAM_UDP_PORT);
        }
        g_wifi_ready = 1; // TCP 任务开始监听 5678
    }

    unsigned int seq = 0;
    int idx = 0;
    int frame = 0;
    const int n_angles = (int)(sizeof(g_angles) / sizeof(g_angles[0]));

    while (1) {
        seq++;
        frame++;
        int angle = g_angles[idx];
        idx = (idx + 1) % n_angles;

        // 'q' 请求立即采样时跳过舵机保持等待，尽快出帧
        if (g_sample_request) {
            g_sample_request = 0;
        } else {
            servo_hold(angle, 350);
        }

        float temp, humi, press;
        read_sensors(aht_ok, bmp_ok, &temp, &humi, &press);

        float cm = ultrasonic_cm();
        IotGpioValue l = IOT_GPIO_VALUE1, r = IOT_GPIO_VALUE1;
        IoTGpioGetInputVal(GPIO_IR_L, &l);
        IoTGpioGetInputVal(GPIO_IR_R, &r);

        char tbuf[16], hbuf[16], pbuf[16], dbuf[16];
        fmt_f1(tbuf, sizeof(tbuf), temp);
        fmt_f1(hbuf, sizeof(hbuf), humi);
        fmt_f1(pbuf, sizeof(pbuf), press);
        if (cm < 0.0f) {
            snprintf(dbuf, sizeof(dbuf), "-1.0");
        } else {
            fmt_f1(dbuf, sizeof(dbuf), cm);
        }

        printf("[SAMPLE] seq=%u angle=%d T=%s H=%s dist=%s IR_L=%d IR_R=%d\r\n",
               seq, angle, tbuf, hbuf, dbuf, (int)l, (int)r);

        int flag = (temp > -100.0f && humi >= 0.0f) ? 1 : 0;
        if (fd >= 0) {
            send_udp(fd, seq, tbuf, hbuf, pbuf, dbuf, (int)l, (int)r, angle, flag);
        }

        // OLED 降频刷新，缩短每帧 busy 时间、提高遥测频率
        if ((frame % 4) == 0) {
            char l2[24], l3[24];
            snprintf(l2, sizeof(l2), "T:%s H:%s", tbuf, hbuf);
            snprintf(l3, sizeof(l3), "D:%s A:%d IR%d%d", dbuf, angle, (int)l, (int)r);
            oled_show("Car Ctrl", l2, l3);
        }

        osDelay(1); // 让出 CPU 喂狗（忙等循环必须让出，否则看门狗复位）
    }
}

static void car_ctrl_entry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "car_ctrl";
    attr.stack_size = 12288;
    attr.priority = osPriorityNormal;
    if (osThreadNew((osThreadFunc_t)car_ctrl_task, NULL, &attr) == NULL) {
        printf("[APP] create car_ctrl task failed\r\n");
    }

    attr.name = "tcp_srv";
    attr.stack_size = 8192;
    if (osThreadNew((osThreadFunc_t)tcp_server_task, NULL, &attr) == NULL) {
        printf("[APP] create tcp task failed\r\n");
    }
}

SYS_RUN(car_ctrl_entry);
