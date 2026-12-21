# Hi3861 hello_demo 编译结果

## 状态

编译成功。

## 固件文件

源码树内文件：

/home/allen/oh/code-v1.1.5-LTS/OpenHarmony/out/hispark_pegasus/wifiiot_hispark_pegasus/Hi3861_wifiiot_app_allinone.bin

已复制到 Windows：

Z:\OpenHarmony\firmware\Hi3861_wifiiot_app_allinone_hello.bin

大小：996900 字节
SHA-256：D82B093066A5BA26A44B51D82939D6DA9F789167BF74AC5C81CA52A2E0A581A9

## 程序作用

小车上电后，每秒通过串口打印：

hello, our car

不会控制电机，不会连 Wi-Fi。

## 源码位置

Windows 侧源码目录：

Z:\OpenHarmony\our_app\hello_demo

WSL 内已复制到：

/home/allen/oh/code-v1.1.5-LTS/OpenHarmony/applications/sample/wifi-iot/app/hello_demo

## 构建环境

WSL：Ubuntu-24.04
Python：3.8.19
gn：1000
ninja：1.11.1
scons：4.5.2
RISC-V 工具链：~/gcc_riscv32/gcc_riscv32/bin

## 烧录提醒

1. 先关闭 MobaXterm 的 COM3 串口连接。
2. 打开 HiBurn。
3. 选择 COM3。
4. 波特率可先试 921600。
5. 选择上面的 .bin 文件。
6. 按板子复位键。
7. 烧录后关闭 HiBurn。
8. 再用 MobaXterm 打开 COM3，波特率 115200。
9. 复位后应看到 hello, our car。
