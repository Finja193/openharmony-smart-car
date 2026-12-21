# 我们自己的第一个 Hi3861 程序

目标：先让小车板子每秒通过串口打印一句：

hello, our car

这一版先不控制电机，也不连 Wi-Fi，保证安全。

## 以后放到 OpenHarmony 源码里的位置

假设 OpenHarmony 源码根目录是：

~/oh/code-v1.1.5-LTS/OpenHarmony

把 `hello_demo` 目录复制到：

applications/sample/wifi-iot/app/hello_demo

然后修改：

applications/sample/wifi-iot/app/BUILD.gn

把 features 里的内容改成：

lite_component("app") {
    features = [
        "hello_demo:hello_demo"
    ]
}

## 编译命令

cd ~/oh/code-v1.1.5-LTS/OpenHarmony
python3 build.py -p wifiiot_hispark_pegasus@hisilicon -c gcc

编译成功后找固件：

find out -name 'Hi3861_wifiiot_app_allinone.bin'

## 烧录

用 HiBurn，选 COM3，波特率 921600。烧录完成后关闭 HiBurn，再用 MobaXterm 打开 COM3，波特率 115200。
