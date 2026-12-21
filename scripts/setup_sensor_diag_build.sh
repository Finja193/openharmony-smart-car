#!/bin/bash
set -e
ROOT=/home/allen/oh/code-v1.1.5-LTS/OpenHarmony
APPDIR=$ROOT/applications/sample/wifi-iot/app

# 清理旧 app 和旧库
rm -rf "$APPDIR/wifi_connect_oled" "$APPDIR/wifi_status_oled" "$APPDIR/hello_demo" "$APPDIR/wifi_scan_demo" "$APPDIR/wifi_udp_demo"
rm -f "$ROOT/device/hisilicon/hispark_pegasus/sdk_liteos/ohos/libs/libwifi_connect_oled.a"
rm -f "$ROOT/device/hisilicon/hispark_pegasus/sdk_liteos/ohos/libs/liboled_ssd1306.a"

# 复制诊断程序
rm -rf "$APPDIR/sensor_diag_demo"
cp -a /mnt/z/OpenHarmony/our_app/sensor_diag_demo "$APPDIR/sensor_diag_demo"

cat > "$APPDIR/BUILD.gn" <<'GN'
import("//build/lite/config/component/lite_component.gni")

lite_component("app") {
    features = [
        "sensor_diag_demo:sensor_diag_demo",
    ]
}
GN

cat "$APPDIR/BUILD.gn"
