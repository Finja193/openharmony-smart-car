#!/bin/bash
set -e
ROOT=/home/allen/oh/code-v1.1.5-LTS/OpenHarmony
APPDIR=$ROOT/applications/sample/wifi-iot/app

# 清理旧 app
rm -rf "$APPDIR/wifi_status_oled"

# 创建新 app 目录
rm -rf "$APPDIR/wifi_connect_oled"
mkdir -p "$APPDIR/wifi_connect_oled/ssd1306"

# 复制我们自己的代码
cp -a /mnt/z/OpenHarmony/our_app/wifi_connect_oled/. "$APPDIR/wifi_connect_oled/"

# 从样例复制 wifi_connecter（如果 Windows 目录没有）
if [ ! -f "$APPDIR/wifi_connect_oled/wifi_connecter.c" ]; then
  SRC='/mnt/z/OpenHarmony/hispark-pegasus-smart-car-master/DAYU200遥控HiSpark-Pegasus智能小车样例/HiSpark-Pegasus-smart-car(3861)/car_tcp_control'
  cp "$SRC/wifi_connecter.c" "$APPDIR/wifi_connect_oled/"
  cp "$SRC/wifi_connecter.h" "$APPDIR/wifi_connect_oled/"
fi

# 如果 ssd1306 目录为空，从旧目录复制
if [ ! -f "$APPDIR/wifi_connect_oled/ssd1306/ssd1306.c" ]; then
  cp -a /mnt/z/OpenHarmony/our_app/wifi_status_oled/ssd1306/. "$APPDIR/wifi_connect_oled/ssd1306/" 2>/dev/null || true
fi

cat > "$APPDIR/BUILD.gn" <<'GN'
import("//build/lite/config/component/lite_component.gni")

lite_component("app") {
    features = [
        "wifi_connect_oled:wifi_connect_oled",
    ]
}
GN

echo "app dir:"
ls -la "$APPDIR"
cat "$APPDIR/BUILD.gn"
echo "--- wifi_connect_oled ---"
ls -la "$APPDIR/wifi_connect_oled"
