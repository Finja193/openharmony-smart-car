#!/system/bin/sh
# RK3568 侧一键启动：起服务 + 打开板子自带浏览器
#
# 用法：
#   sh /data/local/tmp/start.sh          # 正常监听 UDP 8888（连小车用）
#   sh /data/local/tmp/start.sh --sim    # 模拟数据（没有小车时演示用）

cd /data/local/tmp || exit 1

pkill -f rk3568_bridge 2>/dev/null
sleep 1

if [ "$1" = "--sim" ]; then
    nohup ./rk3568_bridge --sim --sim-seconds 3600 --grid 5 \
        --http 8080 --out /data/local/tmp/grid.glb --csv /data/local/tmp/frames.csv \
        > /data/local/tmp/run.log 2>&1 &
else
    nohup ./rk3568_bridge --port 8888 --grid 5 --http 8080 --seconds 0 \
        --out /data/local/tmp/grid.glb --csv /data/local/tmp/frames.csv \
        > /data/local/tmp/run.log 2>&1 &
fi

sleep 1

# 打开板子上的浏览器（KaihongOS 自带 com.kaihong.browser）
/system/bin/aa start -a MainAbility -b com.kaihong.browser -m entry \
    -U "http://127.0.0.1:8080/" 2>&1

echo "已启动。日志：/data/local/tmp/run.log"
