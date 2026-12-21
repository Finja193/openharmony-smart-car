#!/bin/bash
set -e
cd /home/allen/oh/code-v1.1.5-LTS/OpenHarmony
export PATH=/home/allen/gcc_riscv32/gcc_riscv32/bin:/home/allen/oh/venv38/bin:$PATH
python3 build.py -p wifiiot_hispark_pegasus@hisilicon -c gcc > /tmp/build.log 2>&1
tail -60 /tmp/build.log
