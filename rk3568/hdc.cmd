@echo off
rem hdc.cmd -- call hdc bundled with DevEco SDK (no PATH setup needed)
rem usage:
rem   hdc.cmd list targets
rem   hdc.cmd shell param get const.ohos.apiversion
rem   hdc.cmd file send build\device\rk3568_bridge /data/local/tmp/rk3568_bridge
"C:\Program Files\Huawei\DevEco Studio\sdk\default\openharmony\toolchains\hdc.exe" %*
