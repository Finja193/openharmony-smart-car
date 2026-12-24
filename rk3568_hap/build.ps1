# build.ps1 -- 用 API 11 SDK 构建 RK3568 HAP
#
# 用法（在普通 PowerShell 里跑，不要在被沙箱限制的环境跑）：
#   powershell -ExecutionPolicy Bypass -File .\build.ps1
#
# 依赖：
#   - API 11 SDK 解压在 <工作区>\ohos-sdk-4.1（目录里要有 11\ets 等）
#   - hvigor 从华为 npm 源安装 6.20.0（配置在本工程 hvigor\hvigor-config.json5）

$ErrorActionPreference = 'Stop'
$proj = Split-Path -Parent $MyInvocation.MyCommand.Path
$ws   = Split-Path -Parent $proj
$sdk  = Join-Path $ws 'ohos-sdk-4.1'

if (-not (Test-Path (Join-Path $sdk '11\ets'))) {
    throw "找不到 API 11 SDK：$sdk\11\ets"
}

$deveco = 'C:\Program Files\Huawei\DevEco Studio'
$env:OHOS_BASE_SDK_HOME = $sdk
$env:DEVECO_SDK_HOME    = $sdk
$env:HVIGOR_USER_HOME   = Join-Path $ws '.hvigor'
$env:npm_config_cache   = Join-Path $ws '.npm-cache'
$env:npm_config_registry = 'https://repo.harmonyos.com/npm/'
$env:PATH = "$deveco\tools\node;$deveco\tools\hvigor\bin;$env:PATH"

# C++ 渲染库：预编译到 entry\libs\armeabi-v7a\libentry.so，hvigor 会打进 HAP
$nativeSdk = Join-Path $sdk '11\native'
$clang     = Join-Path $nativeSdk 'llvm\bin\clang++.exe'
$libDir    = Join-Path $proj 'entry\libs\armeabi-v7a'
New-Item -ItemType Directory -Force -Path $libDir | Out-Null
$tmp = Join-Path $proj 'build\tmp'
New-Item -ItemType Directory -Force -Path $tmp | Out-Null
$env:TMP  = $tmp
$env:TEMP = $tmp
& $clang --target=arm-linux-ohos --sysroot="$nativeSdk\sysroot" -march=armv7a `
    -std=c++17 -O2 -shared -fPIC -static-libstdc++ `
    -I "$nativeSdk\sysroot\usr\include" -I "$nativeSdk\sysroot\usr\include\napi" `
    (Join-Path $proj 'entry\src\main\cpp\napi_init.cpp') `
    (Join-Path $nativeSdk 'sysroot\usr\lib\arm-linux-ohos\libace_napi.z.so') `
    -o (Join-Path $libDir 'libentry.so')
if ($LASTEXITCODE -ne 0) { throw "native 渲染库编译失败" }

Set-Location $proj
& "$deveco\tools\hvigor\bin\hvigorw.bat" assembleHap --mode module `
    -p product=default -p module=entry@default -p buildMode=debug --no-daemon
if ($LASTEXITCODE -ne 0) { throw "构建失败" }

$hap = Join-Path $proj 'entry\build\default\outputs\default\entry-default-unsigned.hap'
if (Test-Path $hap) {
    Write-Host ("OK: {0} ({1:N0} bytes)" -f $hap, (Get-Item $hap).Length)
} else {
    throw "未生成 HAP"
}
