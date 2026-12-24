# build_device.ps1 -- 在 Windows 上用 OHOS SDK clang 交叉编译 RK3568 可执行程序
#
# 用法：  pwsh -File build_device.ps1
# 输出：  build\device\rk3568_bridge_armv7
#
# 说明：
#   - 设备用户态是 32 位 ARM（aarch64 内核 + arm 用户态），所以必须用 armv7a。
#   - 设备上只有 /lib/libc++.so（没有 libc++_shared.so），因此静态链接 libc++。
#   - 设备 libc 缺少 __fd_chk，源码里已用 poll() 替代 select()。

$ErrorActionPreference = 'Stop'
$proj = Split-Path -Parent $MyInvocation.MyCommand.Path
$sdk  = 'C:\Program Files\Huawei\DevEco Studio\sdk\default\openharmony\native'

$clang   = Join-Path $sdk 'llvm\bin\clang++.exe'
$sysroot = Join-Path $sdk 'sysroot'
$outDir  = Join-Path $proj 'build\device'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$srcs = @(
    'src\main.cpp', 'src\frame.cpp', 'src\queue.cpp', 'src\grid.cpp',
    'src\predict.cpp', 'src\glb.cpp', 'src\udp_rx.cpp', 'src\http.cpp',
    'src\webui.cpp', 'src\tui.cpp', 'src\multifield.cpp', 'src\volume.cpp'
) | ForEach-Object { Join-Path $proj $_ }

$out = Join-Path $outDir 'rk3568_bridge_armv7'

& $clang --target=arm-linux-ohos --sysroot="$sysroot" -march=armv7a `
         -std=c++17 -O2 -static-libstdc++ -I (Join-Path $proj 'src') `
         $srcs -o $out
if ($LASTEXITCODE -ne 0) { throw "编译失败" }

if (Test-Path $out) {
    Write-Host ("OK: {0} ({1:N0} bytes)" -f $out, (Get-Item $out).Length)
} else {
    throw "未生成产物"
}
