# get_sdk_4_1.ps1 -- 下载并解压 OpenHarmony 4.1 (API 11) SDK（Windows 版）
#
# 用法：
#   pwsh -File get_sdk_4_1.ps1
#
# 说明：
#   - 设备是 OpenHarmony 4.1.7.5 / API 11（KaihongOS 4.1.2.69）
#   - DevEco Studio 6.0 自带的 SDK 是 API 20，编出来的 HAP 装不上 API 11 设备
#   - 官方 SDK 包：ohos-sdk-windows_linux-public.tar.gz（2.2 GiB）
#   - 下载后用同目录的 .sha256 校验

$ErrorActionPreference = 'Stop'

$base = 'https://repo.huaweicloud.com/harmonyos/os/4.1-Release'
$file = 'ohos-sdk-windows_linux-public.tar.gz'
$url  = "$base/$file"
$shaUrl = "$url.sha256"

$dlDir = Join-Path $env:USERPROFILE 'Downloads'
New-Item -ItemType Directory -Force -Path $dlDir | Out-Null
$tgz = Join-Path $dlDir $file
$shaFile = Join-Path $dlDir "$file.sha256"

# ---------------------------------------------------------------- 1. 下载
if (Test-Path $tgz) {
    Write-Host "已存在：$tgz（$( [math]::Round((Get-Item $tgz).Length/1GB,2) ) GB）"
} else {
    Write-Host "开始下载 $url"
    Write-Host "（2.2 GiB，请耐心等待；支持断点续传）"
    & curl.exe -fL -C - -o $tgz $url
    if ($LASTEXITCODE -ne 0) { throw "下载失败" }
}
if (-not (Test-Path $shaFile)) {
    & curl.exe -fsSL -o $shaFile $shaUrl
}
if (Test-Path $shaFile) {
    $expect = (Get-Content $shaFile -Raw).Trim().Split(' ')[0].ToLower()
    Write-Host "期望 SHA256: $expect"
    Write-Host "计算 SHA256（2.2GB，约需 1 分钟）..."
    $actual = (Get-FileHash $tgz -Algorithm SHA256).Hash.ToLower()
    Write-Host "实际 SHA256: $actual"
    if ($expect -ne $actual) { throw "SHA256 不匹配，文件可能损坏，删除后重下" }
    Write-Host "SHA256 校验通过"
}

# ---------------------------------------------------------------- 2. 解压
$dst = Join-Path $env:USERPROFILE 'ohos-sdk-4.1'
New-Item -ItemType Directory -Force -Path $dst | Out-Null
Write-Host "解压到 $dst ..."
& tar.exe -xzf $tgz -C $dst
if ($LASTEXITCODE -ne 0) { throw "解压失败" }

# ---------------------------------------------------------------- 3. 定位 SDK 根目录
Write-Host "查找含 ets/native/toolchains 的目录 ..."
$pkg = Get-ChildItem $dst -Recurse -Depth 4 -Filter 'oh-uni-package.json' -ErrorAction SilentlyContinue |
       Where-Object { $_.Directory.Name -in @('ets','native') } | Select-Object -First 1
if ($pkg) {
    $sdkRoot = $pkg.Directory.Parent.FullName
    $ver = (Get-Content $pkg.FullName -Raw | ConvertFrom-Json)
    Write-Host "SDK 根目录: $sdkRoot"
    Write-Host "apiVersion: $($ver.apiVersion)  version: $($ver.version)"
    Write-Host ""
    Write-Host "接下来在 DevEco Studio 里："
    Write-Host "  File > Settings > OpenHarmony SDK（或 SDK Manager）> 选择该目录"
    Write-Host "  并在工程 build-profile.json5 中设置 compileSdkVersion / compatibleSdkVersion = 11"
} else {
    Write-Host "未自动识别 SDK 结构，请查看 $dst 下的目录："
    Get-ChildItem $dst -Recurse -Depth 2 -Directory | Select-Object -First 20 | ForEach-Object { "  " + $_.FullName }
}
