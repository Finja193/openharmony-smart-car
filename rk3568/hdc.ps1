# hdc.ps1 -- 直接调用 DevEco SDK 里的 hdc（无需配置 PATH）
#
# 用法：
#   .\hdc.ps1 list targets
#   .\hdc.ps1 shell param get const.ohos.apiversion
#   .\hdc.ps1 file send build\device\rk3568_bridge /data/local/tmp/rk3568_bridge

$hdc = 'C:\Program Files\Huawei\DevEco Studio\sdk\default\openharmony\toolchains\hdc.exe'
if (-not (Test-Path $hdc)) {
    $cand = Get-ChildItem 'C:\Program Files\Huawei\DevEco Studio' -Recurse -Depth 5 -Filter 'hdc.exe' -ErrorAction SilentlyContinue |
            Select-Object -First 1
    if ($cand) { $hdc = $cand.FullName } else { Write-Error "找不到 hdc.exe"; exit 1 }
}
& $hdc @args
