# sign.ps1 -- 用 OpenHarmony 默认调试证书签名 HAP，并安装到 RK3568
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File .\sign.ps1
#
# 做了什么：
#   1. 读 SDK 自带的 UnsgnedDebugProfileTemplate.json
#   2. 填入本机 bundleName、设备 UDID、有效期
#   3. hap-sign-tool 签 profile（p7b）
#   4. hap-sign-tool 签 HAP
#   5. hdc install 到板子

$ErrorActionPreference = 'Stop'
$proj = Split-Path -Parent $MyInvocation.MyCommand.Path
$ws   = Split-Path -Parent $proj
$sdk  = Join-Path $ws 'ohos-sdk-4.1\11'
$lib  = Join-Path $sdk 'toolchains\lib'
$sign = Join-Path $proj 'signing'
$deveco = 'C:\Program Files\Huawei\DevEco Studio'
$java = Join-Path $deveco 'jbr\bin\java.exe'
$keytool = Join-Path $deveco 'jbr\bin\keytool.exe'
$hdc  = Join-Path $ws 'rk3568\hdc.cmd'

New-Item -ItemType Directory -Force -Path $sign | Out-Null

# ---- 设备 UDID + bundleName
$udid = (& $hdc shell "bm get -u" 2>&1 | Select-String 'udid of current device' -Context 0,1 |
         ForEach-Object { $_.Context.PostContext } | Select-Object -First 1)
$udid = ("$udid").Trim()
if (-not $udid) { throw "取不到设备 UDID" }
$bundle = 'com.example.rk3568bridge'
Write-Host "UDID: $udid"

# ---- 导出 app 证书链（从 p12）
$appCert = Join-Path $sign 'app-release.cer'
$caCert  = Join-Path $sign 'app-ca.cer'
if (-not (Test-Path $appCert)) {
    & $keytool -exportcert -alias "openharmony application release" -keystore "$lib\OpenHarmony.p12" -storepass 123456 -rfc -file $appCert | Out-Null
}
if (-not (Test-Path $caCert)) {
    & $keytool -exportcert -alias "openharmony application ca" -keystore "$lib\OpenHarmony.p12" -storepass 123456 -rfc -file $caCert | Out-Null
}

# ---- 生成 profile JSON
$tpl = Get-Content "$lib\UnsgnedDebugProfileTemplate.json" -Raw | ConvertFrom-Json
$tpl.'bundle-info'.'bundle-name' = $bundle
$tpl.'validity'.'not-before' = 1700000000
$tpl.'validity'.'not-after'  = 1893456000
$tpl.'debug-info'.'device-ids' = @($udid)
$tpl.'debug-info'.'device-id-type' = 'udid'
$tpl | ConvertTo-Json -Depth 20 | Set-Content "$sign\profile-debug.json" -Encoding UTF8

# development-certificate 是 CA 签过的 app 证书，和 p12 里的私钥配对
$devCert = $tpl.'bundle-info'.'development-certificate'
Set-Content "$sign\app-development.pem" $devCert -Encoding ASCII

# 证书链：app 证书 + CA 证书
(Get-Content "$sign\app-development.pem" -Raw) + (Get-Content $caCert -Raw) |
    Set-Content "$sign\app-cert-chain.pem" -Encoding ASCII

# ---- 签 profile
& $java -jar "$lib\hap-sign-tool.jar" sign-profile `
    -keyAlias "openharmony application profile debug" `
    -signAlg "SHA256withECDSA" -mode "localSign" `
    -profileCertFile "$lib\OpenHarmonyProfileDebug.pem" `
    -inFile "$sign\profile-debug.json" -keystoreFile "$lib\OpenHarmony.p12" `
    -outFile "$sign\profile-debug.p7b" -keyPwd 123456 -keystorePwd 123456
if ($LASTEXITCODE -ne 0) { throw "sign-profile 失败" }

# ---- 签 HAP
$unsigned = Join-Path $proj 'entry\build\default\outputs\default\entry-default-unsigned.hap'
$signed   = Join-Path $sign 'entry-default-signed.hap'
& $java -jar "$lib\hap-sign-tool.jar" sign-app `
    -keyAlias "openharmony application release" `
    -signAlg "SHA256withECDSA" -mode "localSign" `
    -appCertFile "$sign\app-cert-chain.pem" `
    -profileFile "$sign\profile-debug.p7b" -inFile $unsigned `
    -keystoreFile "$lib\OpenHarmony.p12" -outFile $signed `
    -keyPwd 123456 -keystorePwd 123456
if ($LASTEXITCODE -ne 0) { throw "sign-app 失败" }
Write-Host "签名完成: $signed"

# ---- 安装
& $hdc install -r $signed
