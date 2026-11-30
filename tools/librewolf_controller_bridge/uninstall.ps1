param(
    [string]$InstallDir = (Join-Path $env:LOCALAPPDATA "GreenLaserDetection\taranis_bridge")
)

$ErrorActionPreference = "Stop"

$HostName = "com.greenlaserdetection.taranis_bridge"
$RegPath = "HKCU:\Software\Mozilla\NativeMessagingHosts\$HostName"

if (Test-Path $RegPath) {
    Remove-Item -Path $RegPath -Recurse -Force
    Write-Host "Removed registry key: $RegPath"
} else {
    Write-Host "Registry key not present: $RegPath"
}

if (Test-Path $InstallDir) {
    Remove-Item -Path $InstallDir -Recurse -Force
    Write-Host "Removed install directory: $InstallDir"
} else {
    Write-Host "Install directory not present: $InstallDir"
}

Write-Host "Uninstall complete."
