param(
    [string]$EspIp = "192.168.4.1",
    [string]$InstallDir = (Join-Path $env:LOCALAPPDATA "GreenLaserDetection\taranis_bridge"),
    [string]$PythonExe = ""
)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$HostSrc = Join-Path $ScriptDir "host\taranis_bridge_host.py"
$ReqSrc = Join-Path $ScriptDir "host\requirements.txt"
$HostName = "com.greenlaserdetection.taranis_bridge"
$GeckoId = "taranis-bridge@greenlaserdetection.local"
$RegPath = "HKCU:\Software\Mozilla\NativeMessagingHosts\$HostName"

if (-not (Test-Path $HostSrc)) {
    throw "Missing host script: $HostSrc"
}
if (-not (Test-Path $ReqSrc)) {
    throw "Missing requirements file: $ReqSrc"
}

# Validate ESP IPv4 address.
[System.Net.IPAddress]$parsedIp = $null
if (-not [System.Net.IPAddress]::TryParse($EspIp, [ref]$parsedIp) -or $parsedIp.AddressFamily -ne [System.Net.Sockets.AddressFamily]::InterNetwork) {
    throw "EspIp must be a valid IPv4 address (got '$EspIp')."
}

# Resolve Python 3.10-3.15 interpreter (supported by pinned pygame-ce==2.5.8 Windows wheels).
$ResolvedPy = ""
if ($PythonExe) {
    if (-not (Test-Path $PythonExe)) {
        throw "Specified -PythonExe not found: $PythonExe"
    }
    $ResolvedPy = (Resolve-Path $PythonExe).Path
} else {
    $PyCmd = Get-Command python -ErrorAction SilentlyContinue
    if ($PyCmd) {
        $ResolvedPy = $PyCmd.Source
    } else {
        $PyLauncher = Get-Command py -ErrorAction SilentlyContinue
        if ($PyLauncher) {
            $ResolvedPy = (& $PyLauncher.Source -3 -c "import sys; print(sys.executable)").Trim()
        }
    }
}
if (-not $ResolvedPy) {
    throw "Python 3.10-3.15 not found on PATH. Pass -PythonExe <path-to-python.exe>."
}

$PyVerStr = (& $ResolvedPy -c "import sys; print(f'{sys.version_info.major}.{sys.version_info.minor}')").Trim()
$PyParts = $PyVerStr.Split(".")
$PyMajor = [int]$PyParts[0]
$PyMinor = [int]$PyParts[1]
if ($PyMajor -ne 3 -or $PyMinor -lt 10 -or $PyMinor -gt 15) {
    throw "Unsupported Python $PyVerStr at $ResolvedPy. Pinned pygame-ce==2.5.8 provides Windows wheels for Python 3.10-3.15; pass -PythonExe <path> for a supported interpreter."
}

Write-Host "Installing LibreWolf Taranis native helper (per-user, Python $PyVerStr, no admin required)..."
New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null

$VenvDir = Join-Path $InstallDir "venv"
if (-not (Test-Path (Join-Path $VenvDir "Scripts\python.exe"))) {
    Write-Host "Creating per-user Python venv at $VenvDir..."
    & $ResolvedPy -m venv $VenvDir
}

$VenvPy = Join-Path $VenvDir "Scripts\python.exe"
Write-Host "Installing pinned pygame-ce==2.5.8 wheel into venv..."
& $VenvPy -m pip install --disable-pip-version-check --upgrade pip | Out-Null
& $VenvPy -m pip install --disable-pip-version-check --only-binary=:all: -r $ReqSrc

$HostDst = Join-Path $InstallDir "taranis_bridge_host.py"
Copy-Item -Force $HostSrc $HostDst

$LauncherPath = Join-Path $InstallDir "run_taranis_bridge_host.cmd"
$LauncherContent = "@echo off`r`nset GLD_ESP_IP=$EspIp`r`n`"$VenvPy`" -u `"$HostDst`" %*`r`n"
[System.IO.File]::WriteAllText($LauncherPath, $LauncherContent, [System.Text.Encoding]::ASCII)

$ManifestPath = Join-Path $InstallDir "$HostName.json"
$ManifestObj = [ordered]@{
    name               = $HostName
    description        = "GreenLaserDetection local USB FrSky Taranis native helper"
    path               = $LauncherPath
    type               = "stdio"
    allowed_extensions = @($GeckoId)
}
$ManifestJson = $ManifestObj | ConvertTo-Json -Depth 4
[System.IO.File]::WriteAllText($ManifestPath, $ManifestJson, (New-Object System.Text.UTF8Encoding($false)))

Write-Host "Registering per-user Firefox/LibreWolf NativeMessagingHost in HKCU..."
New-Item -Path $RegPath -Force | Out-Null
Set-ItemProperty -Path $RegPath -Name "(default)" -Value $ManifestPath

Write-Host ""
Write-Host "Done! Per-user native helper installed:"
Write-Host "  Host manifest : $ManifestPath"
Write-Host "  Registry key  : $RegPath"
Write-Host "  Target ESP IP : http://$EspIp/api/auto/pilot"
Write-Host ""
Write-Host "Next step: load the extension in LibreWolf (see README.md), then open http://$EspIp/ and click 'Connect Controller'."
