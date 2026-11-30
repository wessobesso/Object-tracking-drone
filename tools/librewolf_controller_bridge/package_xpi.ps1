$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ExtDir = Join-Path $ScriptDir "extension"
$DistDir = Join-Path $ScriptDir "dist"
$OutXpi = Join-Path $DistDir "taranis_bridge_dev.xpi"

New-Item -ItemType Directory -Force -Path $DistDir | Out-Null
if (Test-Path $OutXpi) {
    Remove-Item -Force $OutXpi
}

Add-Type -AssemblyName System.IO.Compression.FileSystem
[System.IO.Compression.ZipFile]::CreateFromDirectory($ExtDir, $OutXpi)

Write-Host "Packaged development XPI: $OutXpi"
