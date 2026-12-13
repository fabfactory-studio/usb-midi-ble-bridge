# Builds the firmware and copies the factory image into docs/ for the web installer.
# Usage (from the repo root):   .\scripts\build-release.ps1 [-Version 1.0.1]
param([string]$Version = "")

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot

# Short core dir avoids Windows MAX_PATH problems with the ESP32 toolchain
if (-not $env:PLATFORMIO_CORE_DIR) { $env:PLATFORMIO_CORE_DIR = "C:\pio" }

Push-Location "$root\firmware"
try {
    # PlatformIO writes progress to stderr; don't let PowerShell 5.1 treat that as an error
    $ErrorActionPreference = "Continue"
    python -m platformio run
    $code = $LASTEXITCODE
    $ErrorActionPreference = "Stop"
    if ($code -ne 0) { throw "Build failed" }
} finally { Pop-Location }

Copy-Item "$root\firmware\.pio\build\tdisplay-s3\firmware.factory.bin" "$root\docs\firmware.factory.bin" -Force

if ($Version) {
    $manifest = "$root\docs\manifest.json"
    (Get-Content $manifest -Raw) -replace '"version":\s*"[^"]*"', "`"version`": `"$Version`"" |
        Set-Content $manifest -Encoding utf8
}
Write-Host "Done: docs/firmware.factory.bin updated. Commit and push to publish."
