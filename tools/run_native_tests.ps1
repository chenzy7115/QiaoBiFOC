[CmdletBinding()]
param(
    [switch]$Install
)

$ErrorActionPreference = "Stop"

function Find-Gpp {
    $command = Get-Command g++.exe -ErrorAction SilentlyContinue
    if ($command) {
        return $command.Source
    }

    $knownPath = "C:\msys64\ucrt64\bin\g++.exe"
    if (Test-Path $knownPath) {
        $env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"
        return $knownPath
    }

    return $null
}

$compiler = Find-Gpp

if (-not $compiler -and $Install) {
    $winget = Get-Command winget.exe -ErrorAction SilentlyContinue
    if (-not $winget) {
        throw "winget was not found. Install MSYS2 MinGW-w64 manually or add g++ to PATH."
    }

    Write-Host "Installing MSYS2 and MinGW-w64 GCC..."
    & $winget.Source install --id MSYS2.MSYS2 -e --accept-package-agreements --accept-source-agreements
    if ($LASTEXITCODE -ne 0) {
        throw "MSYS2 installation failed."
    }

    $bash = "C:\msys64\usr\bin\bash.exe"
    if (-not (Test-Path $bash)) {
        throw "MSYS2 was installed but C:\msys64\usr\bin\bash.exe was not found."
    }

    Write-Host "Updating MSYS2 packages..."
    & $bash -lc "pacman -Syu --noconfirm"
    if ($LASTEXITCODE -ne 0) {
        throw "MSYS2 update failed. Close any open MSYS2 terminals and rerun this script with -Install."
    }

    Write-Host "Installing MinGW-w64 GCC..."
    & $bash -lc "pacman -S --needed --noconfirm mingw-w64-ucrt-x86_64-gcc"
    if ($LASTEXITCODE -ne 0) {
        throw "MinGW-w64 GCC installation failed."
    }

    $compiler = Find-Gpp
}

if (-not $compiler) {
    throw "Native tests require g++. Install MSYS2 MinGW-w64 or run this script with -Install."
}

$pio = Get-Command pio.exe -ErrorAction SilentlyContinue
if ($pio) {
    $pioPath = $pio.Source
} else {
    $pioPath = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe"
    if (-not (Test-Path $pioPath)) {
        throw "PlatformIO Core was not found. Install the PlatformIO IDE extension or PlatformIO Core first."
    }
}

Write-Host "Using compiler: $compiler"
& $compiler --version
Write-Host "Running native unit tests..."

Push-Location (Split-Path $PSScriptRoot -Parent)
$exitCode = 1
try {
    & $pioPath test -e native
    $exitCode = $LASTEXITCODE
} finally {
    Pop-Location
}

exit $exitCode
