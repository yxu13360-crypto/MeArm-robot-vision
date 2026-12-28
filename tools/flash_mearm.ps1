param(
    [string]$Port = ""
)

$ErrorActionPreference = "Stop"
$project = Split-Path -Parent $PSScriptRoot
$sketch = Join-Path $project "firmware\mearm_serial"
$libraries = Join-Path $env:LOCALAPPDATA "Arduino15\libraries"
$buildPath = Join-Path $project ".arduino-build"

# Prefer arduino-cli on PATH; otherwise use the CLI bundled with Arduino IDE.
$cliCommand = Get-Command arduino-cli -ErrorAction SilentlyContinue
$cli = if ($cliCommand) { $cliCommand.Source } else { "" }
if (-not $cli) {
    $ideCli = Join-Path $env:LOCALAPPDATA "Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
    if (Test-Path -LiteralPath $ideCli) {
        $cli = $ideCli
    }
}

if (-not $cli -or -not (Test-Path -LiteralPath $cli)) {
    Write-Host "Arduino CLI not found. Install Arduino IDE or arduino-cli, then try again." -ForegroundColor Red
    Write-Host "https://www.arduino.cc/en/software/" -ForegroundColor DarkGray
    exit 1
}

if (Get-Process -Name "Arduino IDE" -ErrorAction SilentlyContinue) {
    Write-Host "WARNING: Arduino IDE is running. Close its Serial Monitor before uploading or running Python." -ForegroundColor Yellow
}

if (-not $Port) {
    $boardList = (& $cli board list 2>&1) -join "`n"
    Write-Host $boardList
    $match = [regex]::Match($boardList, "(COM\d+).*?Arduino Uno", [System.Text.RegularExpressions.RegexOptions]::IgnoreCase)
    if ($match.Success) {
        $Port = $match.Groups[1].Value
    }
    else {
        $match = [regex]::Match($boardList, "(COM\d+)")
        if ($match.Success) {
            $Port = $match.Groups[1].Value
        }
    }
}

if (-not $Port) {
    Write-Host "No Arduino Uno serial port found. Connect the UNO by USB and try again." -ForegroundColor Red
    exit 1
}

Write-Host "Uploading firmware to $Port ..." -ForegroundColor Cyan
$compileArgs = @("compile", "--fqbn", "arduino:avr:uno", "--build-path", $buildPath)
if (Test-Path -LiteralPath $libraries) {
    $compileArgs += @("--libraries", $libraries)
}
$compileArgs += @("--upload", "-p", $Port, $sketch)
& $cli @compileArgs

if ($LASTEXITCODE -ne 0) {
    Write-Host "Upload failed. Make sure the Serial Monitor is closed and the UNO is connected." -ForegroundColor Red
    exit $LASTEXITCODE
}

Write-Host ""
Write-Host "Firmware uploaded to $Port." -ForegroundColor Green
Write-Host "Now, from the project root, run for example:"
Write-Host "  .\.venv\Scripts\python.exe joint_test.py --port $Port --execute --joint c --start 90 --step -10 --steps 1"
