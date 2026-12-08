<#
.SYNOPSIS
  Simple serial port monitor with logging.

.EXAMPLE
  # ESP32-C3 (USB CDC, 115200)
  .\serial-monitor.ps1 -Port COM3 -Baud 115200 -NoReset -Log logs\c3.log

.EXAMPLE
  # old MultyKey / ESP8266 (921600)
  .\serial-monitor.ps1 -Port COM4 -Baud 921600 -Log logs\old.log

.EXAMPLE
  # capture 30 seconds and exit
  .\serial-monitor.ps1 -Port COM3 -Baud 115200 -NoReset -Log logs\c3.log -Seconds 30

.NOTES
  Ctrl+C stops. The port is closed cleanly.
  Do not open the same port in Arduino IDE while this monitor is running.
#>
param(
    [string]$Port = "COM3",
    [int]$Baud = 115200,
    [string]$Log = "serial.log",
    [int]$Seconds = 0,
    [switch]$NoReset
)

$ErrorActionPreference = "Stop"

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud, 'None', 8, 'One')
$sp.ReadTimeout = 200
$sp.WriteTimeout = 200

if ($NoReset) {
    # Do not toggle DTR/RTS: on C3 that can reset into download mode.
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
}

try {
    $sp.Open()
} catch {
    Write-Host "Cannot open $Port ($Baud): $($_.Exception.Message)" -ForegroundColor Red
    Write-Host "Port busy? Close Arduino IDE Serial Monitor or another terminal."
    exit 1
}

Write-Host "Listening on $Port @ $Baud. Log: $Log. Press Ctrl+C to stop." -ForegroundColor Cyan

$logPath = Join-Path (Get-Location) $Log
$logDir = Split-Path -Parent $logPath
if ($logDir -and -not (Test-Path $logDir)) {
    New-Item -ItemType Directory -Force -Path $logDir | Out-Null
}
$deadline = if ($Seconds -gt 0) { (Get-Date).AddSeconds($Seconds) } else { [DateTime]::MaxValue }

try {
    while ((Get-Date) -lt $deadline) {
        $chunk = $sp.ReadExisting()
        if ($chunk) {
            Write-Host -NoNewline $chunk
            [System.IO.File]::AppendAllText($logPath, $chunk)
        }
        Start-Sleep -Milliseconds 40
    }
} finally {
    if ($sp.IsOpen) { $sp.Close() }
    Write-Host "`nPort $Port closed."
}
