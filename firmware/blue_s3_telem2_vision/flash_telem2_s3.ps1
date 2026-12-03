param(
    [Parameter(Mandatory=$true)]
    [string]$Port
)
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run
$bootApp0 = Get-ChildItem "$env:USERPROFILE\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin" | Select-Object -ExpandProperty FullName -First 1
$buildDir = Join-Path $PSScriptRoot ".pio\build\xiao_esp32s3_sense"
& "C:\Espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe" -m esptool --chip esp32s3 --port $Port --baud 460800 --before usb_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 8MB 0x0 "$buildDir\bootloader.bin" 0x8000 "$buildDir\partitions.bin" 0xe000 "$bootApp0" 0x10000 "$buildDir\firmware.bin"
