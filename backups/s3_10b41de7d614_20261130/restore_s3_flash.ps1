param(
    [Parameter(Mandatory=$true)]
    [string]$Port,
    [switch]$Full8MB
)
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot
$py = "C:\Espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"

if ($Full8MB) {
    Write-Host "[RESTORE] Writing full 8MB flash image to $Port ..."
    & $py -m esptool --chip esp32s3 --port $Port --baud 460800 --before usb_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 8MB 0x0 "$here\full_flash_8MB.bin"
} else {
    Write-Host "[RESTORE] Writing bootloader + partition table + phy_init + pipe_bench (v3-59-g905c0b8) to $Port ..."
    Write-Host "          (Skipping NVS at 0x9000 so target chip's own MAC/RF calibration is preserved; use -Full8MB to clone NVS too)"
    & $py -m esptool --chip esp32s3 --port $Port --baud 460800 --before usb_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 8MB `
        0x0000  "$here\bootloader_0x0000.bin" `
        0x8000  "$here\partition_table_0x8000.bin" `
        0xf000  "$here\phy_init_0xf000.bin" `
        0x10000 "$here\pipe_bench_v3-59-g905c0b8_app.bin"
}
