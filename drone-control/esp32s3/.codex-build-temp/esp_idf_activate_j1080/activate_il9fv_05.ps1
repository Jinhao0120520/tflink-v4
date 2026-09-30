$Env:IDF_PATH="C:\Espressif\frameworks\esp-idf-v5.5.4"
$Env:ESP_IDF_VERSION="5.5"
$Env:IDF_PYTHON_ENV_PATH="C:\Espressif\python_env\idf5.5_py3.11_env"
$Env:OPENOCD_SCRIPTS="C:\Espressif\tools\openocd-esp32\v0.12.0-esp32-20251215\openocd-esp32\share\openocd\scripts"
$Env:IDF_CCACHE_ENABLE="1"
$Env:ESP_ROM_ELF_DIR="C:\Espressif\tools\esp-rom-elfs\20241011\"
$Env:PATH="C:\Espressif\frameworks\esp-idf-v5.5.4\components\espcoredump;C:\Espressif\frameworks\esp-idf-v5.5.4\components\partition_table;C:\Espressif\frameworks\esp-idf-v5.5.4\components\app_update;C:\Espressif\tools\xtensa-esp-elf-gdb\16.3_20250913\xtensa-esp-elf-gdb\bin;C:\Espressif\tools\riscv32-esp-elf-gdb\16.3_20250913\riscv32-esp-elf-gdb\bin;C:\Espressif\tools\xtensa-esp-elf\esp-14.2.0_20260121\xtensa-esp-elf\bin;C:\Espressif\tools\esp-clang\esp-19.1.2_20250312\esp-clang\bin;C:\Espressif\tools\riscv32-esp-elf\esp-14.2.0_20260121\riscv32-esp-elf\bin;C:\Espressif\tools\esp32ulp-elf\2.38_20240113\esp32ulp-elf\bin;C:\Espressif\tools\cmake\3.30.2\bin;C:\Espressif\tools\openocd-esp32\v0.12.0-esp32-20251215\openocd-esp32\bin;C:\Espressif\tools\ninja\1.12.1\;C:\Espressif\tools\idf-exe\1.0.3\;C:\Espressif\tools\ccache\4.12.1\ccache-4.12.1-windows-x86_64;C:\Espressif\tools\dfu-util\0.11\dfu-util-0.11-win64;C:\Espressif\frameworks\esp-idf-v5.5.4\tools;$Env:PATH"
$Env:IDF_DEACTIVATE_FILE_PATH="C:\Users\j1080\Documents\New project\DroneControl\esp32s3\.codex-build-temp\tmpoi8cn776idf_25928"
$Env:IDF_TOOLS_INSTALL_CMD="C:\Espressif\frameworks\esp-idf-v5.5.4\install.ps1"
$Env:IDF_TOOLS_EXPORT_CMD="C:\Espressif\frameworks\esp-idf-v5.5.4\export.ps1"
function idf.py { &python "$Env:IDF_PATH\tools\idf.py" $args }
function global:esptool.py { &python -m esptool $args }
function global:espefuse.py { &python -m espefuse $args }
function global:espsecure.py { &python -m espsecure $args }
function global:otatool.py { &python "$Env:IDF_PATH\components\app_update\otatool.py" $args }
function global:parttool.py { &python "$Env:IDF_PATH\components\partition_table\parttool.py" $args }
echo "
Done! You can now compile ESP-IDF projects.
Go to the project directory and run:

  idf.py build
"