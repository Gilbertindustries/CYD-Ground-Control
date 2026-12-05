$ErrorActionPreference = 'Stop'

$et   = 'C:\Users\Riley\.platformio\packages\tool-esptool\esptool.exe'
$port = 'COM6'
$bin  = 'C:\Users\Riley\OneDrive\Desktop\mavcyd\firmware-heltec-ht62-esp32c3-sx1262-2.7.26.bin'

# 1. Flash patched Meshtastic to ota_0 (0x070000)
& $et --port $port --baud 921600 write-flash 0x070000 "$bin"

# 2. Clear otadata (0xE000) so the launcher boots first on next reset
& $et --port $port erase-region 0xE000 0x2000
