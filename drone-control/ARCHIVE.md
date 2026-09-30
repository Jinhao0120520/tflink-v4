# DroneControl archive

This directory preserves the DroneControl Android and ESP32-S3 work from
`C:\Users\j1080\Desktop\DroneControl`.

Included:

- `app/`: Android application source (build output and local IDE files omitted)
- `esp32s3/`: ESP32-S3 firmware source and managed components (build output omitted)
- `protocol/`: shared protocol documentation
- `releases/`: Android and S3 TCP/Fix2 release artifacts and validation logs
- `S3-TCP-Install-20260924.zip` and `S3-TCP-Fix2-20260924.zip`: original install archives
- root build, flash, and environment setup scripts

The source archive intentionally excludes generated `build/` directories,
Python runtime bundles, and local Gradle/IDE state. The original release ZIPs
remain intact for recovery and reproducibility.
