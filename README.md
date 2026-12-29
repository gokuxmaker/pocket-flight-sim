# Pocket Flight Sim

Pocket flight simulator firmware and web flasher for XIAO ESP32-S3 Plus (1.47" display).

## Web Flasher
Open the GitHub Pages site in Chrome or Edge, connect your device via USB, and click **Flash**.

Direct merged firmware binary: `docs/firmware/pocket-flight-sim.bin` (flash offset `0x0`).

## Build
```bash
pio run
pio run -t upload
```
