# Pocket Flight Sim

Pocket flight simulator for **Seeed Studio XIAO ESP32-S3 Plus** (1.47" touch IPS display) — ported from `lewtheegg/voxel-flight` with native `320×172` widescreen graphics, gyro steering, two throttle switches, a high-poly `F-22`, desert biome, dynamic pitch camera, and an interactive plane & map selector.

| | | |
|:-:|:-:|:-:|
| ![Flying into the skyscraper city](media/city.gif) | ![Carving through the red canyon](media/canyon.gif) | ![Soaring over green hills and clouds](media/mountains.gif) |
| Flying into the city | Carving through the canyon | Over hills and clouds |
| ![City skyline with F-22](media/city-night.gif) | ![Selecting the F-22 stealth fighter](media/plane-f22.gif) | ![Selecting the Racer](media/plane-racer.gif) |
| City skyline swoop | Choosing the F-22 | Choosing the Racer |
| ![Map thumbnail selector](media/map-select.gif) | ![Quick Menu UI](media/quick-menu.gif) | ![Low pass over green valleys](media/hills.gif) |
| Map thumbnail selector | In-flight Quick Menu | Low pass over valleys |

## Web Flasher
Flash straight from your browser (Chrome or Edge) via USB:  
**https://gokuxmaker.github.io/pocket-flight-sim/**

Direct merged firmware binary: [`firmware/pocket-flight-sim.bin`](firmware/pocket-flight-sim.bin) (flash offset `0x0`).

## Build
```bash
pio run
pio run -t upload
```
