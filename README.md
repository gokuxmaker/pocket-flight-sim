# Pocket Flight Sim

Pocket flight simulator for **Seeed Studio XIAO ESP32-S3 Plus** (1.47" touch IPS display) — ported from `lewtheegg/voxel-flight` with native `320×172` widescreen graphics, gyro steering, two throttle switches, a high-poly `F-22`, desert biome, dynamic pitch camera, and an interactive plane & map selector.

| | | |
|:-:|:-:|:-:|
| ![City day](media/city.gif) | ![City night](media/city-night.gif) | ![Canyon sunset](media/canyon.gif) |
| City (day) | City at night under the moon | Sandstone canyon at sunset |
| ![Mountains](media/mountains.gif) | ![Desert](media/desert.gif) | ![Coast](media/coast.gif) |
| Snowy mountains | Desert dunes & oasis | Coastline at sunset |
| ![F-22 select](media/plane-f22.gif) | ![Racer select](media/plane-racer.gif) | ![Cub select](media/plane-cub.gif) |
| Choosing the F-22 | Choosing the Racer | Choosing the Cub |

![Map thumbnail selector](media/map-select.gif)

## Web Flasher
Flash straight from your browser (Chrome or Edge) via USB:  
**https://gokuxmaker.github.io/pocket-flight-sim/**

Direct merged firmware binary: [`firmware/pocket-flight-sim.bin`](firmware/pocket-flight-sim.bin) (flash offset `0x0`).

## Build
```bash
pio run
pio run -t upload
```
