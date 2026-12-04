# Hardware fit: ESP32 boards and the AMD Ryzen AI Halo

Researched 2026-12-04. Assumption: "AMD halo" means the AMD Ryzen AI Halo mini PC (Ryzen AI Max+ 395, codename Strix Halo, Radeon 8060S graphics). `[inference]` marks a design conclusion drawn from cited facts. `[unverified]` marks a claim with no primary source or no test.

## Summary

- **The ESP32 boards cover the whole radio side.** One board per robot scans. The other boards sit at measured spots and act as beacons that the venue cannot retune `[inference]`.
- **The chip variant decides one feature.** The original ESP32 has no FTM (Fine Timing Measurement, distance from signal travel time). ESP32-S2, S3, C2, C3, C5, C6 and C61 have FTM ([esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst), [FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)). Run `esptool.py chip_id` to read the variant.
- **Own beacons beat venue WiFi.** Bluetooth Low Energy (BLE) beacons at one per 30 m² gave 95% of errors under 2.6 m, against under 8.5 m for the building WiFi in the same office ([Faragher & Harle 2015](https://ieeexplore.ieee.org/document/7103024)).
- **The Halo replaces the NVIDIA GPU for the core plan.** ROCm 10.2.0 lists the Ryzen AI Max+ 395 with Radeon 8060S and supports PyTorch 2.13 to 2.15 on Ubuntu 26.04.1 ([ROCm matrix](https://rocm.docs.amd.com/en/latest/compatibility/compatibility-matrix.html)). hloc selects its device with `torch.cuda.is_available()` ([source](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/extract_features.py)), and ROCm builds of PyTorch answer through that same `torch.cuda` interface ([PyTorch HIP notes](https://pytorch.org/docs/stable/notes/hip.html)).
- **The Halo does not run tools with hand-written CUDA kernels.** MASt3R-SLAM, gsplat and DROID-SLAM compile CUDA code (see note 01). ROCm does not run CUDA kernels without a port `[inference]`. The live-mapping stretch goal therefore still needs an NVIDIA GPU.
- **No ESP32 in the list has a camera.** Each robot still needs a camera that streams frames to the Halo. A phone is the fastest option `[inference]`.

## Concepts

- **ROCm**: AMD's GPU compute stack. PyTorch built for ROCm keeps the device name `cuda`, so most PyTorch programs run unchanged ([PyTorch HIP notes](https://pytorch.org/docs/stable/notes/hip.html)).
- **CUDA kernel**: GPU code written directly for NVIDIA's interface, outside PyTorch. A project that ships `.cu` files needs a port before it runs on ROCm `[inference]`.
- **Unified memory**: the CPU and the graphics chip share one pool of RAM. The Halo review unit has 128 GB, with up to 96 GB assignable to graphics ([TechPowerUp review](https://www.techpowerup.com/review/amd-ryzen-ai-max-395-strix-halo-mini-pc/)) `[secondary source]`.
- **SoftAP**: an ESP32 acting as a WiFi access point. A SoftAP sends beacon frames that any WiFi scan reports with an RSSI (Received Signal Strength Indicator) value.
- **BLE advertising**: a BLE device broadcasts a short packet at a fixed interval. Any BLE scanner reads the sender address and the RSSI.
- **Coexistence**: WiFi and Bluetooth on an ESP32 share one 2.4 GHz radio through time-division multiplexing. When one transmits or receives, the other may pause ([ESP-IDF coexistence](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html)).

## Options

| Role | Hardware | What it gives | Limit | Source |
|---|---|---|---|---|
| WiFi scanner on the walkthrough rig and on each robot | Any ESP32 | `(bssid, rssi, channel)` rows over USB serial | Full 2.4 GHz scan takes about 2.04 s with default settings | [esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst) |
| Fixed WiFi beacon | Any ESP32 as SoftAP on one known channel | A stable access point at a known position and fixed power | Robots must scan that channel; a one-channel scan is faster than a full scan `[inference]` | [ESP-IDF scan types](https://github.com/espressif/esp-idf/blob/master/components/esp_wifi/include/esp_wifi_types_generic.h) |
| Fixed BLE beacon | ESP32, S3, C3, C6 (not S2) | Many RSSI samples per second per beacon `[inference]` | Strong fast fading; average several samples | [Faragher & Harle 2015](https://ieeexplore.ieee.org/document/7103024) |
| FTM ranging anchor | ESP32-S2/S3/C3/C5/C6 only | Distance to each anchor | 40 MHz maximum on S3; one anchor at a time; line of sight and RSSI ≥ −70 dBm advised | [esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst), [FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md) |
| Map building | Halo CPU (16 Zen 5 cores, [TechPowerUp](https://www.techpowerup.com/review/amd-ryzen-ai-max-395-strix-halo-mini-pc/)) | COLMAP poses from the walkthrough | CPU only; COLMAP's GPU path targets CUDA `[unverified]` | [COLMAP install](https://colmap.github.io/install.html) |
| Camera relocalisation | Halo graphics through ROCm PyTorch | hloc pose fix per frame | Speed on Radeon 8060S is unmeasured `[unverified]` | [ROCm matrix](https://rocm.docs.amd.com/en/latest/compatibility/compatibility-matrix.html) |
| Dense map from a feed-forward model | Halo graphics, large memory | VGGT needs 40.63 GB for 200 frames, which fits in 96 GB | Untested on ROCm; much slower than the H100 the paper used `[unverified]` | [VGGT Table 9](https://arxiv.org/html/2503.11651v1) |
| Agent, simulator, filters | Halo | OpenClaw gateway, MuJoCo, one particle filter per robot, optional local language model | None found | [TechPowerUp review](https://www.techpowerup.com/review/amd-ryzen-ai-max-395-strix-halo-mini-pc/) |

## Details

### ESP32 as scanner

The robot ESP32 prints scan rows over USB serial, or sends them over WiFi to the Halo. The same firmware runs on the walkthrough rig. WiFi scanning and BLE scanning on one chip compete for the single radio ([coexistence](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/coexist.html)). Use one board for WiFi and a second board for BLE on each robot when boards are plentiful `[inference]`.

### ESP32 as beacon

Venue access points retune transmit power every 600 s by default and advertise up to 16 addresses each (note 03). An own beacon has one address, one fixed power and a position that you measured. A robot that hears own beacons can use a simple rule: the strongest beacon marks the nearest zone `[inference]`. The radio map from the walkthrough then covers own beacons and venue access points together.

Failure modes: a beacon that someone moves corrupts the map, and USB power banks may switch off under low load `[unverified]`. Label each beacon and tape it above head height, because bodies absorb 2.4 GHz signal (note 03).

Setup effort: 1 to 2 h for beacon and scanner firmware (estimate).

### FTM, when the boards are S3, C3 or C6

A station ranges to one SoftAP responder at a time and needs no connection first ([esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst)). ESP32-S3 ranging uses at most 40 MHz of bandwidth (same source). Independent tests reached 1 to 2 m indoors only at 80 MHz ([Singh et al. 2023](https://arxiv.org/abs/2303.03766)), so expect worse than 2 m through people `[inference]`. Calibrate the zero-distance offset first ([FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)).

Setup effort: 2 to 3 h (estimate).

### AMD Ryzen AI Halo

The ROCm 10.2.0 compatibility matrix lists "AMD Ryzen AI Max+ 395 (Radeon 8060S) (gfx1151)", codename Strix Halo, with Ubuntu 26.04.1 and PyTorch 2.15.0, 2.14.0 and 2.13.0 ([ROCm matrix](https://rocm.docs.amd.com/en/latest/compatibility/compatibility-matrix.html)).

Runs `[inference from the two facts above, untested]`: hloc, LightGlue, ALIKED, MegaLoc. Each is plain PyTorch.

Does not run without a port `[inference]`: MASt3R-SLAM, DROID-SLAM, DPVO, gsplat and nerfstudio, MonoGS. Note 01 lists each as CUDA-only.

Possible but untested: VGGT, Depth Anything 3 streaming, MapAnything. Their code selects `cuda` or `cpu` (note 01), so ROCm PyTorch should pick the graphics chip. The large memory pool removes the memory limit that note 01 describes. Speed is unknown.

## Recommendation for a 1-3 day hackathon

1. **Test ROCm PyTorch on the Halo first.** Check `python -c "import torch; print(torch.cuda.is_available())"`. Everything else depends on this result. ROCm 10.2.0 lists Ubuntu 26.04.1 for this chip, so install that system when the shipped system fails the check.
2. **Run every heavy job on the Halo:** COLMAP, hloc, the particle filters, MuJoCo and the OpenClaw gateway. The Mac becomes a terminal.
3. **Flash three ESP32 firmware roles:** scanner (serial output), beacon (SoftAP plus BLE advertiser), and FTM responder only when the chip supports FTM.
4. **Place beacons before the walkthrough.** The walkthrough log then records own beacons and venue access points in one pass. Start with one beacon per room or per 30 m² of open hall.
5. **Use a phone as each robot's camera.** Stream frames to the Halo over the local network `[inference]`.
6. **Drop the live-mapping stretch goal** unless an NVIDIA GPU appears.

## Open questions

- Which ESP32 variant the boards are, and how many boards exist.
- hloc speed on the Radeon 8060S through ROCm. No benchmark found.
- Whether MASt3R-SLAM or gsplat has a ROCm port. This pass did not search for one.
- BLE advertising rate that an ESP32 scanner receives while a second task runs.
- Which operating system the Halo runs today. The reviews describe a Linux model and a Windows 11 model ([TechPowerUp](https://www.techpowerup.com/review/amd-ryzen-ai-max-395-strix-halo-mini-pc/)). ROCm 10.2.0 lists Ubuntu 26.04.1; Windows support was not checked.
