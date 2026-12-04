# WiFi and radio localisation for hackathon robots

Scope: indoor localisation from WiFi and related radios, limited to what commodity hardware exposes. Written 2026-12-04.

## Summary

- **Start with WiFi RSSI (Received Signal Strength Indicator) fingerprints from the venue's own access points.** Treat them as a coarse "which part of the venue am I in" signal. Do not expect metre-level positions. Fingerprinting systems with a prior survey report median errors of 2–3 m in one office floor ([RADAR](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/infocom2000.pdf)) and mean errors of 6–9 m across a multi-building campus ([Kim et al. 2018 on UJIIndoorLoc](https://link.springer.com/article/10.1186/s41044-018-0031-2)).
- **Get the survey for free from Leo's walkthrough video.** Carry a WiFi logger (ESP32 or Linux laptop) during the walk. Timestamp every scan, then give each scan the camera pose that the visual map assigns to the nearest video frame. That gives you a labelled radio map with no extra walking.
- **Scan on an ESP32 or a Linux board, not on a phone.** Android allows 4 scans per 2 minutes for a foreground app ([Android docs](https://developer.android.com/develop/connectivity/wifi/wifi-scan)). iOS has no public scan API ([Apple TN3111](https://developer.apple.com/documentation/technotes/tn3111-ios-wifi-api-overview)). macOS hides BSSIDs unless the app has Location Services permission ([Apple forum](https://developer.apple.com/forums/thread/769950)). With default settings, an ESP32 sweeps all 2.4 GHz channels in about 2 s ([esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst)).
- **Filter the scan data.** Enterprise access points (APs) send up to 16 BSSIDs (radio MAC addresses) per radio ([Cisco](https://www.cisco.com/c/en/us/support/docs/wireless/aironet-1200-series/70278-lap-faq.html)). They also change transmit power every 600 s by default ([Cisco RRM](https://www.cisco.com/c/en/us/td/docs/wireless/controller/9800/17-15/config-guide/b_wl_17_15_cg/m_rrm_c9800.html)). Attendees' phone hotspots move around. Drop locally administered MACs, group BSSIDs by AP, and rely on rank order more than absolute dBm.
- **If you need metres, deploy your own anchors.** ESP32-S2/S3/C3 boards can act as WiFi FTM (Fine Timing Measurement) responders and initiators ([ESP-IDF FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)). FTM reaches 1–2 m in good conditions, but indoors only on wide 80 MHz channels ([Singh et al. 2023](https://arxiv.org/abs/2303.03766)). UWB (Ultra-Wideband) modules such as the Qorvo DWM3000 claim about 10 cm ([Qorvo](https://www.qorvo.com/products/p/DWM3000)).
- **Skip CSI (Channel State Information) angle-of-arrival work for a 1–3 day build.** SpotFi reaches 40 cm median ([Kotaru et al. 2015](https://conferences.sigcomm.org/sigcomm/2015/pdf/papers/p269.pdf)). It needs Intel 5300 cards whose CSI tool supports only Linux kernels 3.2–4.2 ([CSI Tool docs](https://dhalperi.github.io/linux-80211n-csitool/installation.html)).
- **Skip WiFi-only SLAM as the primary localiser.** Survey-free WiFi SLAM reports mean errors of 2–4 m even with odometry ([Huang et al. 2011](https://cs.stanford.edu/people/dstavens/icra11/huang_etal_icra11.pdf), [Ferris et al. 2007](https://ijcai.org/proceedings/2007/0399.pdf)). Use WiFi as a relocalisation prior and loop-closure hint for the visual map instead.

## Concepts

**RSSI (Received Signal Strength Indicator).** The power of a received packet, reported in dBm (decibel-milliwatts). Every WiFi chip reports it for each AP in a scan. It is cheap and noisy.

**Log-distance path-loss model.** Received power falls by 10·n·log10(d/d0) dB with distance d, plus a random shadowing term with standard deviation σ. In one office, n was about 4.0 and σ about 7.4 dB for 802.11b ([Faria 2005](http://www-cs-students.stanford.edu/~dbfaria/files/faria-TR-KP06-0118.pdf)). Free space has n = 2. Seidel and Rappaport's indoor models still left a 5.8 dB standard deviation between prediction and measurement ([1992](https://doi.org/10.1109/8.127405)). A 7 dB error at n = 4 means the distance estimate is off by a factor of about 1.5.

**Why indoor RSSI is noisy.** Reflections off walls add and cancel (multipath). Human bodies absorb 2.4/5 GHz energy, so the RADAR authors collected fingerprints facing four directions per point ([RADAR](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/infocom2000.pdf)). BLE shows strong fast fading that differs across its three advertising channels ([Faragher & Harle 2015](https://ieeexplore.ieee.org/document/7103024)). Crowds change the radio map during an event `[unverified: no measured dB figure found for hackathon-scale crowds]`.

**Trilateration.** You compute a position from distances to anchors whose positions you know. With RSSI, each distance comes from the path-loss model, so errors are large. With FTM or UWB, the distance comes from time of flight and is much better.

**Fingerprinting.** You record RSSI vectors at known positions (the "radio map" or "survey"). Later you match a new vector to the map. It needs no AP positions, but it needs a survey and goes stale when APs change.

**k-nearest-neighbour (kNN).** You return the average position of the k survey points whose RSSI vectors are closest to the query. RADAR introduced this for WiFi in 2000.

**Gaussian-process (GP) radio map.** A GP models each AP's RSSI as a smooth random field over space, with an uncertainty estimate. It interpolates between survey points and extrapolates into unvisited rooms ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)).

**WiFi SLAM (Simultaneous Localisation and Mapping).** You build the radio map and estimate the trajectory at the same time, with no labelled survey. It relies on odometry plus the assumption that similar fingerprints mean nearby places.

**CSI (Channel State Information).** The complex amplitude and phase of each OFDM (Orthogonal Frequency-Division Multiplexing) subcarrier on each antenna. CSI exposes multipath structure, so you can estimate angle of arrival (AoA) and time of flight (ToF). Only some chips expose it, and usually only with patched firmware.

**FTM / RTT (Fine Timing Measurement / Round-Trip Time).** IEEE 802.11mc (folded into 802.11-2016) timestamps a packet exchange and converts the round trip to distance. IEEE 802.11az adds non-trigger-based (NTB) ranging, which Android supports from version 15 ([Android RTT](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)).

**BSSID (Basic Service Set Identifier).** The MAC address of one virtual AP. One physical AP advertises many BSSIDs, one per SSID per radio.

**UWB (Ultra-Wideband).** A radio with 500 MHz channels (IEEE 802.15.4z). It times pulses precisely enough for decimetre ranging ([Qorvo DWM3000](https://www.qorvo.com/products/p/DWM3000)).

## Options

| Name | Year | What it does | Input sensors | Compute | RT / offline | Reported accuracy (benchmark) | License | Code | Paper |
|---|---|---|---|---|---|---|---|---|---|
| RSSI path-loss trilateration | 1992 (model) | Converts RSSI to distance, then solves for position | RSSI + known AP positions | CPU, trivial | RT | Model residual σ = 5.8 dB ([Seidel & Rappaport](https://doi.org/10.1109/8.127405)); σ = 7.36 dB, n = 4.02 in one office ([Faria](http://www-cs-students.stanford.edu/~dbfaria/files/faria-TR-KP06-0118.pdf)) | n/a | n/a | [doi](https://doi.org/10.1109/8.127405) |
| RADAR kNN fingerprinting | 2000 | Nearest neighbour in signal space | RSSI from 3 APs | CPU | RT | Median 2–3 m static, 3.5 m tracking; 980 m² office floor | n/a | none | [PDF](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/infocom2000.pdf) |
| GP radio map + particle filter | 2006 | GP likelihood per AP, Bayesian tracking | RSSI | CPU | RT | Average 2.12 m (most-likely trajectory 1.69 m); 3 floors, 75 APs, 3 km of traces | n/a | none | [RSS 2006](https://www.roboticsproceedings.org/rss02/p39.pdf) |
| kNN on UJIIndoorLoc | 2014 | Benchmark baseline | RSSI, 520 APs | CPU | RT | Mean 7.9 m, success 89.92% (UJIIndoorLoc, as reported by [Kim et al.](https://link.springer.com/article/10.1186/s41044-018-0031-2)); EvAAL 2015 best team 6.20 m | dataset: [UCI](https://archive.ics.uci.edu/dataset/310/ujiindoorloc) terms | n/a | [IPIN 2014](https://doi.org/10.1109/ipin.2014.7275492) |
| DNN fingerprinting (SAE + classifier; CNNLoc) | 2018–19 | Neural net maps RSSI vector to building/floor/position | RSSI | CPU to train on UJIIndoorLoc; GPU optional | RT inference | Mean 9.29 m ([Kim et al. 2018](https://link.springer.com/article/10.1186/s41044-018-0031-2)); 11.78 m (CNNLoc, [Song et al. 2019](https://doi.org/10.1109/access.2019.2933921)), both on UJIIndoorLoc | Kim repo: no license file detected | [kyeongsoo/indoor_localization](https://github.com/kyeongsoo/indoor_localization) | see links |
| Indoor Location Competition 2.0 winners | 2021 (paper 2023) | Fusion of WiFi, BLE, IMU, magnetics, floor plans | Phone sensors | CPU/GPU | Offline | Top team average 1.50 m; 204 buildings | data/code MIT | [repo](https://github.com/location-competition/indoor-location-competition-20) | [MobiCom 2023](https://yshu.org/paper/mobicom23comp.pdf) |
| WiFi-SLAM (GP-LVM) | 2007 | Learns latent positions from unlabelled RSSI traces | RSSI (+ motion prior) | CPU, O(N³) per iteration | Offline | Mean 3.97 ± 0.59 m; one university floor | n/a | none | [IJCAI](https://ijcai.org/proceedings/2007/0399.pdf) |
| WiFi GraphSLAM | 2011 | Pose graph with RSSI-similarity constraints | RSSI + pedometer + gyro | CPU, O(N²) | Offline | Mean 2.18 m (range 1.75–2.18 m) vs 7.10 m odometry-only; 60×10 m floor, LIDAR ground truth | n/a | unofficial: [pifi-slam](https://github.com/WLaney/pifi-slam) | [PDF](https://cs.stanford.edu/people/dstavens/icra11/huang_etal_icra11.pdf) |
| WiFi fingerprint-sequence + LiDAR SLAM | 2022 | WiFi sequences propose loop closures | RSSI + LiDAR + odometry | CPU | RT | RMSE 0.88 m in one test building | n/a | none found | [arXiv 2206.08733](https://arxiv.org/abs/2206.08733) |
| MGPRL multi-robot relative localisation | 2025 | Each robot fits a multi-output GP, locates APs, aligns AP convex hulls | RSSI + odometry | CPU (ROS) | RT | Beats baselines in ROS simulation and real tests; no absolute metres in abstract | no license file detected | [herolab-uga/MGPRL](https://github.com/herolab-uga/MGPRL) | [arXiv 2506.23514](https://arxiv.org/abs/2506.23514) |
| SpotFi (CSI AoA + ToF) | 2015 | MUSIC super-resolution on CSI, then picks the direct path | CSI from 3-antenna Intel 5300 APs | CPU | Near-RT | Median 40 cm; office testbed | n/a | none official | [SIGCOMM](https://conferences.sigcomm.org/sigcomm/2015/pdf/papers/p269.pdf) |
| P2SLAM (WiFi bearing SLAM) | 2022 | AP-side and robot-side CSI bearings as factors in GTSAM | CSI on multi-antenna APs + robot | CPU | Offline/near-RT | Median 26.9 cm vs RTAB-Map 36.8 cm (Env 1, Dataset 1) | dataset by form | [project](https://ucsdwcsng.github.io/p2slam/) | [RA-L 2022](https://ieeexplore.ieee.org/document/9691786) |
| Learned CSI at scale | 2025 | Graph model + self-supervised pre-training on CSI from 400+ APs | CSI (server side) | NVIDIA GPU `[unverified VRAM]` | Offline training | Median 2.17 m, floor accuracy 99.49%; 5 floors, 25,600 m², leave-one-phone-out | n/a | none | [arXiv 2504.17173](https://arxiv.org/abs/2504.17173) |
| WiFi RTT (802.11mc/az) on Android | 2018 (Android 9) | Phone ranges to responder APs | RTT + AP positions | Phone | RT | "Typically 1–2 m" with ≥ 3 APs ([Android docs](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)); indoor 1–2 m only at VHT80 ([Singh et al.](https://arxiv.org/abs/2303.03766)) | Android SDK | [docs](https://developer.android.com/develop/connectivity/wifi/wifi-rtt) | [MobiCom 2018 verification](https://winlab.rutgers.edu/~gruteser/papers/ftm_mobicom.pdf) |
| ESP32 FTM | 2021 | ESP32 initiator ranges to ESP32 SoftAP or FTM-capable AP | RTT | MCU | RT | Measured indoor/outdoor, ML correction proposed ([Barral Vales et al. 2024](https://arxiv.org/abs/2401.16517)); exact error figures not verified here | Apache-2.0 (ESP-IDF) | [example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md) | [arXiv 2401.16517](https://arxiv.org/abs/2401.16517) |
| rWiFiSLAM | 2022 (RA-L 2024) | RTT vectors trigger loop closures in a robust pose graph; no AP positions needed | RTT + IMU | Phone/CPU | RT/offline | "Sub-meter", > 90% better than PDR (pedestrian dead reckoning) | n/a | none found | [arXiv 2212.08418](https://arxiv.org/abs/2212.08418) |
| BLE beacon fingerprinting | 2015 | Fingerprint matching on beacons you place yourself | BLE RSSI | Phone/CPU | RT | 95th percentile < 2.6 m at 1 beacon/30 m², < 4.8 m at 1/100 m², WiFi < 8.5 m; 600 m² office | n/a | none | [JSAC](https://ieeexplore.ieee.org/document/7103024) |
| Bluetooth direction finding (AoA/AoD) | 2019 (BT 5.1) | Antenna array measures IQ samples of a Constant Tone Extension | BLE + antenna array | MCU + host | RT | SIG claims sub-metre ([SIG overview](https://www.bluetooth.com/wp-content/uploads/Files/developer/RDF_Technical_Overview.pdf)); 0.7 m average in a 25×15 m lab ([Sensors 2021](https://www.mdpi.com/1424-8220/21/11/3589)) | vendor SDKs | vendor | see links |
| UWB, Qorvo DWM3000 | ~2021 | Two-way ranging or TDoA (time difference of arrival) | UWB ch 5/9 | MCU | RT | ~10 cm ranging (vendor); FiRa, interoperates with Apple U1/U2 | proprietary module | [Qorvo](https://www.qorvo.com/products/p/DWM3000) | datasheet |
| Apple Nearby Interaction | 2020 (accessories 2021) | iPhone UWB gives distance (and direction) to a peer or accessory | UWB U1/U2 | iPhone | RT | Apple gives no metre figure in the docs read | Apple SDK | [docs](https://developer.apple.com/documentation/nearbyinteraction/implementing-spatial-interactions-with-third-party-accessories) | [WWDC21](https://developer.apple.com/videos/play/wwdc2021/10165/) |
| ESPARGOS | 2024–25 | 8 phase-synchronised ESP32s form a 2.4 GHz CSI antenna array for AoA | CSI | PC | RT | Datasets with ground truth; no localisation metric verified | pyespargos LGPL-3.0 | [pyespargos](https://github.com/ESPARGOS/pyespargos) | [arXiv 2502.09405](https://arxiv.org/html/2502.09405) |

## Details

### RSSI fingerprinting (kNN, GP, deep learning)

*Mechanism.* Survey RSSI vectors at known poses, then match. kNN averages the closest survey points. A GP adds interpolation and uncertainty, which a particle filter can use directly ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)). Deep nets replace the matcher, but on UJIIndoorLoc they do not beat kNN on position: 9.29 m and 11.78 m mean against a 7.9 m kNN baseline ([Kim et al.](https://link.springer.com/article/10.1186/s41044-018-0031-2), [CNNLoc](https://doi.org/10.1109/access.2019.2933921)). UJIIndoorLoc has 520 APs, 933 reference points and 21,048 records over three buildings ([Hao et al., PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC11207647/)).

*Strengths.* It needs no AP positions and no extra hardware. It works on any radio that scans.

*Failure modes.* Survey effort is large: RADAR used 70 points × 4 orientations on one floor. Maps go stale when APs retune. Different devices read RSSI differently. Kim et al. note that UJIIndoorLoc training and validation data, collected at different times with different apps, "show significant differences".

*Setup.* 2–4 h for a logger plus kNN, if the video-pose labelling already exists. Add 2 h for a GP map.

### Trilateration versus fingerprinting

Trilateration needs AP positions. Venue staff rarely publish them, although 802.11mc APs can return their own location (LCI) through Android's `ResponderLocation` ([Android RTT](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)). With RSSI ranges, 7 dB shadowing makes trilateration worse than fingerprinting. With RTT ranges, trilateration becomes the better choice. Fingerprinting works with unknown AP positions. MGPRL estimates AP positions on the fly from GP-predicted RSSI peaks ([arXiv 2506.23514](https://arxiv.org/abs/2506.23514)).

### WiFi SLAM without a survey

*Mechanism.* GP-LVM treats positions as latent variables of the RSSI traces ([Ferris et al. 2007](https://ijcai.org/proceedings/2007/0399.pdf)). GraphSLAM adds constraints that pull poses with similar RSSI together, on top of odometry ([Huang et al. 2011](https://cs.stanford.edu/people/dstavens/icra11/huang_etal_icra11.pdf)). Later work uses WiFi only to propose loop closures for LiDAR SLAM ([arXiv 2206.08733](https://arxiv.org/abs/2206.08733)) or for multi-robot collaborative SLAM ([arXiv 2110.06541](https://arxiv.org/abs/2110.06541)). rWiFiSLAM does the same with RTT vectors ([arXiv 2212.08418](https://arxiv.org/abs/2212.08418)). ViWiD fuses WiFi bearings with visual SLAM to cut compute and memory ([arXiv 2209.08091](https://arxiv.org/abs/2209.08091)), but it needs CSI bearings like P2SLAM ([P2SLAM page](https://wcsng.ucsd.edu/p2slam/)).

*Strengths.* No survey. It fits the "robots discover the map" mode.

*Failure modes.* Huang et al. note that RSSI "can be almost completely invariant over very large sections of space", so loop closures alias. Accuracy is 2–4 m.

*Setup.* 6–10 h to adapt a pose-graph library. Too much for a hackathon unless the visual SLAM back end already accepts extra loop-closure factors.

### CSI tools and AoA

- **ESP32 [esp-csi](https://github.com/espressif/esp-csi)** (Apache-2.0). Supports ESP32, S2, C3, S3, C5, C6 and C61. The simplest mode pings the router and reads CSI from the replies. A single antenna gives no AoA. Setup: 1–2 h.
- **[Nexmon CSI](https://github.com/seemoo-lab/nexmon_csi)** patches Broadcom firmware (Raspberry Pi 3B+/4 bcm43455c0) for 802.11a/g/n/ac CSI up to 80 MHz. One 2026 report says CSI output fails on Raspberry Pi OS Bookworm with kernel 6.12, while monitor mode works ([peterkoczan repo](https://github.com/peterkoczan/raspberry-pi-4-wifi-csi-pi-os-bookworm)). Setup: 4 h to days.
- **[Intel 5300 CSI Tool](https://dhalperi.github.io/linux-80211n-csitool/)** reports 30 subcarrier groups per antenna pair. It targets kernels 3.2–4.2, so it needs an old laptop.
- **[PicoScenes](https://ps.zpj.io/)** supports Intel AX200/AX210 CSI, including 802.11ax and 6 GHz. It has a free tier and a Pro tier at 1,500 USD for 2 licences ([pricing](https://ps.zpj.io/manual/features_pricing.html)). Its EULA forbids reverse engineering ([EULA](https://ps.zpj.io/manual/eula.html)).
- **[Atheros CSI Tool](https://github.com/xieyaxiongfly/Atheros-CSI-Tool)**: patched ath9k (QCA9300 class) `[unverified: supported kernels]`.
- **SpotFi** combines AoA and ToF across 3 antennas and subcarriers to reach 40 cm median ([SIGCOMM 2015](https://conferences.sigcomm.org/sigcomm/2015/pdf/papers/p269.pdf)). **ESPARGOS** sells an affordable ESP32 phased array (Core Kit €350, EU) for AoA ([espargos.net](https://espargos.net/espargos-one/)).
- **2024–2026 learned CSI.** A 400-AP deployment reached 2.17 m median across five floors ([arXiv 2504.17173](https://arxiv.org/abs/2504.17173)). That is no better than good RSSI fingerprinting once you test across phones. LLM-based localisers report centimetre MAE in single lab corridors ([WiFiGPT, arXiv 2505.15835](https://arxiv.org/abs/2505.15835)). Treat those numbers as in-distribution.

### FTM / RTT

*Mechanism.* The initiator exchanges FTM frames with a responder and averages timestamps over a burst.

*Accuracy.* Android says "typically 1–2 m" ([docs](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)). Independent tests found indoor 1–2 m only on VHT80 (80 MHz) channels, not HT20 ([Singh et al. 2023](https://arxiv.org/abs/2303.03766)). Ibrahim et al. found meter-level accuracy only with low multipath or ≥ 80 MHz bandwidth ([MobiCom 2018](https://winlab.rutgers.edu/~gruteser/papers/ftm_mobicom.pdf)). FTM frames are unprotected, so anyone can spoof them ([Singh et al.](https://arxiv.org/abs/2303.03766)).

*Support.* Android 9+ phones such as Pixels; foreground ranging is unthrottled. Google lists responder APs including Cisco 9130/9136/9164/9166 and Aruba 5xx/6xx (mc), and Cisco CW917x and Aruba 73x/75x (mc/az) ([list](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)). Cisco deployments may need FTM enabled on the controller `[unverified: community forum report only]`. Few APs advertise FTM, and some respond without advertising ([MIT list](https://people.csail.mit.edu/bkph/ftmrtt_aps)). ESP32-S2/S3/C3 support FTM as initiator (station) and responder (SoftAP). They need line of sight and RSSI ≥ −70 dBm for best results, plus a zero-distance offset calibration ([ESP-IDF](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)). These chips are 2.4 GHz with at most 40 MHz channels, so expect worse than VHT80 results `[inference]`. On Linux, `iw dev <if> measurement ftm_request <config>` drives nl80211 peer measurement; Intel iwlwifi implements an FTM initiator ([iwlwifi source](https://github.com/torvalds/linux/blob/master/drivers/net/wireless/intel/iwlwifi/mvm/ftm-initiator.c)).

*Venue odds.* Only a recent Cisco or Aruba deployment with FTM switched on will respond `[unverified for any specific venue]`. Check it in 5 minutes: an Android phone's `ScanResult.is80211mcResponder()` flags responders.

*Setup.* 2–3 h with your own ESP32 anchors.

### BLE, Bluetooth direction finding, UWB

BLE beacons cost little and run on batteries. Dense deployment beats venue WiFi: < 2.6 m 95th percentile at one beacon per 30 m² ([Faragher & Harle](https://ieeexplore.ieee.org/document/7103024)). Direction finding needs antenna-array anchors and vendor stacks; one lab measured 0.7 m average ([Sensors 2021](https://www.mdpi.com/1424-8220/21/11/3589)). UWB DWM3000 gives about 10 cm ranging and needs per-design antenna-delay calibration ([Qorvo](https://www.qorvo.com/products/p/DWM3000)). Apple Nearby Interaction gives iPhone-to-accessory distance through the Nearby Interaction Accessory Protocol ([Apple](https://developer.apple.com/nearby-interaction/)). Costs: ESP32 boards and BLE beacons are a few dollars each; DWM3000 boards cost tens of dollars `[unverified prices]`. Setup: BLE 2–3 h; UWB 4–8 h if the hardware is on hand.

### Reading WiFi scans in practice

| Platform | How | Scan time / rate | Caveats |
|---|---|---|---|
| ESP32 | `esp_wifi_scan_start()` then `esp_wifi_scan_get_ap_records()` | Defaults: active 0–120 ms per channel, passive 360 ms ([header](https://github.com/espressif/esp-idf/blob/master/components/esp_wifi/include/esp_wifi_types_generic.h)). Full 2.4 GHz scan 11×120 + 2×360 = 2,040 ms ([esp-faq](https://github.com/espressif/esp-faq/blob/master/docs/en/software-framework/wifi.rst)) → ~0.5 Hz. Scanning only channels 1/6/11 with shorter dwell gives several Hz `[inference]` | Beacons arrive every 102.4 ms, so do not drop dwell below that for passive scans (esp-faq). S2/S3/C3 are 2.4 GHz only |
| Linux / Raspberry Pi | `sudo iw dev wlan0 scan [freq …]`, `iw … scan dump`, `nmcli dev wifi list --rescan yes` | mac80211 software scan: ~30 ms per active channel, ~111 ms passive ([scan.c](https://github.com/torvalds/linux/blob/master/net/mac80211/scan.c)). Drivers that offload scanning to firmware (iwlwifi, Pi brcmfmac) use their own timing `[unverified]`. Without `--rescan yes`, nmcli serves lists up to 30 s old ([nmcli](https://networkmanager.dev/docs/api/latest/nmcli.html)) | Needs root. DFS channels are passive and slow |
| macOS | CoreWLAN `scanForNetworks`. `airport` was retired in 14.4; `wdutil` needs sudo ([Intuitibits](https://www.intuitibits.com/2024/03/14/goodbye-airport/)) | Several seconds per scan `[unverified]` | SSID/BSSID come back nil without Location Services permission. Homebrew's ad-hoc-signed Python may never get permission ([pyobjc #600](https://github.com/ronaldoussoren/pyobjc/issues/600)) |
| Android | `WifiManager.startScan()` + broadcast | 4 scans / 2 min in the foreground, 1 / 30 min in the background. A developer option disables throttling ([docs](https://developer.android.com/develop/connectivity/wifi/wifi-scan)) | Needs `ACCESS_FINE_LOCATION` and Location on. RTT ranging is not throttled in the foreground |
| iOS | none | n/a | No public scan API; NEHotspotHelper is restricted to hotspot apps ([TN3111](https://developer.apple.com/documentation/technotes/tn3111-ios-wifi-api-overview)) |

### Enterprise venue WiFi effects

- **Many BSSIDs per AP.** Cisco derives up to 16 BSSIDs per radio from the base radio MAC ([Cisco FAQ](https://www.cisco.com/c/en/us/support/docs/wireless/aironet-1200-series/70278-lap-faq.html)); Meraki uses up to 15 ([Meraki](https://documentation.meraki.com/Wireless/Design_and_Configure/Architecture_and_Best_Practices/Calculating_Cisco_Meraki_BSSID_MAC_Addresses)). These correlated features over-weight one AP in kNN. Group BSSIDs that differ only in the last nibble `[inference from the derivation scheme]`.
- **Band steering.** Cisco Band Select suppresses 2.4 GHz probe responses to push dual-band clients to 5 GHz ([Cisco](https://www.cisco.com/c/en/us/td/docs/wireless/controller/9800/26-1/configuration-guide/wl-26-1-cg/configuring-802-11-parameters-and-band-selection/information-about-configuring-band-selection.html)). Active scans may therefore miss 2.4 GHz BSSIDs that passive scans see. Log the scan type and keep it fixed between survey and use.
- **Dynamic transmit power and channels.** RRM (Radio Resource Management) runs TPC (Transmit Power Control) and DCA (Dynamic Channel Assignment) every 600 s by default ([Cisco](https://www.cisco.com/c/en/us/td/docs/wireless/controller/9800/17-15/config-guide/b_wl_17_15_cg/m_rrm_c9800.html)). Absolute dBm can shift between the survey and the demo. Rank-based or differential features hold up better `[inference]`.
- **MAC randomisation.** Android randomises client MACs by default ([AOSP](https://source.android.com/docs/core/connect/wifi-mac-randomization-behavior)). Android 11+ hotspots can randomise their BSSID ([AOSP SoftAP](https://source.android.com/docs/core/connect/wifi-softap)). Attendee hotspots appear as moving "APs". Drop BSSIDs with the locally administered bit set (second hex digit 2, 6, A or E).

### Fixed robots and own ESP32 nodes as anchors

Place 4–6 ESP32-S3 boards at measured positions as SoftAP FTM responders that also beacon. Robots then get RTT ranges for trilateration and a stable RSSI fingerprint you control. A parked robot with a known pose can be one of these anchors. ESP32-to-ESP32 CSI via esp-csi can add motion and blockage detection, but not position, with single antennas.

## Recommendation for a 1-3 day hackathon

1. **Venue WiFi RSSI fingerprinting as a coarse prior (first choice).** Expect 2–5 m median in AP-dense halls (RADAR 2–3 m; GraphSLAM 2.18 m with odometry) and room-level failures in sparse areas.
   - *Survey procedure:* during Leo's walkthrough, an ESP32 on the camera rig logs `(timestamp, BSSID, RSSI, channel)` to serial or SD. After visual reconstruction, interpolate each scan's pose from the video-frame poses. Average scans into 1–2 m grid cells. Fit kNN (k = 3–5) and optionally a GP per AP.
   - *At runtime:* feed the WiFi position as a weak Gaussian prior, or as a candidate-keyframe filter for visual relocalisation.
   - *Scan-rate limit:* about 0.5 Hz for a full ESP32 sweep with defaults, a few Hz on 3 channels, and only 4 per 2 min on Android. Plan the estimator around 1 WiFi update per 0.5–2 s.
2. **Own ESP32 FTM anchors (second).** Use them if you need metric ranges independent of venue WiFi. Expect 1–2 m in line of sight and worse through people `[inference from 20/40 MHz results]`. Calibrate the offset at 0 m first.
3. **UWB DWM3000 anchors (third, only if hardware arrives in time).** About 10 cm, by far the best metric radio signal.

**Avoid:** CSI AoA (old kernels, broken Nexmon on current Pi OS, paid PicoScenes features), WiFi-only SLAM, LLM localisers, phones as scanners (Android throttling, iOS ban), macOS laptops as scanners unless you sign an app for Location Services, and relying on venue FTM without checking it first.

## Open questions

- Scan duration on macOS CoreWLAN and on firmware-offload Linux drivers (iwlwifi, brcmfmac): not measured in any primary source found.
- Exact ESP32 FTM indoor error figures from [arXiv 2401.16517](https://arxiv.org/abs/2401.16517): only the abstract was verified.
- Whether this venue's APs are FTM-capable and have FTM enabled.
- RSSI change caused by hackathon-sized crowds: no primary figure found.
- Licences: Nexmon CSI and the Intel 5300 tool carry non-standard licence files (GitHub reports none / NOASSERTION); MGPRL and the Kim et al. repo have no license file detected.
- Atheros CSI Tool kernel support and DWM3000/BLE beacon prices.
- Absolute metre accuracy of MGPRL, ESPARGOS-based localisation, and Apple Nearby Interaction.
