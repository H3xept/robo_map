# Fusing camera poses with WiFi and radio measurements for indoor robot localisation

Researched 2026-12-04. Every claim links to the primary source that owns it. `[inference]` marks a design conclusion drawn from cited facts. `[unverified]` marks a claim I could not confirm in a primary source.

## Summary

- **Build a particle filter, not a research system.** Each robot tracks (x, y, heading) with about 2,000 particles. Odometry moves the particles. Visual relocalisation fixes and WiFi RSSI scans re-weight them. This is Monte Carlo Localisation (MCL) ([Dellaert et al. 1999](https://www.ri.cmu.edu/pub_files/pub1/dellaert_frank_1999_2/dellaert_frank_1999_2.pdf)) with two sensor models `[inference]`.
- **Use RSSI, not CSI.** The strongest vision-plus-WiFi SLAM systems, ViWiD/WAIS and P2SLAM, read channel state information from 4-antenna radios through the Nexmon toolkit ([ViWiD](https://arxiv.org/abs/2209.08091), [WiROS](https://github.com/ucsdwcsng/WiROS)). That hardware path does not fit a 1-3 day build `[inference]`.
- **WiFi's job is to stop catastrophic visual errors, not to add precision.** On a TIAGO++ robot, vision alone put 80% of fixes within 2 m, and WiFi-visual fusion put 90% within 2 m. RMSE (root-mean-square error) fell from 1.29 m (vision) and 2.96 m (WiFi) to 1.04 m ([Ding et al. 2024](https://arxiv.org/abs/2407.14643)).
- **Build the radio map from the walkthrough.** Log WiFi scans with timestamps while you film. Each scan inherits the camera pose that the visual map assigns to that moment. Fit one Gaussian-process (GP) or grid model per access point ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)). Expect metre-level WiFi accuracy: 1.75-2.18 m over 600 m² for WiFi GraphSLAM ([Huang et al. 2011](https://cs.stanford.edu/people/dstavens/icra11/huang_etal_icra11.pdf)).
- **Add ranging if you can place your own radios.** ESP32-S2/S3/C3/C5/C6 chips implement 802.11 FTM (Fine Timing Measurement) as initiator and responder ([ESP-IDF FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)). Android documents 1-2 m typical RTT (round-trip time) multilateration accuracy ([Android Wi-Fi RTT](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)).
- **Skip neural radio fields.** NeRF2, RF-3DGS and WRF-GS need an NVIDIA GPU, and RF-3DGS recommends at least 24 GB VRAM ([RF-3DGS README](https://github.com/SunLab-UGA/RF-3DGS)). They model channels, not robot poses `[inference]`.
- **Simulate the radio first with a multi-wall path-loss model.** Count walls with MuJoCo ray casts ([mj_ray](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html)) or 2D segment tests. Use Sionna RT only for an offline, more realistic map; on a Mac it runs on CPU through LLVM ([ns-3 Sionna guide](https://www.nsnam.org/docs/installation/html/sionna-rt.html)).
- **Multi-robot: share one map frame.** Every robot localises against the same walkthrough map, so poses already sit in one frame. Inter-robot ranges (FTM or UWB, ultra-wideband) add constraints later in a factor graph ([VIR-SLAM](https://arxiv.org/abs/2006.00420), [Wi-Closure](https://arxiv.org/abs/2210.01320)).

## Concepts

- **RSSI (Received Signal Strength Indicator)**: the power, in dBm, of a received packet. Every WiFi chip reports it during a scan. It is noisy and drops several dB when bodies or walls block the path.
- **CSI (Channel State Information)**: the complex amplitude and phase per subcarrier and per antenna. It allows angle-of-arrival and time-of-flight estimates, but only a few chips expose it, usually through patched firmware such as Nexmon ([WiROS](https://github.com/ucsdwcsng/WiROS)).
- **AoA (Angle of Arrival) / bearing**: the direction a signal comes from. It is computed from phase differences across an antenna array, or across the positions a moving robot visits (a synthetic aperture) ([WSR toolbox](https://arxiv.org/abs/2109.12205)).
- **FTM / RTT**: 802.11 Fine Timing Measurement. Two radios exchange timestamped frames and compute distance as round-trip time × speed of light / 2 ([ESP-IDF FTM example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)).
- **UWB (Ultra-Wideband)**: a radio built for ranging. It reaches decimetre-level range accuracy but needs dedicated modules on every robot and anchor `[unverified: no single primary accuracy source read]`.
- **Fingerprint / radio map**: a table or function that maps a position to the expected RSSI of each access point (AP). Localisation compares a live scan to the map.
- **Gaussian process (GP)**: a regression model that predicts a mean and a variance at any point from scattered samples. For WiFi it turns sparse scans into a smooth RSSI map with honest uncertainty ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)).
- **Path-loss / multi-wall model**: a formula for signal loss. It adds free-space loss, a log-distance term, and a fixed loss for each wall the direct ray crosses ([WinProp multi-wall model](https://help.altair.com/winprop/topics/winprop/user_guide/propagation_methods/propgation_models_indoor_mw.htm)).
- **Visual odometry (VO) / VIO**: frame-to-frame motion estimated from the camera, optionally with an IMU (inertial measurement unit). It is accurate over metres but drifts over long runs ([VIR-SLAM](https://arxiv.org/abs/2006.00420)).
- **Visual relocalisation**: matching the current image against a prebuilt map to get an absolute pose. It fails or lies when two places look alike.
- **Kidnapped robot**: the robot is moved without its odometry knowing, or restarts with no pose. The filter must detect this and relocalise globally.
- **Kalman filter (KF) / Extended Kalman Filter (EKF)**: keeps one Gaussian belief (mean and covariance) and updates it with each measurement. It is fast, but it cannot hold two competing hypotheses.
- **Particle filter / MCL**: keeps many weighted pose samples. It represents multimodal beliefs ("left corridor or right corridor"), so it suits global localisation ([Dellaert et al. 1999](https://www.ri.cmu.edu/pub_files/pub1/dellaert_frank_1999_2/dellaert_frank_1999_2.pdf)).
- **Factor graph / pose graph**: variables (poses, AP positions) linked by factors (measurements). A solver finds the trajectory that best satisfies all factors at once, and it can revise old poses ([P2SLAM](https://wcsng.ucsd.edu/p2slam/)).
- **ATE (Absolute Trajectory Error)**: the error between the estimated and the true trajectory after alignment.

## Options

| Name | Year | What it does | Input sensors | Compute | Real-time / offline | Reported accuracy (benchmark) | License | Code | Paper |
|---|---|---|---|---|---|---|---|---|---|
| ViWiD → WAIS (UCSD) | 2022 / 2024 | Dual-layer SLAM: VIO for local pose, WiFi bearing factor graph for global consistency | Camera + IMU (or wheel odometry) + **CSI** from a 4-antenna radio, APs in the venue | CPU; 4.3× less compute and 4× less memory than Kimera/Cartographer | Real-time | Median 70.8 cm translation, 2.6° orientation, on par with Kimera and Cartographer (ViWiD datasets, >1500 m) ([PDF](https://arxiv.org/pdf/2209.08091)); 90th-percentile translation error ~40% better than camera-only ([WAIS](https://wcsng.ucsd.edu/wais/)) | No license file in repo | [ucsdwcsng/WAIS](https://github.com/ucsdwcsng/wais) | [arXiv](https://arxiv.org/abs/2209.08091), [MobiSys 2024](https://doi.org/10.1145/3643832.3661895) |
| P2SLAM (UCSD) | 2022 | WiFi AoA from robot↔AP ping/pong in a GTSAM graph with odometry | Wheel odometry + **CSI** (4×4 radios) | CPU (GTSAM) | Real-time | Median (90th pct) 26.9 (54.7) cm vs RTAB-Map 36.8 (165.7) cm on Env1-DS1; 65.2 (158) cm vs 61.5 (256) cm on Env2-DS3 | Dataset only | None found | [Project](https://wcsng.ucsd.edu/p2slam/), [RA-L](https://ieeexplore.ieee.org/document/9691786) |
| Wi-Closure (Harvard/TU Delft) | 2023 | Prunes inter-robot loop-closure candidates with WiFi AoA + UWB range between robots | LiDAR SLAM + **WiFi AoA (CSI)** + UWB | CPU | Online | ATE −89.2% and computation −77% in hardware; ATE −99% in KITTI simulation | — | None found `[unverified]` | [arXiv](https://arxiv.org/abs/2210.01320) |
| WSR Toolbox | 2021 | Inter-robot relative bearing from WiFi phase over robot motion, works in NLOS (non-line-of-sight) | Intel 5300 **CSI** + robot displacement | CPU | Online | Mean bearing error 5.10°; median localisation 0.5 m LOS, 0.9 m NLOS (office) | BSD-2-Clause | [Harvard-REACT/WSR-Toolbox](https://github.com/Harvard-REACT/WSR-Toolbox) | [arXiv](https://arxiv.org/abs/2109.12205) |
| WiFi-visual soft fusion (Ding et al.) | 2024 | Fuses WiFi and image likelihood vectors over labelled positions | Camera (58×58 px) + **RSSI** | Neural-network classifier; GPU not stated `[unverified]` | Online | RMSE 1.04 m fused vs 1.29 m vision vs 2.96 m WiFi; 1.32 m mean error 3 months after data collection (TIAGO++, teaching building) | — | "Will be open" per paper; none found `[unverified]` | [arXiv](https://arxiv.org/abs/2407.14643), [Humanoids 2024](https://hal.science/hal-04813616v1) |
| rWiFiSLAM | 2024 | Loop closures from similar FTM range vectors in a robust pose graph; AP positions unknown | Phone IMU + **FTM/RTT** | Phone + CPU | Online | Trajectory RMSE 0.13 m vs 5.95 m (traditional SLAM) vs 2.67 m (IMU PDR), multi-room house, Pixel 6 + Google Nest | — | None found `[unverified]` | [arXiv](https://arxiv.org/abs/2212.08418), [RA-L](https://doi.org/10.1109/lra.2024.3390548) |
| osmAG WiFi global localisation | 2025 | Wall-aware RSSI model on a floor-plan graph; locates unknown APs, then robots | **RSSI** + floor plan (osmAG) | CPU `[unverified]` | Online | Mean 3.12 m (fingerprinted) and 3.83 m (unfingerprinted) vs 11.00-20.21 m for four baselines, 11,025 m² multi-floor | No license file | [XuMa369/osmag-wifi-localization](https://github.com/XuMa369/osmag-wifi-localization) | [arXiv](https://arxiv.org/abs/2508.10144) |
| WiFi GraphSLAM (Huang et al.) — baseline | 2011 | RSSI SLAM as nonlinear least squares; output map usable for MCL | Odometry + **RSSI** | CPU | Offline mapping | 1.75-2.18 m over 600 m² | — | None | [ICRA PDF](https://cs.stanford.edu/people/dstavens/icra11/huang_etal_icra11.pdf) |
| VIR-SLAM (MIST Lab) | 2020 / 2021 | VIO plus range to one static UWB anchor; inter-robot ranges give map-fusion transform | Mono camera + IMU + **UWB** | CPU (built on VINS-Mono) | Real-time | >20% better than VIO (EuRoC with simulated UWB, plus real robots) | No license file | [MISTLab/VIR-SLAM](https://github.com/MISTLab/VIR-SLAM) | [arXiv](https://arxiv.org/abs/2006.00420) |
| Omni-swarm (HKUST) | 2021 / 2022 | Decentralised visual-inertial-UWB swarm estimation, graph back-end | Stereo fisheye + IMU + **UWB** | Jetson TX2 onboard; Docker demo needs RTX 3080-class GPU | Real-time | "Centimetre-level" relative accuracy (own flight experiments) | GPLv3 (README) | [Omni-swarm](https://github.com/HKUST-Aerial-Robotics/Omni-swarm) | [arXiv](https://arxiv.org/abs/2103.04131) |
| NeRF2 | 2023 | Neural RF field predicts received signal at any position | Measured RSSI/CSI + TX position | NVIDIA GPU (PyTorch); VRAM not stated | Offline training | ~50% gain for downstream nets with synthetic data (own indoor-localisation and MIMO tasks) | MIT | [XPengZhao/NeRF2](https://github.com/XPengZhao/NeRF2) | [arXiv](https://arxiv.org/abs/2305.06118) |
| RF-3DGS | 2024 | 3D Gaussian splatting of radio spatial spectra | Visual 3DGS scene + RF spectra | CUDA GPU, ≥24 GB VRAM recommended | 3-min training, 2 ms render | Reconstruction quality vs prior methods (own measurement-calibrated data) | Apache-2.0 | [SunLab-UGA/RF-3DGS](https://github.com/SunLab-UGA/RF-3DGS) | [arXiv](https://arxiv.org/abs/2411.19420) |
| WRF-GS / WRF-GS+ | 2024 / 2025 | 3DGS wireless radiation field; predicts spectrum, RSSI, CSI | Measured spectra / RSSI / CSI | CUDA GPU (3DGS rasteriser) | Offline training | WRF-GS+ beats prior methods by >0.7 dB (RSSI) and 3.36 dB (CSI) | WRF-GS: Inria Gaussian-Splatting licence; WRF-GS+: MIT | [WRF-GS](https://github.com/wenchaozheng/WRF-GS), [WRF-GSplus](https://github.com/wenchaozheng/WRF-GSplus) | [arXiv](https://arxiv.org/abs/2412.04832) |
| Sionna RT (NVIDIA) | 2022-2026 | Differentiable ray tracer; radio maps of path gain / RSS over a grid | 3D scene (Mitsuba XML) + materials | NVIDIA GPU, or CPU via LLVM (Apple Silicon) | Offline map or ~60 Hz on GPU ([co-sim demo](https://arxiv.org/abs/2610.08618)) | Simulator; no localisation benchmark | Apache-2.0 | [NVlabs/sionna-rt](https://github.com/NVlabs/sionna-rt) | [Docs](https://nvlabs.github.io/sionna/rt/index.html) |
| GTSAM 4.3 | — | Factor-graph library; `PriorFactor`, `BetweenFactor`, `RangeFactor`, `BearingRangeFactor`, iSAM2 | Any | CPU; pip wheels for macOS universal2 ([PyPI](https://pypi.org/project/gtsam/)) | Real-time (iSAM2) | Library | BSD (simplified) | [borglab/gtsam](https://github.com/borglab/gtsam) | — |
| g2o | — | Graph optimisation for SLAM (C++) | Any | CPU | Real-time | Library | BSD core; some modules LGPL/GPL (README) | [RainerKuemmerle/g2o](https://github.com/RainerKuemmerle/g2o) | — |
| Ceres Solver | — | General nonlinear least squares (C++) | Any | CPU | Real-time | Library | BSD-3-Clause | [ceres-solver](https://github.com/ceres-solver/ceres-solver) | — |
| FilterPy 2.0 | — | KF, EKF, UKF in Python; resampling helpers in `monte_carlo` | Any | CPU (NumPy) | Real-time | Library | MIT | [rlabbe/filterpy](https://github.com/rlabbe/filterpy) | — |
| robot_localization | — | ROS EKF/UKF nodes; fuse odometry, IMU, pose messages | Any ROS sensor | CPU | Real-time | Library | BSD | [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) | [docs](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html) |

## Details

### ViWiD / WAIS and P2SLAM (UCSD)
- **Mechanism.** The robot pings each AP. Both ends estimate the signal bearing from CSI across a 4-antenna array. GTSAM fuses these bearings with odometry ([P2SLAM](https://wcsng.ucsd.edu/p2slam/)). ViWiD runs an off-the-shelf VIO locally and puts only the WiFi graph globally, so it needs no visual loop-closure search ([ViWiD](https://arxiv.org/abs/2209.08091)).
- **Strengths.** Measured, not simulated, evidence that WiFi replaces visual loop closure at a fraction of the compute. Open datasets and a ROS 1 back-end ([WAIS repo](https://github.com/ucsdwcsng/wais)).
- **Failure modes.** ViWiD rejects measurements below −65 dBm, and it needs a square antenna array to resolve bearing ambiguity ([PDF](https://arxiv.org/pdf/2209.08091)). It needs CSI-capable hardware, a GTSAM build pinned to one commit, and ROS 1.
- **Setup effort.** 20+ hours with the right radios; not feasible without them `[inference]`.

### Wi-Closure and WSR (multi-robot WiFi sensing)
- **Mechanism.** Robots measure the AoA of each other's WiFi packets with WSR and the range with UWB. Wi-Closure keeps only loop-closure candidates whose Mahalanobis distance passes a threshold ([Wi-Closure](https://arxiv.org/abs/2210.01320)).
- **Strengths.** It avoids catastrophic optimisation failures in repetitive environments, which is exactly the hackathon-hall case.
- **Failure modes.** Intel 5300 CSI cards and Linux 802.11n CSI Tool ([WSR repo](https://github.com/Harvard-REACT/WSR-Toolbox)).
- **Setup effort.** 15+ hours; skip `[inference]`.

### WiFi-visual soft fusion (Ding et al. 2024)
- **Mechanism.** Separate networks give a likelihood vector over labelled positions from WiFi and from images. A Hadamard product combines them, with no threshold ([arXiv](https://arxiv.org/abs/2407.14643)).
- **Why it matters.** It is the cleanest published measurement of what WiFi adds to vision: the paper reports that it never discards low-probability positions and so avoids the unbounded errors of image-only localisation ([HAL](https://hal.science/hal-04813616v1)). A particle filter does the same thing implicitly `[inference]`.
- **Setup effort.** Not reusable without code; the idea transfers directly to the filter below.

### rWiFiSLAM and FTM ranging
- **Mechanism.** It treats a vector of FTM ranges as a place signature, adds loop closures when vectors match, and weights them robustly in a pose graph ([arXiv](https://arxiv.org/abs/2212.08418)).
- **Hardware.** ESP-IDF exposes `esp_wifi_ftm_initiate_session`, frame counts of 0/8/16/24/32/64, and burst periods in 100 ms units. The ESP-IDF example advises line of sight and RSSI ≥ −70 dBm ([ESP-IDF example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md)). Android needs an 802.11mc or 802.11az responder AP ([Android RTT](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)).
- **Setup effort.** 3-6 hours to flash ESP32 responders and log ranges `[inference]`.

### UWB plus visual-inertial: VIR-SLAM, Omni-swarm, and 2024-2025 follow-ups
- **Mechanism.** One static anchor bounds VIO drift. Mutual ranges plus the shared anchor give the transform between two robots' maps ([VIR-SLAM](https://arxiv.org/abs/2006.00420)). Omni-swarm adds visual drone tracking and map-based localisation ([arXiv](https://arxiv.org/abs/2103.04131)). SaWa-ML (2025) first estimates relative positions from UWB, then corrects each robot's VIO, with adaptive weights ([arXiv](https://arxiv.org/abs/2507.13702)). Inter-ranging work from 2024 plans robot motion to improve ranging geometry ([arXiv](https://arxiv.org/abs/2406.16679)).
- **Failure modes.** UWB modules on every robot; C++/ROS 1 code bases built on VINS.
- **Setup effort.** 10+ hours unless UWB kits are already in hand `[inference]`.

### Radio maps tied to the visual map
- **GP RSSI maps.** GPs learn signal noise and spatial correlation from calibration data and plug into a particle filter as the likelihood ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)). Index them by SLAM poses: the walkthrough gives (pose, scan) pairs. GP-LVM WiFi-SLAM even works without poses, at 3.97 ± 0.59 m ([Ferris et al. 2007](https://ijcai.org/proceedings/2007/399)).
- **Structure-aware maps.** osmAG fits line-of-sight propagation plus wall attenuation, so it generalises to unsurveyed rooms ([arXiv](https://arxiv.org/abs/2508.10144)).
- **Neural radio fields.** NeRF2 trains on RF measurements with a known transmitter position ([arXiv](https://arxiv.org/abs/2305.06118)). WiNeRT (ICLR 2023, Qualcomm) is a neural ray tracer with no public code that I found ([OpenReview](https://openreview.net/forum?id=tPKKXeW33YU)). RF-3DGS and WRF-GS need CUDA. None is practical in days: each needs a GPU, a dense measurement set, and transmitter positions, and none outputs a robot pose `[inference]`.

### Fusion back-ends compared
- **EKF** (FilterPy, robot_localization). Cheapest; one Gaussian. Good when the start pose is known. It breaks on visual aliasing, because a wrong fix drags the single mean away `[inference]`. robot_localization only accepts odometry, IMU, pose and twist messages ([docs](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html)), so raw RSSI needs a separate converter node.
- **Particle filter / MCL.** Holds multiple hypotheses, takes any likelihood (an RSSI fingerprint is not a Gaussian pose), and recovers from kidnapping. 2,000 particles in NumPy is cheap for a 2D state `[inference]`. The Kinect + WiFi system of Alves et al. used a WiFi particle filter to bound a Kinect particle filter, and it restarted localisation when WiFi diverged ([Alves et al. 2020](https://doi.org/10.4114/intartif.vol23iss65pp33-55)).
- **Factor graph** (GTSAM, g2o, Ceres). Best for multi-robot, inter-robot ranges, and AP-position estimation, and it revises the past. It needs good initial guesses, and a wrong data association can make the optimisation fail ([Wi-Closure](https://arxiv.org/abs/2210.01320)).

### Measurement models
- **RSSI fingerprint likelihood (particle filter).** For each AP *a* in the scan: p(z_a | x) = N(z_a; μ_a(x), σ_a²(x) + σ_n²), where μ and σ² come from the GP or the grid ([Ferris et al. 2006](https://www.roboticsproceedings.org/rss02/p39.pdf)). Add a term for APs the map expects but the scan misses; Liu et al. combine RSS with AP detection likelihood for this reason ([arXiv](https://arxiv.org/abs/2110.06541)). Temper the product (raise it to a power below 1), because APs are not independent `[inference]`.
- **Range factor.** From path loss: d̂ = d₀ · 10^((P₀ − RSSI) / (10 n)), with log-normal error; poor indoors. From FTM: r = ‖p − p_AP‖ + b + ε. GTSAM provides `RangeFactor` for this ([gtsam/sam](https://github.com/borglab/gtsam/tree/develop/gtsam/sam)).
- **Absolute pose factor from visual relocalisation.** `PriorFactor<Pose2>` in GTSAM ([gtsam/nonlinear](https://github.com/borglab/gtsam/tree/develop/gtsam/nonlinear)). In a particle filter, use a Gaussian on position and wrapped heading mixed with a uniform outlier term, so that one wrong fix cannot kill every correct particle `[inference]`.
- **Odometry factor.** `BetweenFactor<Pose2>` with covariance proportional to distance travelled ([gtsam/slam](https://github.com/borglab/gtsam/tree/develop/gtsam/slam)). In a particle filter: sample motion noise per particle.

### Multi-robot aspects
- **Shared frame.** If every robot relocalises against the one walkthrough map, all poses share that frame. No map merging is needed `[inference]`.
- **Robots as mobile anchors.** A localised robot running an ESP32 FTM responder or SoftAP becomes a moving anchor for the others, and its position comes from its own filter ([ESP-IDF example](https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md); `[inference]` for the use).
- **Collaborative localisation.** Inter-robot ranges plus a common anchor give the relative transform between robots ([VIR-SLAM](https://arxiv.org/abs/2006.00420)). Radio similarity between robots' fingerprints yields inter-robot loop closures ([Liu et al. 2021](https://arxiv.org/abs/2110.06541)).

### Simulating the radio before hardware
- **Multi-wall model.** L = L_FS + L_c + Σ k_wi · L_wi + k_f · L_f: free-space loss, a constant, per-type wall counts times per-wall loss, and floors ([WinProp MW](https://help.altair.com/winprop/topics/winprop/user_guide/propagation_methods/propgation_models_indoor_mw.htm); the original is the COST 231 final report, which I did not read `[unverified]`). ITU-R P.1238 gives site-general indoor coefficients ([ITU-R P.1238](https://www.itu.int/rec/R-REC-P.1238)).
- **Attach it to MuJoCo.** `mj_ray` returns the nearest geom hit and respects a geom-group mask ([MuJoCo API](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html)). Put walls in their own group, cast from AP to robot, step past each hit, and count the walls. Then sample RSSI = P_tx − L + N(0, σ_shadow²) `[inference]`.
- **Sionna RT.** The `RadioMapSolver` returns a `PlanarRadioMap` of path gain over a grid, from which RSS follows ([Radio map solvers](https://nvlabs.github.io/sionna/rt/api/radio_map_solvers.html)). Scenes are Mitsuba XML, usually authored in Blender ([intro](https://nvlabs.github.io/sionna/rt/tutorials/Introduction.html)). No native MuJoCo bridge exists; published co-simulations use Gazebo or Isaac Sim over ROS ([Isaac Sim demo](https://arxiv.org/abs/2610.08618)). Precompute the map once, save it as a NumPy array, and look it up by MuJoCo pose `[inference]`.

## Recommendation for a 1-3 day hackathon

**Pick: one particle filter per robot, in Python, running on the laptop.** Inputs: odometry (wheel encoders, or VO from the camera), visual relocalisation fixes from the walkthrough map, and RSSI scans scored against a radio map built from the same walkthrough.

Reference design:
- **State:** (x, y, θ) in the walkthrough-map frame; N = 2,000 particles.
- **Rates:** predict on odometry at 10-50 Hz; visual fix at 1-5 Hz; RSSI scan every 1-3 s on ESP32 or Linux `[unverified: depends on chip and channel count]`. Android foreground apps may scan only 4 times per 2 minutes unless the developer option disables throttling ([Android Wi-Fi scan](https://developer.android.com/develop/connectivity/wifi/wifi-scan)).
- **Radio map:** per-AP grid (0.5-1 m cells) of mean and standard deviation, built from walkthrough scans that are timestamp-matched to camera poses. Upgrade to a GP with scikit-learn if time allows `[inference]`.

```python
P = init_uniform_over_free_space(N=2000)             # (x, y, th, w); global start
def on_odometry(d):                                   # 10-50 Hz, d = (dx, dy, dth) in robot frame
    for p in P:
        p.pose = compose(p.pose, d + sample_noise(alpha, d))
        if hits_wall(p.pose): p.w = 0.0
def on_visual_fix(z, sig_xy, sig_th, eps):            # 1-5 Hz, eps ~ 0.1-0.4 outlier prob
    for p in P:
        g = gauss(dist_xy(p, z), sig_xy) * gauss(wrap(p.th - z.th), sig_th)
        p.w *= (1 - eps) * g + eps * UNIFORM          # robust: one bad fix cannot zero all
    update()
def on_rssi_scan(scan):                               # every 1-3 s, scan = {bssid: dBm}
    for p in P:
        ll = 0.0
        for ap, z in scan.items():
            if ap in radio_map:
                mu, var = radio_map.predict(ap, p.x, p.y)
                ll += log_gauss(z, mu, var + SIG_N**2)
        for ap in radio_map.expected_strong(p.x, p.y) - scan.keys():
            ll += LOG_P_MISS
        p.w *= exp(TAU * ll)                          # TAU < 1: APs are correlated
    update()
def update():
    normalise(P)
    if n_eff(P) < N / 2:
        P[:] = systematic_resample(P)                 # filterpy.monte_carlo
    if mean_raw_likelihood_dropped():                 # kidnap / divergence test
        replace_fraction(P, 0.05, sample_from_wifi_only_posterior())
def estimate():
    return weighted_mean_xy(P), circular_mean_th(P), covariance(P)   # covariance = confidence
```

**Failure cases this fusion fixes:**
1. **Visual aliasing.** Identical booths, tables, or corridors produce a confident wrong relocalisation. The RSSI likelihood down-weights the wrong room, as in the vision-only catastrophic errors that WiFi bounded on TIAGO++ ([Ding et al.](https://arxiv.org/abs/2407.14643)).
2. **Kidnapped robot or cold start.** Particles injected from the WiFi-only posterior recover global pose ([Alves et al.](https://doi.org/10.4114/intartif.vol23iss65pp33-55)).
3. **Visual dropout.** Crowds, motion blur, glare, or blank walls stop the fixes. Odometry plus WiFi keeps a bounded estimate.
4. **Odometry drift between fixes.** Every fix or scan pulls the cloud back.
5. **WiFi noise.** People absorb signal and multipath distorts RSSI. Vision supplies the fine pose; WiFi only has to be right to within a room.

**Ranked picks:**
1. Particle filter above: 6-10 hours including the radio map `[inference]`.
2. Add your own 3-4 ESP32-S3 FTM responders at known spots and use a range likelihood (`gauss(‖p − anchor‖ − r, σ≈1-2 m)`). This gives stable anchors that the hackathon cannot reconfigure: 3-6 hours `[inference]`.
3. Multi-robot or offline smoothing: GTSAM in Python with `Pose2`, `BetweenFactor`, `PriorFactor`, `RangeFactor` (pip wheels exist for macOS): 4-8 hours `[inference]`.

**Avoid:** CSI-based systems (ViWiD/WAIS, P2SLAM, WSR, Wi-Closure), because they need special radios. Avoid neural radio fields (GPU and data). Avoid UWB unless kits are already on the table. Avoid a plain EKF as the global localiser, because it cannot hold two hypotheses. Avoid trusting RSSI-to-distance from venue APs (unknown transmit power and positions).

## Open questions

- Code release status for Wi-Closure, rWiFiSLAM, Ding et al. 2024, and Liu et al. radio SLAM: no repository found.
- GPU VRAM needs for NeRF2 and WRF-GS: not stated in their READMEs.
- Real RSSI scan rate on ESP32 and on macOS: not measured here. Can a Mac laptop scan WiFi from Python on current macOS without location-permission friction? `[unverified]`
- How much the crowd and the venue's band steering shift RSSI between the walkthrough and the event: no venue-specific data.
- Typical ITU-R P.1238 distance coefficients and per-wall losses at 2.4/5 GHz: I did not extract the tables, so calibrate σ and n from your own walkthrough scans.
- Whether the venue's APs answer FTM (802.11mc/az): check with the Android WifiRttScan app or an ESP32 scan.
- UWB accuracy figures: not read from a primary vendor datasheet.
