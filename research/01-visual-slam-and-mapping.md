# Visual SLAM and mapping of an indoor venue from camera images

Scope: methods that build a venue map from camera frames, either online (SLAM) or offline from one walkthrough video. Relocalising robots against the finished map is covered elsewhere.

## Summary

- **Fastest usable map: record one walkthrough video and run offline Structure-from-Motion (SfM).** COLMAP installs on a Mac with `brew install colmap` ([install](https://colmap.github.io/install.html)). Since [4.0.0](https://colmap.github.io/changelog.html) it includes the GLOMAP global mapper. hloc, gsplat, OpenSplat and Brush all read its output.
- **Best online dense SLAM: MASt3R-SLAM.** It runs at 15 FPS (frames per second) on an RTX 4090, works without calibration ([paper](https://arxiv.org/abs/2412.12392)) and reaches 0.030 m average ATE (absolute trajectory error) on TUM RGB-D ([Table 1](https://arxiv.org/html/2412.12392)). It needs CUDA and is non-commercial.
- **Monocular ORB-SLAM3 is fragile.** It failed on 6 of 9 TUM RGB-D sequences in that same table. Use it only with an IMU (inertial measurement unit).
- **Feed-forward models (VGGT, π³, MapAnything, Depth Anything 3) cannot hold a 5-10 minute video in GPU memory.** VGGT needs 40.63 GB for 200 frames ([Table 9](https://arxiv.org/html/2503.11651v1)). Use a chunked wrapper instead: VGGT-SLAM 2.0, VGGT-Long or DA3-Streaming.
- **One camera cannot measure metres.** Fix scale with a metric model, an AprilTag, a phone IMU (ARKit/ARCore) or one tape-measured distance.
- **Most learned methods need CUDA.** On Apple Silicon, use COLMAP (CPU), OpenSplat (Metal) and Brush (WebGPU).
- **Map the hall empty and well lit.** Crowds, blank walls, glass and repeated booths break matching.

## Concepts

- **SLAM (Simultaneous Localisation and Mapping).** The robot estimates its pose and builds the map at the same time, live.
- **SfM (Structure-from-Motion).** An offline batch solve for all camera poses plus a sparse 3D point cloud. COLMAP is the reference tool.
- **Pose / 6-DoF.** Position (x, y, z) plus orientation (roll, pitch, yaw).
- **VO / VIO (visual / visual-inertial odometry).** Frame-to-frame motion tracking with no global map. VIO adds an IMU, which supplies metric scale and gravity. ARKit and ARCore are phone VIO systems ([ARCore](https://developers.google.com/ar/develop/fundamentals)).
- **Loop closure.** Recognising a revisited place and pulling the map back into shape. Without it, error (drift) grows.
- **Bundle adjustment (BA).** A joint least-squares refinement of all poses and 3D points.
- **Feed-forward reconstruction.** A network maps N images to depth, point maps and poses in one pass, with no iterative solver.
- **Point map.** An image-shaped array that holds one 3D point per pixel.
- **Scale ambiguity.** A single camera sees identical images in a 10 m room and a 100 m room. Its maps are "up to scale" until something metric fixes them.
- **ATE (absolute trajectory error).** RMS (root-mean-square) distance between the estimated and the true trajectory. Common benchmarks: TUM RGB-D (handheld indoor), EuRoC (drone), ScanNet.
- **Gaussian splatting (3DGS).** A scene made of millions of coloured 3D Gaussians. It renders photo-real views, but it is not a navigation map.
- **MPS (Metal Performance Shaders).** PyTorch's Apple-GPU backend. Code written for CUDA only falls back to slow CPU on a Mac.

## Options

| Name | Year | What it does | Input | Compute | RT / offline | Reported accuracy (benchmark) | License | Code | Paper |
|---|---|---|---|---|---|---|---|---|---|
| ORB-SLAM3 | 2020 | Feature SLAM, multi-map | Mono/stereo/RGB-D ± IMU | CPU | RT | Stereo-inertial 3.6 cm EuRoC, 9 mm TUM-VI room ([abstract](https://arxiv.org/abs/2007.11898)); monocular fails 6/9 TUM RGB-D ([table](https://arxiv.org/html/2412.12392)) | GPL-3.0 | [github](https://github.com/UZ-SLAMLab/ORB_SLAM3) | [arXiv](https://arxiv.org/abs/2007.11898) |
| RTAB-Map | 2019 | Graph SLAM, appearance loop closure; iOS app | RGB-D/stereo/LiDAR | CPU | RT | Not quoted | BSD | [github](https://github.com/introlab/rtabmap) | [JFR](https://doi.org/10.1002/rob.21831) |
| stella_vslam (OpenVSLAM) | 2019 | Feature SLAM; fisheye and 360° cameras | Mono/stereo/RGB-D | CPU | RT | Not quoted | BSD-2-Clause | [github](https://github.com/stella-cv/stella_vslam) | [arXiv](https://arxiv.org/abs/1910.01122) |
| ARKit / ARCore | — | Phone VIO; saved world maps; LiDAR mesh | Camera + IMU | Phone | RT | None published [unverified] | Proprietary | [ARKit](https://developer.apple.com/documentation/arkit/arworldtrackingconfiguration), [ARCore](https://developers.google.com/ar/develop/fundamentals) | — |
| DROID-SLAM | 2021 | Dense learned SLAM | Mono/stereo/RGB-D | NVIDIA ≥11 GB | RT-ish | TUM RGB-D 0.038 m ([table](https://arxiv.org/html/2412.12392)) | BSD-3-Clause | [github](https://github.com/princeton-vl/DROID-SLAM) | [arXiv](https://arxiv.org/abs/2108.10869) |
| DPVO / DPV-SLAM | 2022/2024 | Sparse-patch VO + loop closure | Mono | NVIDIA, 5-7 GB | RT, 1-4× | TUM RGB-D 0.076 m; DPV-SLAM++ 0.054 m ([table](https://arxiv.org/html/2412.12392)) | MIT | [github](https://github.com/princeton-vl/DPVO) | [VO](https://arxiv.org/abs/2208.04726), [SLAM](https://arxiv.org/abs/2408.01654) |
| MASt3R-SLAM | 2024 | Dense SLAM on the MASt3R prior | Mono, calibration optional | NVIDIA, CUDA kernels | RT, 15 FPS | TUM RGB-D 0.030 m calibrated, 0.060 m uncalibrated ([table](https://arxiv.org/html/2412.12392), [DA3](https://github.com/ByteDance-Seed/Depth-Anything-3/blob/main/da3_streaming/README.md)) | CC BY-NC-SA 4.0 | [github](https://github.com/rmurai0610/MASt3R-SLAM) | [arXiv](https://arxiv.org/abs/2412.12392) |
| VGGT-SLAM 2.0 | 2026 | VGGT submaps + factor graph + verified loops | Mono, uncalibrated | NVIDIA; 8.4 FPS on 3090 | RT | TUM RGB-D 4.1 cm ([paper](https://arxiv.org/html/2601.19887v2)) | BSD-2 code; VGGT weights | [github](https://github.com/MIT-SPARK/VGGT-SLAM) | [arXiv](https://arxiv.org/abs/2601.19887) |
| SLAM3R / SLAM3R-V2 | 2024/2026 | Feed-forward dense SLAM; V2 adds loop correction | Mono | NVIDIA | RT, 20+ FPS (v1) | State-of-the-art claims on 7-Scenes, Replica (not extracted) | CC BY-NC-SA 4.0 (v1) | [v1](https://github.com/PKU-VCL-3DV/SLAM3R), [v2](https://github.com/PKU-VCL-3DV/SLAM3R-V2) | [v1](https://arxiv.org/abs/2412.09401), [v2](https://arxiv.org/abs/2612.05911) |
| ScaRF-SLAM | 2026 | Classical SLAM poses + foundation-model mapping | Mono/stereo ± IMU | NVIDIA | RT | ~2 cm per 10 m chunk, own indoor dataset ([abstract](https://arxiv.org/abs/2606.00307)) | GPL-3.0 | [github](https://github.com/ori-drs/ScaRF-SLAM) | [arXiv](https://arxiv.org/abs/2606.00307) |
| DUSt3R / MASt3R (-SfM) | 2023-24 | Pairwise point maps, matching, SfM | Images | NVIDIA | Offline | MASt3R +30% absolute VCRE AUC, Map-free ([abstract](https://arxiv.org/abs/2406.09756)) | CC BY-NC-SA 4.0 | [dust3r](https://github.com/naver/dust3r), [mast3r](https://github.com/naver/mast3r) | [1](https://arxiv.org/abs/2312.14132), [2](https://arxiv.org/abs/2406.09756), [3](https://arxiv.org/abs/2409.19152) |
| VGGT | 2025 | One pass → cameras, depth, points | Images | NVIDIA; 200 frames = 40.63 GB | Offline, seconds | Co3D AUC@30 89.98; commercial checkpoint 90.37 ([README](https://github.com/facebookresearch/vggt)) | Code permissive; original weights non-commercial | [github](https://github.com/facebookresearch/vggt) | [arXiv](https://arxiv.org/abs/2503.11651) |
| VGGT-Ω | 2026 | Scaled VGGT; dynamic scenes | Images/video | NVIDIA; 500 frames = 43.15 GB | Offline | +77% camera accuracy on Sintel vs prior best ([project](https://vggt-omega.github.io/)) | FAIR Noncommercial | [github](https://github.com/facebookresearch/vggt-omega) | [arXiv](https://arxiv.org/abs/2605.15195) |
| MapAnything | 2025 | Metric feed-forward; optional pose/intrinsics/depth input | Images ± geometry | NVIDIA; 2000 views on 140 GB | Offline | No single ATE; multi-view depth on ETH3D/ScanNet++/TAv2 | Apache-2.0 code; CC BY-NC or Apache weights | [github](https://github.com/facebookresearch/map-anything) | [arXiv](https://arxiv.org/abs/2509.13414) |
| π³ / Pi3X | 2025 | Reference-free geometry; Pi3X approx. metric | Images/video | NVIDIA | Offline | ATE 0.031 ScanNet, 0.014 TUM-dynamics ([Table 1](https://arxiv.org/html/2507.13347)) | BSD-3 code; CC BY-NC weights | [github](https://github.com/yyfz/Pi3) | [arXiv](https://arxiv.org/abs/2507.13347) |
| CUT3R | 2025 | Recurrent state, online metric point maps | Video | NVIDIA | Online | ATE 0.094 ScanNet (in [π³ Table 1](https://arxiv.org/html/2507.13347)) | CC BY-NC-SA 4.0 | [github](https://github.com/CUT3R/CUT3R) | [arXiv](https://arxiv.org/abs/2501.12387) |
| Depth Anything 3 + DA3-Streaming | 2025 | Any-view depth + pose; metric Nested model; chunked video | Images/video | NVIDIA; 11.5-28.3 GB streaming | Near-RT, 8.51 FPS (A100) | +44.3% pose vs VGGT ([abstract](https://arxiv.org/abs/2511.10647)); TUM RGB-D 0.087 m streaming ([README](https://github.com/ByteDance-Seed/Depth-Anything-3/blob/main/da3_streaming/README.md)) | Apache-2.0 code; Giant/Large CC BY-NC; Base/Small/Metric Apache | [github](https://github.com/ByteDance-Seed/Depth-Anything-3) | [arXiv](https://arxiv.org/abs/2511.10647) |
| VGGT-Long / Pi-Long | 2025 | Chunk, align, loop-close | Video | NVIDIA 24 GB | Offline, 2.91 FPS (A100) | TUM RGB-D 0.110 m / 0.094 m ([DA3 table](https://github.com/ByteDance-Seed/Depth-Anything-3/blob/main/da3_streaming/README.md)) | Follows VGGT | [github](https://github.com/DengKaiCQ/VGGT-Long) | [arXiv](https://arxiv.org/abs/2507.16443) |
| InfiniteVGGT | 2026 | Streaming VGGT, bounded memory | Video | NVIDIA | Online | Long3D benchmark, ~10,000 frames ([abstract](https://arxiv.org/abs/2601.02281)) | Apache-2.0 | [github](https://github.com/AutoLab-SAI-SJTU/InfiniteVGGT) | [arXiv](https://arxiv.org/abs/2601.02281) |
| COLMAP 4.x + global mapper | 2016/2026 | SfM, dense MVS, meshing | Frames | CPU (Mac); CUDA speeds it up | Offline | ETH3D SLAM Recall@0.1 m 57.9 incremental vs 66.4 GLOMAP; 1115.4 s vs 133.5 s ([Table 1](https://arxiv.org/html/2407.20219v2)) | BSD | [github](https://github.com/colmap/colmap) | [CVPR'16](https://openaccess.thecvf.com/content_cvpr_2016/papers/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.pdf), [GLOMAP](https://arxiv.org/abs/2407.20219) |
| hloc | 2019- | SuperPoint/LightGlue SfM + localisation | Images | CPU or GPU | Offline | Aachen/InLoc results in repo | Apache-2.0 | [github](https://github.com/cvg/Hierarchical-Localization) | [arXiv](https://arxiv.org/abs/1812.03506) |
| nerfstudio splatfacto + gsplat | 2023/2024 | 3DGS from posed images; mesh export | COLMAP poses | NVIDIA | Offline | gsplat: up to 10% less time, 4× less memory than original 3DGS ([abstract](https://arxiv.org/abs/2409.06765)) | Apache-2.0 | [nerfstudio](https://github.com/nerfstudio-project/nerfstudio), [gsplat](https://github.com/nerfstudio-project/gsplat) | [1](https://arxiv.org/abs/2302.04264), [2](https://arxiv.org/abs/2409.06765) |
| MonoGS | 2023 | 3DGS monocular SLAM | Mono/RGB-D | NVIDIA | RT, 3 FPS | See paper | Imperial non-commercial | [github](https://github.com/muskie82/MonoGS) | [arXiv](https://arxiv.org/abs/2312.06741) |
| Photo-SLAM | 2023 | ORB-SLAM3 + photorealistic map | Mono/stereo/RGB-D | NVIDIA incl. Jetson Orin | RT | PSNR 30% higher on Replica ([abstract](https://arxiv.org/abs/2311.16728)) | GPL-3.0 | [github](https://github.com/HuajianUP/Photo-SLAM) | [arXiv](https://arxiv.org/abs/2311.16728) |

## Details

### Classical feature SLAM (ORB-SLAM3, stella_vslam, RTAB-Map)
- **Mechanism.** These systems track ORB (oriented FAST and rotated BRIEF) corners, run BA, and close loops with bag-of-words place recognition. ORB-SLAM3 merges maps after tracking loss ([abstract](https://arxiv.org/abs/2007.11898)).
- **Strengths.** CPU-only, so they suit Raspberry Pi-class robots.
- **Failures.** Monocular mode loses track under fast motion and has no scale. macOS builds hit compiler errors ([#328](https://github.com/UZ-SLAMLab/ORB_SLAM3/issues/328), [#247](https://github.com/UZ-SLAMLab/ORB_SLAM3/issues/247)).
- **Alternatives.** stella_vslam documents a macOS install ([docs](https://stella-cv.readthedocs.io/en/latest/installation.html)). The RTAB-Map iOS app needs a LiDAR iPhone or iPad ([home](https://introlab.github.io/rtabmap/)).
- **Setup.** 3-6 h (estimate).

### Phone as pose source (ARKit / ARCore)
- **Mechanism.** The phone fuses camera feature points with its IMU into a metric 6-DoF pose ([ARCore](https://developers.google.com/ar/develop/fundamentals)).
- **Map reuse.** ARKit saves and reloads an `ARWorldMap` for later sessions ([docs](https://developer.apple.com/documentation/arkit/arworldmap)). LiDAR iPhones produce a mesh, and people occlusion removes people from it ([docs](https://developer.apple.com/documentation/arkit/arworldtrackingconfiguration/scenereconstruction)).
- **Failures.** ARCore warns that a white wall "may not be detected properly" ([ARCore](https://developers.google.com/ar/develop/fundamentals)).
- **Setup.** 4-8 h to write a small app that streams poses over WiFi (estimate).

### Learned dense SLAM
- **DROID-SLAM.** Dense flow plus a BA layer. Needs ≥11 GB and CUDA ([README](https://github.com/princeton-vl/DROID-SLAM)).
- **DPVO.** Sparse patches instead of dense flow. Beats DROID's VO "using a third of the memory while running 3x faster" ([abstract](https://arxiv.org/abs/2208.04726)).
- **MASt3R-SLAM.** Matches MASt3R point maps and runs second-order global optimisation ([abstract](https://arxiv.org/abs/2412.12392)).
  - Input: `.mp4`, an image folder, or a RealSense camera ([README](https://github.com/rmurai0610/MASt3R-SLAM)). A webcam stream needs a custom dataloader (my inference).
  - Limits: pinhole-only training hurts distorted lenses, and the full-resolution decoder is a bottleneck ([§5](https://arxiv.org/html/2412.12392)).
- **VGGT-SLAM 2.0.** Aligns VGGT submaps in a factor graph. Mapped a 4,200 sq ft barn and ran on a Jetson Thor at 3.5 FPS ([paper](https://arxiv.org/html/2601.19887v2)). Ships `main_realtime.py` for RealSense ([repo](https://github.com/MIT-SPARK/VGGT-SLAM)).
- **Setup.** 2-4 h each on CUDA Linux (estimate). Not practical on a Mac.

### Feed-forward models and long-video limits
- **Pairwise models.** DUSt3R regresses pairwise point maps, then aligns them globally ([abstract](https://arxiv.org/abs/2312.14132)). MASt3R-SfM cuts the cost from quadratic to linear in image count ([abstract](https://arxiv.org/abs/2409.19152)).
- **VGGT memory.** VGGT attends across all frames: 11.41 GB for 50 frames, 21.15 GB for 100 (H100, 336×518) ([Table 9](https://arxiv.org/html/2503.11651v1)).
  - The VGGT-SLAM authors cite "about 60 frames on an RTX 4090 with 24 GB" ([paper](https://arxiv.org/html/2601.19887v2)).
  - A May 2026 fix allows "roughly 2-3x more input frames" ([README](https://github.com/facebookresearch/vggt)).
- **Larger budgets.** VGGT-Ω fits 500 frames in 43.15 GB on an A100 ([README](https://github.com/facebookresearch/vggt-omega)). MapAnything fits 2000 views in 140 GB ([README](https://github.com/facebookresearch/map-anything)).
- **The problem size.** A 10-minute video sampled at 2 FPS gives 1,200 frames, which needs chunking.
- **DA3-Streaming.** Ran 11,373 frames in 22 min on an A100 ([README](https://github.com/ByteDance-Seed/Depth-Anything-3/blob/main/da3_streaming/README.md)). At that rate, 1,200 frames take about 2.4 min.
- **Streaming models.** CUT3R and StreamVGGT run causally. InfiniteVGGT targets their "catastrophic drift over long sequences" ([abstract](https://arxiv.org/abs/2601.02281)).
- **Capture tip.** VGGT-Long advises sampling at about 1 FPS to reduce drift ([README](https://github.com/DengKaiCQ/VGGT-Long)).
- **Setup.** 1-2 h for a demo (estimate).

### Offline SfM (COLMAP, GLOMAP, hloc)
- **Matching.** Sequential matching suits video. It matches neighbouring frames, and its vocabulary-tree loop detection auto-downloads a default tree ([tutorial](https://colmap.github.io/tutorial.html)). Exhaustive matching takes "a few hours for hundreds of images" ([tutorial](https://colmap.github.io/tutorial.html)).
- **Global mapper.** It needs good focal-length priors, so run `view_graph_calibrator` first ([CLI](https://colmap.github.io/cli.html)).
- **Runtime.** A 5-10 minute video sampled at 1-2 FPS gives 300-1,200 frames. Expect tens of minutes on a Mac CPU [unverified estimate].
- **hloc.** Swaps SIFT for SuperPoint + LightGlue. It also localises robots against the resulting model ([README](https://github.com/cvg/Hierarchical-Localization)).
- **Setup.** About 1 h (estimate).

### Gaussian splatting
- **Inputs.** Splats train on COLMAP poses. VGGT and MapAnything can export to COLMAP format for gsplat ([VGGT](https://github.com/facebookresearch/vggt), [MapAnything](https://github.com/facebookresearch/map-anything)).
- **Tools.** nerfstudio exports point clouds and meshes ([abstract](https://arxiv.org/abs/2302.04264)) but needs CUDA ([docs](https://docs.nerf.studio/quickstart/installation.html)). On a Mac, use OpenSplat with Metal ([README](https://github.com/pierotofy/OpenSplat), AGPL-3.0) or Brush with WebGPU ([README](https://github.com/ArthurBrussee/brush), Apache-2.0).
- **Value.** Good for MuJoCo visuals. Useless for localisation. Setup: 2-3 h (estimate).

### Getting metric scale
- **IMU.** Visual-inertial ORB-SLAM3 and ARKit/ARCore output metres.
- **Metric models.** MapAnything regresses "a metric scale factor" ([abstract](https://arxiv.org/abs/2509.13414)). DA3-Nested adds a metric depth model ([README](https://github.com/ByteDance-Seed/Depth-Anything-3)). CUT3R outputs metric-scale point maps ([abstract](https://arxiv.org/abs/2501.12387)). Pi3X gives approximate metric scale ([README](https://github.com/yyfz/Pi3)).
- **No scale.** Uncalibrated VGGT is ambiguous up to a 15-DoF projective transform ([abstract](https://arxiv.org/abs/2505.12549)).
- **Markers.** Two [AprilTags](https://github.com/AprilRobotics/apriltag) of known size, or one tape-measured corridor. This is the most reliable option.
- **WiFi.** RTT (round-trip time) ranging "is typically accurate within 1-2 meters" ([Android](https://developer.android.com/develop/connectivity/wifi/wifi-rtt)). That only sanity-checks scale across a large hall.

### Event-venue failure modes
- **Crowds.** Static-scene methods treat moving people as structure. π³ and CUT3R report results on TUM-dynamics ([π³ Table 1](https://arxiv.org/html/2507.13347)), and VGGT accepts masks ([README](https://github.com/facebookresearch/vggt)).
- **Repetition and symmetry.** GLOMAP's rotation averaging collapsed on a symmetric exhibition hall. Repetitive ETH3D sequences reached only 32.7 / 28.5 Recall@0.1 m for GLOMAP / COLMAP ([Table 1](https://arxiv.org/html/2407.20219v2)).
- **Glass.** COLMAP advises avoiding specular surfaces ([tutorial](https://colmap.github.io/tutorial.html)). "Reflective" ETH3D sequences reached only 22.0-26.2 Recall@0.1 m ([Table 1](https://arxiv.org/html/2407.20219v2)).
- **Blank walls.** COLMAP and ARCore both warn about them ([tutorial](https://colmap.github.io/tutorial.html), [ARCore](https://developers.google.com/ar/develop/fundamentals)). Tape up posters or tags.
- **Low light.** Long exposures blur frames. Add light and shoot at high frame rates ([VGGT-Long](https://github.com/DengKaiCQ/VGGT-Long)).

### Apple Silicon vs CUDA
- **Runs on a Mac:**
  - COLMAP via Homebrew ([install](https://colmap.github.io/install.html))
  - OpenSplat
  - Brush
  - stella_vslam
  - ARKit (on an iPhone)
- **Needs CUDA:** DROID-SLAM, DPVO, MASt3R-SLAM (`.cu` kernels), gsplat/nerfstudio, MonoGS, Photo-SLAM.
- **CPU fallback only, no official MPS:** VGGT, VGGT-SLAM, Pi3 and MapAnything. Their code selects only `"cuda"` or `"cpu"` ([VGGT](https://github.com/facebookresearch/vggt), [VGGT-SLAM](https://github.com/MIT-SPARK/VGGT-SLAM), [Pi3](https://github.com/yyfz/Pi3), [MapAnything](https://github.com/facebookresearch/map-anything)). Depth Anything 3 MPS support exists only as a community pull request ([#49](https://github.com/ByteDance-Seed/Depth-Anything-3/issues/49)).

## Recommendation for a 1-3 day hackathon

### Offline (rank 1): COLMAP 4.x with the global mapper
- **Why:** it runs on the Mac, it is BSD-licensed, and its output feeds hloc and the splatting tools.

```bash
brew install colmap ffmpeg
mkdir -p venue/images
ffmpeg -i walk.mp4 -vf "fps=2,scale=1280:-1" venue/images/%05d.jpg
colmap automatic_reconstructor --workspace_path venue --image_path venue/images \
  --data_type VIDEO --mapper GLOBAL --quality MEDIUM
```

- **Flags.** `--data_type VIDEO` and `--mapper GLOBAL` are documented options ([CLI](https://colmap.github.io/cli.html), [changelog](https://colmap.github.io/changelog.html)).
- **Scale.** Rescale the result with a measured distance or AprilTags.
- **GPU fallback (rank 2).** On blank walls, try DA3-Streaming: `bash ./scripts/download_weights.sh`, then `python da3_streaming.py --image_dir venue/images` ([README](https://github.com/ByteDance-Seed/Depth-Anything-3/blob/main/da3_streaming/README.md)).

### Online (rank 1): MASt3R-SLAM on the NVIDIA GPU
- **Why:** it has the best TUM accuracy in this survey and needs no calibration.

```bash
conda create -n mast3r-slam python=3.11 && conda activate mast3r-slam
conda install pytorch==2.5.1 torchvision==0.20.1 torchaudio==2.5.1 pytorch-cuda=12.4 -c pytorch -c nvidia
git clone https://github.com/rmurai0610/MASt3R-SLAM.git --recursive && cd MASt3R-SLAM
pip install -e thirdparty/mast3r && pip install -e thirdparty/in3d && pip install --no-build-isolation -e .
# wget the three checkpoints listed in the README into checkpoints/
python main.py --dataset walk.mp4 --config config/base.yaml
```

- **Source.** All commands come from the [README](https://github.com/rmurai0610/MASt3R-SLAM).
- **Rank 2: VGGT-SLAM 2.0.** Choose it for BSD-2 code.
- **No GPU?** Mount a phone and use ARKit/ARCore poses.

### Avoid
- Monocular ORB-SLAM3 as the primary tracker.
- Raw VGGT or MapAnything on the whole video, which runs out of memory.
- Gaussian-splat SLAM as the localisation map.
- CUDA-only tools on the Mac.
- Mapping while crowds are present.

## Open questions
- **COLMAP runtime.** No primary benchmark of wall-clock time for a 5-10 minute indoor video on Apple Silicon.
- **MPS.** Do VGGT, Pi3, MapAnything and VGGT-SLAM run correctly on PyTorch MPS?
- **Phone accuracy.** ARKit and ARCore drift over a large hall is unpublished.
- **Map reuse.** Can MASt3R-SLAM save a map and relocalise into it later? The README shows no such feature.
- **New results.** SLAM3R-V2 (2026-12-03) and VGGT-SLAM 2.0 lack independent evaluation.
- **DA3-Streaming scale.** Does its default config load a metric checkpoint?
