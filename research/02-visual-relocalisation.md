# 02 — Visual relocalisation: finding a robot's pose in a prebuilt venue map

Scope: methods that take one camera frame and return the robot's pose inside a map that already exists. Researched 2026-12-04. Every number below comes from the linked primary source. Claims I could not check carry `[unverified]`. My own estimates carry `[inference]`.

## Summary

- **Build the map once, then serve poses from one GPU box.** Robots stream JPEG frames over WiFi. A server answers each frame with a pose. Every strong method here needs a PyTorch GPU for good latency, and most need CUDA (NVIDIA). Keep only cheap code on the robots.
- **Primary pick: hloc (Hierarchical Localization).** It does global retrieval, then SuperPoint or ALIKED features, LightGlue matching and PnP (Perspective-n-Point). It is the most documented, Apache-2.0 toolbox, and it already ships MegaLoc retrieval ([hloc README](https://github.com/cvg/Hierarchical-Localization)). Expect about 0.1–0.3 s per query on an NVIDIA GPU and about 1–3 s on a CPU `[inference]` (derivation in the Recommendation).
- **Fallback: AprilTags on walls at surveyed positions.** The detector is a small C library with no dependencies (BSD-2) ([apriltag](https://github.com/AprilRobotics/apriltag)). It needs no map building and runs on a CPU. In a real-image test, 0.167 m tags were detected out to 7.0 m with a 1296×964 camera ([AprilTag 2 paper](https://april.eecs.umich.edu/pdfs/wang2016iros.pdf)).
- **Fast-mapping alternative: scene coordinate regression (ACE family).** ACE turns posed images into a 4 MB map in 5 minutes on one GPU ([ACE paper](https://arxiv.org/abs/2305.14059)). But one ACE map breaks down across many rooms: on the 19-room "i19" scene it gets 5.9% versus 87.0% for GLACE ([GLACE paper](https://arxiv.org/abs/2406.04340)). For a multi-room venue, use GLACE or ACE-G, not plain ACE.
- **Training-free alternative: Reloc3r.** It regresses relative pose to the top-10 retrieved posed images. It needs no training on your scene and takes 15–25 ms per image pair on an RTX 4090 ([Reloc3r paper](https://arxiv.org/abs/2412.08376)). It is less precise: 76% of Indoor-6 frames fall within 25 cm/5°, versus 94–96% for the best map-based methods ([ACE-G paper, Table 1](https://arxiv.org/html/2510.11605)).
- **Use VPR (visual place recognition) for room-level position.** MegaLoc reaches 87.7% Recall@1 on the indoor Baidu Mall dataset. NetVLAD gets 69.0% and SALAD 72.7% ([MegaLoc paper](https://arxiv.org/abs/2502.17237)). This alone answers "which room am I in?" and makes a good prior for WiFi fusion.
- **Licences matter only if the project goes commercial.** ACE, ACE0, GLACE, ACE-G, Reloc3r, MASt3R and the SuperPoint/SuperGlue weights are all non-commercial. LightGlue+ALIKED, RoMa, MegaLoc, BoQ and AprilTag are permissive.
- **Plan for a scale and frame alignment step.** Monocular maps have arbitrary scale and orientation. Measure 3+ known floor points (or tag positions) once and fit a similarity transform before you project poses onto the floor plan.

## Concepts

**6-DoF pose.** Six degrees of freedom: three for position (x, y, z) and three for orientation (roll, pitch, yaw). A relocaliser outputs a rotation R and a translation t that relate the camera to the map frame.

**Map frame.** The coordinate system the map was built in. In COLMAP-style maps, its origin, orientation and (for monocular video) scale are arbitrary. You must align it to your floor plan yourself.

**Visual relocalisation.** Estimating the 6-DoF pose of one new image against an existing map. It differs from SLAM (Simultaneous Localisation and Mapping), which builds the map and tracks the camera at the same time.

**VPR (visual place recognition) / image retrieval.** Each image is compressed into one global descriptor vector. The system then finds the most similar mapped images. The result is a coarse location (the nearest mapped image), not a precise pose.

**SfM (Structure-from-Motion).** Reconstructs 3D points and camera poses from many overlapping photos. COLMAP is the standard tool. hloc uses it to triangulate its map ([hloc README](https://github.com/cvg/Hierarchical-Localization)).

**Local features and matchers.** A detector finds distinctive pixels (keypoints, e.g. SuperPoint), and a matcher pairs them across images (e.g. LightGlue). "Dense" or "detector-free" matchers (LoFTR, RoMa) match pixel grids directly.

**PnP + RANSAC.** Perspective-n-Point solves the camera pose from 2D pixels matched to known 3D points. RANSAC (Random Sample Consensus) repeats this on random subsets to reject wrong matches.

**SCR (scene coordinate regression).** A network learns to predict, for each image patch, its 3D coordinate in the map. PnP+RANSAC then turns those 2D-3D pairs into a pose. The "map" is the network weights.

**Relative pose regression.** A network looks at two images and directly outputs their relative rotation and translation. Combine several such pairs with posed database images and you get an absolute pose.

**Accuracy metrics.** "% within 5 cm, 5°" is the share of query frames whose position error is under 5 cm and whose rotation error is under 5°. "Recall@1" (R@1) is the share of queries whose top retrieved image is from the correct place.

**Camera intrinsics.** Focal length and principal point in pixels (fx, fy, cx, cy), plus lens distortion. Every pose method and every tag detector needs them. Calibrate each robot camera once with a checkerboard.

**Fiducial marker.** A printed black-and-white square that encodes an ID (AprilTag, ArUco). With a known size and known intrinsics, one detection gives the camera pose relative to the tag.

## Options

Accuracy cells quote the paper's own metric and dataset. "Mapping" means scene-specific preparation time.

| Name | Year | What it does | Input sensors | Compute | Real-time / offline | Reported accuracy (benchmark) | License | Code | Paper |
|---|---|---|---|---|---|---|---|---|---|
| hloc (SuperPoint+SuperGlue/LightGlue, NetVLAD/MegaLoc) | 2019, maintained 2026 | Retrieval → local matching → PnP against a COLMAP map | Mono RGB, intrinsics | CPU works; NVIDIA GPU recommended; Mac defaults to CPU ([code](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/extract_features.py)) | Mapping offline; query ~0.1–0.3 s GPU `[inference]` | SP+SG, NetVLAD top-40: InLoc DUC1 46.5/65.7/78.3%, DUC2 52.7/72.5/79.4% ([README](https://github.com/cvg/Hierarchical-Localization)); 7-Scenes 95.7% within 5 cm/5° ([GLACE Tab. 1](https://arxiv.org/abs/2406.04340)) | Apache-2.0; SuperPoint/SuperGlue weights non-commercial | [GitHub](https://github.com/cvg/Hierarchical-Localization) | [arXiv 1812.03506](https://arxiv.org/abs/1812.03506) |
| LightGlue | 2023 | Fast sparse matcher (SuperGlue successor) | Keypoints from SuperPoint/ALIKED/DISK | RTX 3080: 150 FPS @1024 kpts; i7-10700K CPU: 20 FPS @512 kpts ([README](https://github.com/cvg/LightGlue)) | Real-time matcher | Speed only quoted here | Apache-2.0 (SuperPoint restrictive; ALIKED BSD-3) | [GitHub](https://github.com/cvg/LightGlue) | [arXiv 2306.13643](https://arxiv.org/abs/2306.13643) |
| LoFTR / Efficient LoFTR | 2021 / 2024 | Detector-free semi-dense matcher | Image pairs | NVIDIA GPU; Efficient LoFTR 40 ms/pair on RTX 4090 | Near real-time | Efficient LoFTR ScanNet1500 AUC@5 19.20 ([Reloc3r Tab. 3](https://arxiv.org/abs/2412.08376)) | Apache-2.0 (LoFTR) | [LoFTR](https://github.com/zju3dv/LoFTR), [EfficientLoFTR](https://github.com/zju3dv/EfficientLoFTR) | [2104.00680](https://arxiv.org/abs/2104.00680), [2403.04765](https://arxiv.org/abs/2403.04765) |
| RoMa | 2023 | Dense matcher on DINOv2 features | Image pairs | NVIDIA GPU; 300 ms/pair on RTX 4090 | Offline / slow | ScanNet1500 AUC@5 28.90 ([Reloc3r Tab. 3](https://arxiv.org/abs/2412.08376)) | MIT (DINOv2 Apache-2.0) | [GitHub](https://github.com/Parskatt/RoMa) | [arXiv 2305.15404](https://arxiv.org/abs/2305.15404) |
| MASt3R (+ `visloc.py`) | 2024 | 3D-aware dense matching; retrieval+matching+PnP localisation | Image pairs | NVIDIA GPU; 294 ms/pair on RTX 4090 | Offline / slow | Indoor-6: 94% within 25 cm/5°, median 2.5 cm; mapping 5–10 h, ~5 GB ([ACE-G Tab. 1](https://arxiv.org/html/2510.11605)) | CC BY-NC-SA 4.0 | [GitHub](https://github.com/naver/mast3r) | [arXiv 2406.09756](https://arxiv.org/abs/2406.09756) |
| ACE | 2023 | Scene coordinate regression, 4 MB map | Posed RGB for mapping; mono RGB query | NVIDIA GPU (tested on T4) | 5 min mapping; query real-time-class `[inference]` | 7-Scenes 97.1% within 5 cm/5° ([paper](https://arxiv.org/abs/2305.14059)); Indoor-6 70% within 25 cm/5° ([ACE-G](https://arxiv.org/html/2510.11605)) | Niantic non-commercial | [GitHub](https://github.com/nianticlabs/ace) | [arXiv 2305.14059](https://arxiv.org/abs/2305.14059) |
| ACE0 (ACE Zero) | 2024 | SfM by repeated ACE relocalisation; no input poses | Unposed RGB video/images | NVIDIA GPU, 16 GB used in paper | Offline mapping | 7-Scenes all frames: ~1 h average vs 38 h for default COLMAP, comparable pose quality ([paper Tab. 1](https://arxiv.org/abs/2404.14351)) | Niantic non-commercial | [GitHub](https://github.com/nianticlabs/acezero) | [arXiv 2404.14351](https://arxiv.org/abs/2404.14351) |
| GLACE | 2024 | SCR that scales to large scenes without ensembles | Posed RGB; mono query | NVIDIA GPU | Offline mapping (25 min in ACE-G's comparison) | i19 (19 rooms): 87.0% (D-SLAM GT) / 93.4% (SfM GT) within 5 cm/5°, 9 MB ([paper](https://arxiv.org/abs/2406.04340)); Indoor-6 93% within 25 cm/5° | Niantic ACE non-commercial licence | [GitHub](https://github.com/cvg/glace) | [arXiv 2406.04340](https://arxiv.org/abs/2406.04340) |
| ACE-G | 2025 | Pre-trained transformer + scene-specific map code | Posed RGB; mono query | NVIDIA GPU; demo needs 21 GB VRAM by default ([README](https://github.com/nianticspatial/ace-g)) | 5 or 25 min mapping | Indoor-6: 95% (5 min) / 96% (25 min) within 25 cm/5° ([paper Tab. 1](https://arxiv.org/html/2510.11605)) | Niantic Spatial non-commercial | [GitHub](https://github.com/nianticspatial/ace-g) | [arXiv 2510.11605](https://arxiv.org/abs/2510.11605) |
| Reloc3r | 2024 (CVPR 2025) | Relative pose regression + motion averaging; no scene training | Posed database images + mono query | NVIDIA GPU; 15 ms (224 px) / 25 ms (512 px) per pair, RTX 4090 | Real-time | 7-Scenes (unseen) median 0.04 m / 1.02°; Indoor-6 76% within 25 cm/5°, median 9 cm ([ACE-G](https://arxiv.org/html/2510.11605)) | CC BY-NC-SA 4.0 | [GitHub](https://github.com/ffrivera0/reloc3r) | [arXiv 2412.08376](https://arxiv.org/abs/2412.08376) |
| VGGT / Reloc-VGGT | 2025 | Feed-forward multi-view camera + geometry; Reloc-VGGT adds early-fusion relocalisation | Mono RGB frames | VGGT: 10 frames in 0.14 s, 3.63 GB on H100 ([paper Tab. 9](https://arxiv.org/abs/2503.11651)) | Seconds-scale | Reloc-VGGT: no released code to verify; numbers not quoted | VGGT Licence v1 (commercial checkpoint on application); Reloc-VGGT none | [vggt](https://github.com/facebookresearch/vggt), [Reloc-VGGT (empty)](https://github.com/dtc111111/Reloc-VGGT) | [2503.11651](https://arxiv.org/abs/2503.11651), [2512.21883](https://arxiv.org/abs/2512.21883) |
| Map-free Relocalisation | 2022 | Benchmark: metric pose from a single reference image | One reference + query | Depends on method | — | 655 places; MASt3R +30% absolute VCRE AUC over prior best ([MASt3R abstract](https://arxiv.org/abs/2406.09756)) | Niantic non-commercial | [GitHub](https://github.com/nianticlabs/map-free-reloc) | [arXiv 2210.05494](https://arxiv.org/abs/2210.05494) |
| NetVLAD | 2016 | Classic CNN global descriptor (VPR baseline) | Mono RGB | CPU/GPU | Real-time | Baidu Mall R@1 69.0 ([MegaLoc Tab. 1](https://arxiv.org/abs/2502.17237)) | `[unverified]` | [GitHub](https://github.com/Relja/netvlad) (also in hloc) | [arXiv 1511.07247](https://arxiv.org/abs/1511.07247) |
| AnyLoc | 2023 | DINOv2 features + unsupervised aggregation, no VPR training | Mono RGB | NVIDIA GPU; 49,152-D descriptor | Real-time-class | Baidu Mall R@1 75.6 ([MegaLoc Tab. 1](https://arxiv.org/abs/2502.17237)) | BSD-3-Clause | [GitHub](https://github.com/AnyLoc/AnyLoc) | [arXiv 2308.00688](https://arxiv.org/abs/2308.00688) |
| SALAD | 2024 | DINOv2 + optimal-transport aggregation | Mono RGB | GPU; 8,448-D | Real-time-class | Baidu Mall R@1 72.7 ([MegaLoc Tab. 1](https://arxiv.org/abs/2502.17237)) | GPL-3.0 | [GitHub](https://github.com/serizba/salad) | [arXiv 2311.15937](https://arxiv.org/abs/2311.15937) |
| BoQ | 2024 | Learnable global queries via cross-attention | Mono RGB | GPU | Real-time-class | DINOv2-BoQ MSLS-val R@1 93.8, Pitts30k R@1 93.7 ([paper](https://arxiv.org/html/2405.07364v3)) | MIT | [GitHub](https://github.com/amaralibey/Bag-of-Queries) | [arXiv 2405.07364](https://arxiv.org/abs/2405.07364) |
| MegaLoc | 2025 | One retrieval model trained on 5 datasets incl. ScanNet | Mono RGB (322×322) | GPU; 228M params, 8,448-D | Real-time-class | Baidu Mall R@1 87.7 / R@10 98.0 ([paper](https://arxiv.org/abs/2502.17237)) | MIT | [GitHub](https://github.com/gmberton/MegaLoc) | [arXiv 2502.17237](https://arxiv.org/abs/2502.17237) |
| ORB-SLAM3 (localisation mode + saved Atlas) | 2020/2021 | Feature SLAM; can freeze mapping and relocalise in a loaded map | Mono, stereo, RGB-D, ± IMU | CPU | Real-time | Not a relocalisation benchmark; see paper | GPL-3.0 | [GitHub](https://github.com/UZ-SLAMLab/ORB_SLAM3) | [arXiv 2007.11898](https://arxiv.org/abs/2007.11898) |
| RTAB-Map (localisation mode) | 2019 | Graph SLAM with bag-of-words loop closure; `Mem/IncrementalMemory=false` | RGB-D, stereo, lidar (no mono path documented) | CPU | Real-time | Not quoted | BSD-style ([LICENSE](https://github.com/introlab/rtabmap/blob/master/LICENSE)) | [GitHub](https://github.com/introlab/rtabmap) | [arXiv 2301.00050](https://arxiv.org/abs/2301.00050) |
| Multi-robot SLAM: CCM-SLAM, COVINS(-G), Swarm-SLAM, Kimera-Multi | 2019–2023 | Shared map across robots | CCM: mono; COVINS: visual-inertial; Swarm: inertial/lidar/stereo/RGB-D; Kimera-Multi: visual-inertial | CPU + ROS | Real-time | Not quoted | CCM/COVINS GPLv3; Swarm-SLAM MIT; Kimera-Multi `[unverified]` | [ccm_slam](https://github.com/VIS4ROB-lab/ccm_slam), [covins](https://github.com/VIS4ROB-lab/covins), [Swarm-SLAM](https://github.com/MISTLab/Swarm-SLAM), [Kimera-Multi](https://github.com/MIT-SPARK/Kimera-Multi) | [CCM](https://www.research-collection.ethz.ch/handle/20.500.11850/313259), [2108.05756](https://arxiv.org/abs/2108.05756), [2301.06230](https://arxiv.org/abs/2301.06230), [2106.14386](https://arxiv.org/abs/2106.14386) |
| AprilTag 3 | 2011–2019 | Fiducial tag detection + pose | Mono RGB/grey, intrinsics, tag size | CPU only | Real-time | 0.167 m tag detected 0.6–7.0 m at 1296×964 ([AprilTag 2](https://april.eecs.umich.edu/pdfs/wang2016iros.pdf)); synthetic 50 mm tag: ~0.1° rotation error, detected to 1.5 m ([FMAC](https://arxiv.org/abs/2601.07723)) | BSD-2-Clause | [GitHub](https://github.com/AprilRobotics/apriltag) | [AprilTag 2 PDF](https://april.eecs.umich.edu/pdfs/wang2016iros.pdf) |
| ArUco (OpenCV `objdetect`) | 2014 | Fiducial tags in OpenCV | Mono RGB/grey | CPU only | Real-time | Synthetic 50 mm tag: 100% detection, most accurate at 500–900 mm depth ([FMAC](https://arxiv.org/abs/2601.07723)) | Apache-2.0 (OpenCV ≥4.5) | [OpenCV tutorial](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html) | [FMAC comparison](https://arxiv.org/abs/2601.07723) |

## Details

### hloc with LightGlue (structure-based)

**Mechanism.** At mapping time, hloc extracts local features from the walkthrough frames, matches covisible pairs, and triangulates a COLMAP model. At query time it retrieves similar database images (NetVLAD, AP-GeM, OpenIBL or MegaLoc), matches the query to them, and solves PnP ([README](https://github.com/cvg/Hierarchical-Localization)).

**Strengths.** It has the best-documented pipeline. It is modular, so you can swap retrieval and matchers. The map is an inspectable point cloud. It is accurate indoors: 95.7% of 7-Scenes frames fall within 5 cm/5° ([GLACE Table 1](https://arxiv.org/abs/2406.04340)).

**Failure modes.** It struggles on textureless walls, repeated booths and big lighting changes; InLoc indoor recall is only 46.5% at the tightest threshold ([README](https://github.com/cvg/Hierarchical-Localization)). Maps are large: about 2 GB for 7-Scenes ([GLACE Table 1](https://arxiv.org/abs/2406.04340)). On a Mac, hloc picks CUDA or CPU only ([extract_features.py](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/extract_features.py)). An open, unmerged pull request reports a 19.8× speed-up from enabling Apple's MPS (Metal Performance Shaders) backend on an M2 Max (0.26 → 12.5 images/s) ([PR #494](https://github.com/cvg/Hierarchical-Localization/pull/494)).

**Licence trap.** SuperPoint weights are restrictive ([LightGlue README](https://github.com/cvg/LightGlue)). Use ALIKED+LightGlue for a permissive stack.

**Setup effort.** 4–8 h for a beginner, including a COLMAP map of a few hundred frames `[inference]`.

### Dense and 3D matchers (LoFTR, RoMa, MASt3R)

These matchers find correspondences where sparse keypoints fail, for example on weak texture. The cost is speed. On one RTX 4090, Efficient LoFTR takes 40 ms per pair, RoMa 300 ms and MASt3R 294 ms ([Reloc3r Table 3](https://arxiv.org/abs/2412.08376)). With top-10 retrieval, that is 0.4–3 s per query `[inference]`. MASt3R is very accurate (94% within 25 cm/5° on Indoor-6), but ACE-G reports its mapping at 5–10 h and about 5 GB ([ACE-G Table 1](https://arxiv.org/html/2510.11605)). Use these to rescue hard queries offline, not for live robot control. Setup: 3–6 h `[inference]`.

### ACE, ACE0, GLACE, ACE-G (scene coordinate regression)

**Mechanism.** A frozen, scene-agnostic CNN (convolutional neural network) backbone feeds a small scene-specific MLP (multi-layer perceptron) head. The head predicts 3D coordinates for each patch, and RANSAC-PnP turns them into a pose. ACE trains this head from posed RGB in 5 minutes into 4 MB ([ACE paper](https://arxiv.org/abs/2305.14059)). Its project page shows usable results after only 10 seconds of training ([ACE page](https://nianticlabs.github.io/ace/)). ACE0 removes the need for input poses: it reconstructs a video by repeated relocalisation, averaging about 1 h on 7-Scenes against 38 h for default COLMAP ([ACE0 Table 1](https://arxiv.org/abs/2404.14351)). It can then relocalise query frames, and its poses are "only approximately metric" ([ACE0 README](https://github.com/nianticlabs/acezero)).

**Inference speed.** The ACE paper gives no per-query time. DSAC*, whose backbone and pose solver ACE reuses, reports 75 ms per frame on an old Tesla K80 ([DSAC* paper](https://arxiv.org/abs/2002.12324)). ACE-SLAM, which builds on ACE features, localises a frame end-to-end in 11 ms ([ACE-SLAM](https://arxiv.org/abs/2512.14032)). Expect tens of milliseconds on a modern GPU `[inference]`.

**Failure modes.** One ACE head is too small for many rooms. On the integrated 12- and 19-room scenes, a single ACE scores 10.3% and 5.9% within 5 cm/5°. A 19-model ensemble scores 99.3%/90.9%, and GLACE scores 99.1%/87.0% with one 9 MB model ([GLACE Table 2](https://arxiv.org/abs/2406.04340)). Plain SCR also overfits to mapping-time conditions. ACE-G targets this and lifts Indoor-6 from 70% (ACE) to 95–96% ([ACE-G Table 1](https://arxiv.org/html/2510.11605)). The code is CUDA-only in practice: tested on a T4/V100 ([ACE](https://github.com/nianticlabs/ace), [ACE0](https://github.com/nianticlabs/acezero)), and ACE-G's demo needs 21 GB VRAM by default ([ACE-G README](https://github.com/nianticspatial/ace-g)).

**Setup effort.** 3–6 h on a Linux NVIDIA box. On a Mac it is impractical `[inference]`.

### Reloc3r and other feed-forward relocalisers

**Mechanism.** Reloc3r retrieves the top-10 database images with NetVLAD. A ViT (vision transformer) network regresses the relative pose to each one. Rotation averaging and camera-centre triangulation then give a metric absolute pose ([paper](https://arxiv.org/abs/2412.08376)). It trains on about 8 million pairs and never trains on your venue.

**Speed.** Each pair takes 15 ms (224 px) or 25 ms (512 px) on an RTX 4090 ([Table 3](https://arxiv.org/abs/2412.08376)). The README reports 40 FPS with fp16 ([README](https://github.com/ffrivera0/reloc3r)). Ten pairs therefore cost about 0.15–0.25 s per query `[inference]`.

**Accuracy.** On 7-Scenes, never seen in training, the median error is 0.04 m and 1.02°. On Indoor-6, 76% of frames fall within 25 cm/5°, with a median error of 9 cm ([ACE-G Table 1](https://arxiv.org/html/2510.11605)).

**VGGT.** VGGT predicts cameras for 10 frames in 0.14 s on an H100 ([paper](https://arxiv.org/abs/2503.11651)), but it does not localise against a fixed map by itself. Reloc-VGGT promises that, yet its repository is empty and the paper says code comes "upon acceptance" ([paper](https://arxiv.org/abs/2512.21883)).

**Map-free relocalisation.** This benchmark covers the extreme case of one reference image per place ([paper](https://arxiv.org/abs/2210.05494)). It is useful if a robot has only a single photo of a target spot.

Setup: 2–4 h for Reloc3r, reusing the hloc database poses `[inference]`.

### VPR for room-level position

Global descriptors give "nearest mapped image" in a few milliseconds per query on a GPU `[unverified]`. Label each database image with its room, then take a majority vote over the top-k results. MegaLoc is the strongest indoor model in its own comparison: 87.7% Baidu Mall R@1, against 75.6% for AnyLoc, 72.7% for SALAD and 69.0% for NetVLAD ([MegaLoc Table 1](https://arxiv.org/abs/2502.17237)). It also loads with one `torch.hub` call ([README](https://github.com/gmberton/MegaLoc)). Its authors warn that it is heavy for edge devices (228M parameters versus 11M for ResNet-18 CosPlace) ([paper](https://arxiv.org/abs/2502.17237)). Setup: 1–2 h.

### Relocalisation inside SLAM systems

**ORB-SLAM3.** Version 1.0 (December 2021) added map load and save ([Changelog](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/Changelog.md)). You set `System.LoadAtlasFromFile` / `System.SaveAtlasToFile` in the YAML config ([example](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/Examples/Monocular/EuRoC.yaml)). Then toggle "Localization Mode" in the viewer, which calls `ActivateLocalizationMode()` ([Viewer.cc](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/src/Viewer.cc)). It runs on a CPU and supports monocular cameras. However, a monocular map has arbitrary scale, and the C++/Pangolin build is fiddly.

**RTAB-Map.** Setting `Mem/IncrementalMemory=false` switches to localisation mode ([parameters](https://introlab.github.io/rtabmap/api/latest/parameters.html)). The robot is placed on the map at the first loop closure ([ROS 2 doc](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/doc/rtabmap.md)). Its documented inputs are RGB-D, stereo and lidar, so it does not fit a monocular-only robot.

**Multi-robot SLAM.** CCM-SLAM is centralised and monocular ([repo](https://github.com/VIS4ROB-lab/ccm_slam)). COVINS needs visual-inertial input ([repo](https://github.com/VIS4ROB-lab/covins)). Swarm-SLAM supports inertial, lidar, stereo and RGB-D ([paper](https://arxiv.org/abs/2301.06230)). Kimera-Multi uses visual-inertial sensors ([paper](https://arxiv.org/abs/2106.14386)). All are ROS research stacks. Setup: 1–3 days each `[inference]`. Avoid them for this hackathon. A shared prebuilt map on a server already gives every robot the same frame.

### Fiducial markers (AprilTag, ArUco)

**Mechanism.** The detector finds quads, decodes their bits, then solves the tag pose from 4 corners using the tag size and the camera intrinsics ([AprilTag user guide](https://github.com/AprilRobotics/apriltag/wiki/AprilTag-User-Guide)). AprilTag 3 has a detector more than 2× faster than AprilTag 2 and recommends `tagStandard41h12` ([README](https://github.com/AprilRobotics/apriltag)).

**Range versus size.** Detection range grows linearly with tag size and with focal length in pixels (pinhole geometry: pixels across the tag ≈ f·s/d). Halving resolution therefore roughly halves range `[inference]`. Measured data:

- **AprilTag 2, real images:** 0.167 m tags detected from 0.6 to 7.0 m with a 1296×964 camera ([paper](https://april.eecs.umich.edu/pdfs/wang2016iros.pdf)).
- **Original AprilTag, synthetic:** reliable detection to 50 m in 400×400 images with f = 400 px. The tag size is not given in the text I extracted ([paper](https://april.eecs.umich.edu/pdfs/olson2010tags.pdf)).
- **FMAC 2026 study, synthetic:** 50 mm tags rendered with Logitech C270 parameters. AprilTag detected them out to 1.5 m, with rotation errors around 0.1°. ArUco detected 100% but was most accurate between 500 and 900 mm ([FMAC](https://arxiv.org/abs/2601.07723)).

Scaling the AprilTag 2 result, a 640×480 camera with the same field of view should detect a 0.17 m tag to about 3.5 m, and a 0.30 m tag to about 6 m `[inference]`.

**Failure modes.** Tags fail under motion blur, oblique angles and occlusion. They give no position when no tag is in view. Setup: 2–3 h including printing and surveying tag poses.

### Low-resolution cameras (ESP32-CAM, 640×480 webcams)

- The ESP32-CAM's usual OV2640 sensor tops out at 1600×1200 ([esp32-camera](https://github.com/espressif/esp32-camera)). Stream throughput at that size is low `[unverified]`. Plan for VGA (640×480) JPEG.
- **Barely affected by VGA.** ACE tests at a 480 px image height by default ([test_ace.py](https://github.com/nianticlabs/ace/blob/main/test_ace.py)). MegaLoc resizes to 322×322 ([paper](https://arxiv.org/abs/2502.17237)). Reloc3r-224 runs at 224×224 ([paper](https://arxiv.org/abs/2412.08376)).
- **Degrades.** Sparse-keypoint pipelines are tuned for 1024–1600 px images (hloc `superpoint_aachen` resizes to 1024 px; `superpoint_max` to 1600 px; [config](https://github.com/cvg/Hierarchical-Localization/blob/master/hloc/extract_features.py)). Expect fewer keypoints, fewer inliers and worse far-range accuracy at VGA `[inference]`. Fiducial range also drops linearly, as shown above.
- **Hurts every method.** Rolling-shutter blur, auto-exposure jumps and JPEG artefacts on cheap modules degrade all methods `[unverified]`. Mount cameras rigidly and lock exposure if the driver allows.
- **Keep the map camera consistent.** Map with a phone video but query with a different camera, and you add a domain gap. Re-calibrate intrinsics per robot camera and resize consistently.

### From 6-DoF pose to a floor-plan position and heading

1. **Get camera-to-map.** COLMAP stores world-to-camera (R, t). The camera centre is C = −Rᵀt ([COLMAP format](https://colmap.github.io/format.html)). The camera's forward axis in the map is the third row of R (the optical axis is z).
2. **Align the map to the floor.** Monocular and ACE0 maps are in an arbitrary frame and scale ([ACE0 README](https://github.com/nianticlabs/acezero)). Fit a similarity transform (scale s, rotation Q, offset o) from 3+ surveyed points, such as tag centres or floor marks, to floor-plan coordinates (X, Y, Z-up). Then compute p = s·Q·C + o.
3. **Flatten.** The floor position is (pₓ, p_y). For heading, rotate the forward vector by Q, drop the vertical component, and take ψ = atan2(f_y, f_x). Add the fixed camera-to-robot yaw offset.
4. **Sanity-gate.** Reject poses whose height p_z differs from the mounted camera height by more than ~0.3 m, or whose roll/pitch is far from the mount angle. Also reject poses with too few PnP inliers `[inference]`. Pass the inlier count to the fusion filter as a confidence value.

## Recommendation for a 1-3 day hackathon

1. **Primary: hloc on an NVIDIA GPU server, with MegaLoc retrieval + ALIKED (or SuperPoint) + LightGlue.**
   - **Why.** It is the most mature and debuggable stack, works from a hand-recorded walkthrough via COLMAP, tolerates multi-room scale, and outputs inliers you can use as confidence. The licence is clean if you avoid SuperPoint.
   - **Expected latency per query** (top-5 retrieval, 1024 keypoints) `[inference]`:
     - NVIDIA GPU: about 0.1–0.3 s. LightGlue runs 150 FPS at 1024 kpts on an RTX 3080 ([README](https://github.com/cvg/LightGlue)), plus feature extraction, PnP and network transfer.
     - CPU: about 1–3 s. LightGlue runs 20 FPS at 512 kpts on an i7 ([README](https://github.com/cvg/LightGlue)).
     - Apple Silicon with MPS patched in: somewhere in between, around 80 ms per image for extraction+matching in the M2 Max report ([PR #494](https://github.com/cvg/Hierarchical-Localization/pull/494)).
   - **How to use it.** Run it at 1–3 Hz and let wheel odometry and WiFi fusion carry the pose between fixes.
2. **Fallback: AprilTag 3 (`tagStandard41h12` or `36h11`).** Print tags at 0.2–0.3 m. Place them at doorways and room centres, and survey their floor-plan poses. Detection runs on a CPU in tens of milliseconds at VGA `[inference]`. The original Java detector already ran at 30 fps on VGA images on a 2.6 GHz Core 2 ([AprilTag paper](https://april.eecs.umich.edu/pdfs/olson2010tags.pdf)). Tags also give you the ground truth for step 2 of the flattening procedure.
3. **Room-level prior: MegaLoc alone** (already inside step 1). Use it when hloc fails PnP: report "room only".
4. **If you have an NVIDIA GPU with ≥16 GB and want minutes-scale mapping:**
   - **ACE0 → GLACE/ACE-G.** Map the walkthrough video with ACE0 (about 1 h). Then train GLACE or ACE-G (≤25 min) on its poses. Expect tens of milliseconds per query `[inference]`. This is non-commercial only.
5. **If mapping time runs out:** use Reloc3r over the hloc database poses. Expect about 0.15–0.25 s per query on an RTX 4090 and roughly decimetre accuracy.

**Avoid:**
- plain single-head ACE for the whole venue (it collapses across many rooms);
- RoMa or MASt3R in the live loop (300 ms per pair);
- Reloc-VGGT (no code);
- RTAB-Map with a monocular camera;
- multi-robot SLAM stacks (CCM-SLAM, COVINS, Swarm-SLAM, Kimera-Multi), which cost days of ROS integration;
- running heavy models on ESP32 or Raspberry Pi boards.

## Open questions

- No primary source gives per-query ACE/GLACE latency on current GPUs or on Apple Silicon. The figures above are inferred from DSAC* (K80) and ACE-SLAM.
- I found no official Apple Silicon (MPS) benchmarks for hloc, LightGlue, Reloc3r or MegaLoc. The only number comes from an unmerged community PR.
- I could not verify the InLoc threshold definitions behind hloc's 46.5/65.7/78.3 figures from the benchmark site. They are commonly (0.25 m, 0.5 m, 1 m at 10°) `[unverified]`.
- I could not verify the NetVLAD (Relja/netvlad) and Kimera-Multi licences from their repositories.
- I could not access the Kalaitzakis et al. 2021 fiducial comparison (paywalled). Real-world AprilTag/ArUco error-versus-distance numbers at 640×480 remain unverified.
- I could not verify the stable ESP32-CAM frame rate at each resolution over WiFi.
- I could not extract MASt3R's exact Map-free VCRE AUC value from the paper; only the "+30% absolute" claim from the abstract is quoted.
