# Hardware fit: Sipeed MaixCAM2

Researched 2026-12-04. Every fact below comes from Sipeed documentation. The board at 10.15.125.1 did not answer ping or SSH from this Mac during the research, so nothing was checked on the board itself. `[inference]` marks a design conclusion drawn from cited facts. `[unverified]` marks a claim with no primary source or no test.

## Summary

- **The MaixCAM2 is the missing robot camera, and also the robot computer.** One board has a camera, Linux, WiFi, a motion sensor and pins for a motor driver ([hardware page](https://wiki.sipeed.com/hardware/en/maixcam/maixcam2.html)). Two boards give two robots `[inference]`.
- **Record the walkthrough with a MaixCAM2.** The map and the robots then share one lens and one image style. This removes the "robot camera differs from the mapping camera" risk in the guide `[inference]`.
- **Keep the heavy matching on the AMD Halo.** The board's accelerator needs models quantised to INT8 and converted with Pulsar2 ([converter guide](https://wiki.sipeed.com/maixpy/doc/en/ai_model_converter/maixcam2.html)). No converted ALIKED, LightGlue or MegaLoc model is listed in the MaixPy documentation `[inference]`. The board sends frames; the Halo answers with a pose.
- **AprilTag reading runs on the board.** `image.find_apriltags` needs no network ([AprilTag doc](https://wiki.sipeed.com/maixpy/doc/en/vision/apriltag.html)). A robot that loses WiFi can still fix its position from a tag `[inference]`.
- **The motion sensor gives turn rate.** The particle filter needs motion between fixes, and the guide lists "no odometry" as a risk. The gyroscope covers the heading part ([IMU doc](https://wiki.sipeed.com/maixpy/doc/en/modules/ahrs.html)).
- **The board can scan WiFi, but an ESP32 should stay the scanner.** A scan pauses the same radio that carries the frames `[inference]`. Different devices also read signal strength differently (note 03), so one scanner type must build the map and ride the robots.
- **Two default lenses bend the image by 25.6%.** Calibrate the lens once and give COLMAP a camera model with distortion terms ([lens page](https://wiki.sipeed.com/hardware/en/maixcam/maixcam2_camera_lens.html)).

## Concepts

- **NPU (Neural Processing Unit)**: the chip block that runs neural networks. On this board it runs `.axmodel` files only ([converter guide](https://wiki.sipeed.com/maixpy/doc/en/ai_model_converter/maixcam2.html)).
- **MaixPy**: Sipeed's Python library for the camera, screen, network and pins.
- **RTSP (Real Time Streaming Protocol)**: a standard for live video. MaixPy serves `rtsp://<board address>:8554/live` ([RTSP doc](https://wiki.sipeed.com/maixpy/doc/en/video/rtsp_streaming.html)).
- **IMU (Inertial Measurement Unit)**: an accelerometer plus a gyroscope. The gyroscope reports turn rate. Turn rate summed over time gives heading, with slow drift.
- **Lens distortion**: straight lines look curved near the image edge. Pose mathematics assumes straight lines, so the software must know the curve.
- **USB NCM**: the board appears as a network adapter over the USB cable. The link needs no WiFi.

## Options

| Role | How | Limit | Source |
|---|---|---|---|
| Walkthrough recorder | `video.Encoder` writes H.265 from the camera to storage | Encoder accepts NV21 images only. Extract about 2 frames per second for COLMAP `[inference]` | [record doc](https://wiki.sipeed.com/maixpy/doc/en/video/record.html) |
| Frame sender, simple | Convert each frame to JPEG and `requests.post` the bytes to the Halo | Sipeed calls this unsuitable for high frame rates. The filter needs 1 to 2 frames per second `[inference]` | [JPEG doc](https://wiki.sipeed.com/maixpy/doc/en/video/jpeg_streaming.html) |
| Frame sender, video | `rtsp.Rtsp()` bound to the camera | NV21 only. The bound camera object is no longer usable for other code on the board | [RTSP doc](https://wiki.sipeed.com/maixpy/doc/en/video/rtsp_streaming.html) |
| Tag reader on the board | `image.find_apriltags`, family TAG36H11, returns corners and translation values | The Sipeed example shrinks the frame to 160×120 for speed, which shortens the reading distance `[inference]` | [AprilTag doc](https://wiki.sipeed.com/maixpy/doc/en/vision/apriltag.html) |
| Turn-rate sensor | `maix.imu.IMU`, with a 10 s gyroscope calibration while the board is still | Six axes, no compass. Heading drifts until a camera fix corrects it `[inference]` | [IMU doc](https://wiki.sipeed.com/maixpy/doc/en/modules/ahrs.html) |
| WiFi scanner | `network.wifi.Wifi().start_scan()` then `get_scan_result()` returns `ssid, bssid, rssi, channel, frequency` | Scan rate is undocumented `[unverified]` | [WiFi API](https://wiki.sipeed.com/maixpy/api/maix/network/wifi.html) |
| Link to ESP32 or motor controller | UART on the PMOD header, after `pinmap` sets the pin function | Some pins have other default uses | [UART doc](https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html) |
| Obstacle depth on the board | Depth-Anything-V2 ships for MaixCAM2 | Relative depth, not metres `[unverified]` | [depth doc](https://wiki.sipeed.com/maixpy/doc/en/vision/depth_anything.html) |
| Agent on the board | PicoClaw, Sipeed's own agent, creates and runs MaixPy scripts | PicoClaw is a separate project from OpenClaw | [PicoClaw doc](https://wiki.sipeed.com/maixpy/doc/en/basic/picoclaw.html) |

## Details

### Camera and lens

| Sensor | Top mode | Horizontal view | Lens distortion |
|---|---|---|---|
| OS04D10 | 2560×1440 at 30 frames per second | 90° (lens sheet), 81° (module sheet) | None |
| SC850SL | 8 megapixels at 30 frames per second | 86.7° | −25.6% |
| OS04A10 | 2560×1440 at 30 frames per second | 88° | −25.6% |

Sources: [lens page](https://wiki.sipeed.com/hardware/en/maixcam/maixcam2_camera_lens.html), [camera doc](https://wiki.sipeed.com/maixpy/doc/en/vision/camera.html), [hardware page](https://wiki.sipeed.com/hardware/en/maixcam/maixcam2.html). The lens page warns that fitted lenses may differ from the data sheet.

The camera doc lists 1280×720 as a mode that keeps the full 16:9 view. Note 02 states that keypoint methods are tuned for 1024 to 1600 px images, so 1280×720 fits `[inference]`.

Failure mode: COLMAP's simplest camera model has no distortion term. Select a model with radial distortion, and use one camera for all frames `[inference]`. hloc then reads that calibration from the COLMAP model.

### Sending frames to the Halo

One MaixPy script per robot can run this loop `[inference]`:

1. Read a 1280×720 frame.
2. Read the gyroscope and add the turn since the last frame.
3. Read one line of scan results from the ESP32 over UART, when a line is ready.
4. Post the JPEG, the turn and the scan rows to the Halo in one HTTP request.
5. Read the pose from the HTTP response.

One request carries all three sensors with one timestamp. No clock alignment between devices is needed `[inference]`.

Setup effort: 2 to 3 h (estimate).

### Why the heavy models stay on the Halo

Conversion needs a fixed-shape ONNX export, INT8 quantisation with sample images, and Pulsar2 in Docker. Sipeed labels the guide "advanced" and gives a complete example only for YOLO11 detection ([converter guide](https://wiki.sipeed.com/maixpy/doc/en/ai_model_converter/maixcam2.html)). LightGlue takes a variable number of keypoints, which conflicts with a fixed input shape `[inference]`. A port is more than a hackathon day `[inference]`.

### Memory

The board ships with 1 GB or 4 GB ([hardware page](https://wiki.sipeed.com/hardware/en/maixcam/maixcam2.html)). The camera doc warns about memory errors at 2560×1440 with the preview on. The frame-sender script fits either size `[inference]`. Small language models need the 4 GB board `[unverified]`.

## Recommendation for a 1-3 day hackathon

1. **Read the board facts first:** run `free -m` for memory, and identify the fitted sensor (SC850SL, OS04A10 or OS04D10). The sensor decides the lens step.
2. **Print a checkerboard and calibrate one board.** Use the same resolution that the robots will send.
3. **Record the walkthrough with a MaixCAM2 at robot height.** Power the board from a battery or a laptop. Log ESP32 scans on the same laptop.
4. **Run the frame-sender script on each robot.** Start with JPEG over HTTP at 2 frames per second.
5. **Keep the ESP32 as the scanner.** Wire the ESP32 to the MaixCAM2 UART, or to the robot's USB hub.
6. **Add `find_apriltags` on the board as the offline fallback.** Test the reading distance at 640×480 before relying on the 160×120 example.
7. **Leave PicoClaw, on-board language models and NPU ports for after the demo works.**

## Open questions

- Memory size and sensor type of both boards. Not checked: the board was unreachable.
- WiFi chip, scan duration, and whether the board scans 5 GHz.
- JPEG encode time and upload time at 1280×720 over venue WiFi.
- Whether an OpenClaw node runs on two Cortex-A53 cores. Not researched.
- What moves the robots. The MaixCAM2 has PWM and UART pins, but no motor driver.
