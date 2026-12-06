#!/usr/bin/env python3
"""Own the Polybot gimbal and eyes; face autonomy starts enabled."""

from __future__ import annotations

import argparse
import importlib.machinery
import importlib.util
import json
import logging
import math
import os
import random
import queue
import threading
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from collections import deque

# The RKNN Lite wheel is installed for the hardware's normal orangepi account.
sys.path.insert(0, "/home/orangepi/.local/lib/python3.10/site-packages")

import cv2
import numpy as np
from rknnlite.api import RKNNLite

sys.path.insert(0, "/home/orangepi")
sys.path.insert(0, "/home/orangepi/DualEye")
sys.path.insert(0, "/usr/local/lib/robomap-polybot")
from post_processing import face_detection
from character_animation import TIMELINES, AMBIENT_NAMES, STICK_MOTIONS, sample as sample_expression
from dualeye import Device, find_port

MODEL_PATH = "/home/orangepi/models/RetinaFace_mobile320.rknn"
YOLO_MODEL_PATH = "/home/orangepi/models/yolo11s.rknn"
YOLO_HELPERS_PATH = "/home/orangepi/so101-control/autonomy_shadow.py"
SNAPSHOT_URL = "http://127.0.0.1:8765/snapshot.jpg"
CAMERA_DEVICE = "/dev/video20"
# RetinaFace needs the sensitive settings in a dim room. They clip a bright hall to white, and the station then
# finds no map features in the same pictures, so forward idle runs the camera at its defaults.
CAMERA_CONTROLS = {True: "gain=50,brightness=12,backlight_compensation=2",
                   False: "gain=0,brightness=0,backlight_compensation=1"}
PAN_CONTROLLER = "/sys/bus/platform/devices/febf0030.pwm/pwm"
TILT_CONTROLLER = "/sys/bus/platform/devices/febf0020.pwm/pwm"
STATUS_PATH = Path("/run/cerberus-face-tracker.json")
EYE_OVERRIDE_PATH = Path("/run/cerberus-face-tracker-eye-override.json")
STICK_KEY = Path("/etc/cerberus-stick.key")
TRANSPORT_HOLD = Path("/etc/cerberus-motors-disabled")
STICK_PRESETS = ("curious", "delighted", "surprised", "love", "sleepy", "angry",
                 "sad", "excited", "nod", "shake", "scan")
STICK_PROMPTS = {12: "start", 13: "finish", 14: "cancel"}
STICK_COMMAND_MODES = {"dictating": 3, "draining": 4, "submitting": 5, "ack": 6, "error": 7}
MODEL_SIZE = 320
CONFIDENCE = 0.30
PAN_RANGE = (900, 2100)
TILT_RANGE = (400, 1800)
DEADBAND = 0.025
MAX_STEP_US = 65
LOOP_INTERVAL = 0.07
TARGET_LOST_SECONDS = 3.0
NO_FACE_HOME_SECONDS = 60.0
HOME_PAN = 1500
HOME_TILT = 650
LOW_LIGHT_LUMA_THRESHOLD = 80.0
LOW_LIGHT_GAMMA_LUTS = {
    0.50: np.array([round((value / 255.0) ** 0.50 * 255) for value in range(256)], dtype=np.uint8),
    0.65: np.array([round((value / 255.0) ** 0.65 * 255) for value in range(256)], dtype=np.uint8),
    0.80: np.array([round((value / 255.0) ** 0.80 * 255) for value in range(256)], dtype=np.uint8),
}
LOW_LIGHT_CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
IRIS = 0xFBD8
EYE_FRAME_SIZE = 160
CUTAWAY_MIN_SECONDS = 30.0
CUTAWAY_MAX_SECONDS = 270.0
CUTAWAY_DURATION_SECONDS = 5.0
DEBUG_EYE_ENABLED = False
DEBUG_EYE_DISPLAY = "1"
DEBUG_EYE_OTHER_DISPLAY = "2"
DEBUG_EYE_INTERVAL_SECONDS = 0.10
AMBIENT_EXPRESSION_MIN_SECONDS = 60.0
AMBIENT_EXPRESSION_MAX_SECONDS = 120.0
LOCKED_EXPRESSION_SCALE = 0.35
LOCKED_EXPRESSION_PAN_US = 75
LOCKED_EXPRESSION_TILT_US = 65
SEARCH_AFTER_SECONDS = 20.0
SEARCH_INTERVAL_SECONDS = 35.0

stopping = False


def request_stop(_signum: int, _frame: object) -> None:
    global stopping
    stopping = True


def eye_override_color() -> int | None:
    try:
        payload = json.loads(EYE_OVERRIDE_PATH.read_text(encoding="utf-8"))
        until = float(payload["until"])
        color = payload["color"]
    except (FileNotFoundError, KeyError, TypeError, ValueError, json.JSONDecodeError):
        return None
    if until <= time.time():
        try:
            EYE_OVERRIDE_PATH.unlink()
        except FileNotFoundError:
            pass
        return None
    return {"red": 0xF800}.get(color)


def channel_path(controller: str) -> str:
    chips = [name for name in os.listdir(controller) if name.startswith("pwmchip")]
    if len(chips) != 1:
        raise RuntimeError(f"expected one PWM chip under {controller}, found {chips}")
    channel = os.path.join(controller, chips[0], "pwm0")
    if not os.path.isdir(channel):
        raise RuntimeError(f"PWM channel unavailable: {channel}")
    return channel


def pulse_us(channel: str) -> int:
    with open(os.path.join(channel, "duty_cycle"), encoding="ascii") as source:
        return round(int(source.read()) / 1000)


def set_pulse(channel: str, pulse: int) -> None:
    with open(os.path.join(channel, "duty_cycle"), "w", encoding="ascii") as output:
        output.write(str(pulse * 1000))


def letterbox(frame: np.ndarray) -> tuple[np.ndarray, float, tuple[int, int]]:
    height, width = frame.shape[:2]
    scale = min(MODEL_SIZE / height, MODEL_SIZE / width)
    resized_width = int(width * scale)
    resized_height = int(height * scale)
    resized = cv2.resize(frame, (resized_width, resized_height))
    left = (MODEL_SIZE - resized_width) // 2
    top = (MODEL_SIZE - resized_height) // 2
    padded = cv2.copyMakeBorder(
        resized,
        top,
        MODEL_SIZE - resized_height - top,
        left,
        MODEL_SIZE - resized_width - left,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )
    return cv2.cvtColor(padded, cv2.COLOR_BGR2RGB), scale, (left, top)


def enhance_detection_frame(frame: np.ndarray) -> tuple[np.ndarray, float, bool]:
    """Improve dark frames for RetinaFace without changing the displayed frame."""
    grayscale = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mean_luma = float(np.mean(grayscale))
    if mean_luma >= LOW_LIGHT_LUMA_THRESHOLD:
        return frame, mean_luma, False

    if mean_luma < 25.0:
        gamma = 0.50
    elif mean_luma < 50.0:
        gamma = 0.65
    else:
        gamma = 0.80
    enhanced = cv2.LUT(frame, LOW_LIGHT_GAMMA_LUTS[gamma])
    ycrcb = cv2.cvtColor(enhanced, cv2.COLOR_BGR2YCrCb)
    ycrcb[:, :, 0] = LOW_LIGHT_CLAHE.apply(ycrcb[:, :, 0])
    return cv2.cvtColor(ycrcb, cv2.COLOR_YCrCb2BGR), mean_luma, True


def snapshot() -> np.ndarray:
    with urllib.request.urlopen(SNAPSHOT_URL, timeout=2.0) as response:
        encoded = np.frombuffer(response.read(), dtype=np.uint8)
    frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    if frame is None:
        raise RuntimeError("camera snapshot was not a JPEG")
    return cv2.rotate(frame, cv2.ROTATE_180)


def set_camera_controls(tracking: bool) -> None:
    """Forward idle must work with no camera at all, so a failure is only logged."""
    try:
        subprocess.run(["/usr/bin/v4l2-ctl", "-d", CAMERA_DEVICE, f"--set-ctrl={CAMERA_CONTROLS[tracking]}"],
                       check=True, capture_output=True, timeout=1)
    except (OSError, subprocess.SubprocessError) as error:
        logging.warning("camera controls not set: %s", error)


def choose_target(detections: np.ndarray, previous: tuple[float, float] | None, width: int, height: int) -> tuple[np.ndarray, tuple[float, float]]:
    centers = np.column_stack(((detections[:, 0] + detections[:, 2]) / (2 * width), (detections[:, 1] + detections[:, 3]) / (2 * height)))
    if previous is None:
        areas = (detections[:, 2] - detections[:, 0]) * (detections[:, 3] - detections[:, 1])
        index = int(np.argmax(areas))
    else:
        distances = np.square(centers[:, 0] - previous[0]) + np.square(centers[:, 1] - previous[1])
        nearest = int(np.argmin(distances))
        if distances[nearest] <= 0.15 * 0.15:
            index = nearest
        else:
            areas = (detections[:, 2] - detections[:, 0]) * (detections[:, 3] - detections[:, 1])
            index = int(np.argmax(areas))
    center = (float(centers[index, 0]), float(centers[index, 1]))
    return detections[index], center


def step_for(error: float) -> int:
    if abs(error) <= DEADBAND:
        return 0
    return round(max(-MAX_STEP_US, min(MAX_STEP_US, error * 250)))


def move_toward(current: int, target: int, maximum_step: int = MAX_STEP_US) -> int:
    return current + max(-maximum_step, min(maximum_step, target - current))




def update_status(**values: object) -> None:
    temporary = STATUS_PATH.with_suffix(".tmp")
    temporary.write_text(json.dumps({"updated_at": time.time(), **values}, separators=(",", ":")) + "\n")
    temporary.replace(STATUS_PATH)


class SharedEyeDevice:
    """Serialize frame uploads while letting pose updates skip a busy serial link."""

    def __init__(self, device: Device):
        self.device = device
        self.lock = threading.Lock()
        self.face_lock = None

    def set_face_lock(self, enabled):
        if self.face_lock == enabled or not self.lock.acquire(blocking=False):
            return
        try:
            self.device.command(f"LOCK {int(enabled)}")
            self.face_lock = enabled
        finally:
            self.lock.release()

    def play(self, name):
        with self.lock:
            self.device.command(f"PLAY {name}")

    def pose(self, *args):
        if not self.lock.acquire(blocking=False):
            return None
        try:
            return self.device.pose(*args)
        finally:
            self.lock.release()

    def frame(self, *args):
        with self.lock:
            return self.device.frame(*args)

    def close(self) -> None:
        with self.lock:
            self.device.close()


class DebugEyeWorker:
    """Upload only the newest debug frame without blocking face inference."""

    def __init__(self, device: SharedEyeDevice, display: str):
        self.device = device
        self.display = display
        self.frames: queue.Queue[bytes | None] = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="debug-eye-uploader", daemon=True)
        self.frame_count = 0
        self.started_at = time.monotonic()
        self.last_frame_at = self.started_at
        self.last_upload_ms: float | None = None
        self.error: str | None = None

    def start(self) -> None:
        self.thread.start()

    def submit(self, pixels: bytes) -> None:
        if self.error is not None:
            raise RuntimeError(f"debug eye uploader failed: {self.error}")
        try:
            self.frames.put_nowait(pixels)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                self.frames.put_nowait(pixels)
            except queue.Full:
                pass

    def close(self) -> None:
        self.stop_event.set()
        try:
            self.frames.put_nowait(None)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                self.frames.put_nowait(None)
            except queue.Full:
                pass
        self.thread.join(timeout=15.0)

    @property
    def fps(self) -> float:
        elapsed = self.last_frame_at - self.started_at
        return 0.0 if elapsed <= 0 else self.frame_count / elapsed

    def _run(self) -> None:
        while not self.stop_event.is_set():
            pixels = self.frames.get()
            if pixels is None:
                return
            started = time.monotonic()
            try:
                self.device.frame(self.display, pixels)
            except Exception as error:
                self.error = str(error)
                return
            self.last_upload_ms = (time.monotonic() - started) * 1000
            self.last_frame_at = time.monotonic()
            self.frame_count += 1


def render_eyes(
    device: SharedEyeDevice,
    error_x: float | None,
    error_y: float | None,
    face_locked: bool = False,
    expression: str | None = None,
    now: float | None = None,
    display: str = "B",
    animated_pose=None,
    authored_gaze: bool = False,
    iris_color: int = IRIS,
    static_idle: bool = False,
) -> None:
    timestamp = time.monotonic() if now is None else now
    if animated_pose is not None and (authored_gaze or not face_locked):
        gaze_x, gaze_y = round(animated_pose.gaze_x), round(animated_pose.gaze_y)
    elif static_idle:
        gaze_x = gaze_y = 0
    elif error_x is None or error_y is None:
        gaze_x = round(10 * math.sin(timestamp * 0.47) + 4 * math.sin(timestamp * 1.13))
        gaze_y = round(4 + 5 * math.sin(timestamp * 0.37))
    else:
        gaze_x = round(max(-20, min(20, error_x * 42)))
        gaze_y = round(max(-18, min(18, error_y * 42)))

    if animated_pose is not None:
        upper, lower = round(animated_pose.upper_lid), round(animated_pose.lower_lid)
        tilt, pupil = round(animated_pose.lid_tilt), round(animated_pose.pupil)
    elif static_idle:
        upper, lower, tilt, pupil = 9, 5, 0, 15
    elif error_x is None or error_y is None:
        upper, lower, tilt = 9, 5, 0
        pupil = 15 + round(math.sin(timestamp * 0.31))
    else:
        upper, lower, tilt, pupil = 16, 8, 8, 13
    device.set_face_lock(face_locked)
    device.pose(display, gaze_x, gaze_y, iris_color, upper, lower, tilt, pupil)




def load_yolo_helpers():
    loader = importlib.machinery.SourceFileLoader("cerberus_yolo_helpers", YOLO_HELPERS_PATH)
    spec = importlib.util.spec_from_loader(loader.name, loader)
    if spec is None:
        raise RuntimeError(f"cannot load YOLO helpers from {YOLO_HELPERS_PATH}")
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def draw_face_boxes(overlay: np.ndarray, face_boxes: np.ndarray | None) -> None:
    if face_boxes is None:
        return
    for face in face_boxes:
        x1, y1, x2, y2, confidence = face[:5]
        start = (max(0, round(float(x1))), max(0, round(float(y1))))
        end = (min(overlay.shape[1] - 1, round(float(x2))), min(overlay.shape[0] - 1, round(float(y2))))
        cv2.rectangle(overlay, start, end, (0, 255, 0), 3)
        cv2.putText(
            overlay,
            f"FACE {float(confidence):.2f}",
            (start[0], max(18, start[1] - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (0, 255, 0),
            2,
        )


def pack_eye_frame(overlay: np.ndarray, display: str) -> bytes:
    height, width = overlay.shape[:2]
    side = min(height, width)
    left = (width - side) // 2
    top = (height - side) // 2
    square = overlay[top : top + side, left : left + side]
    rotation = cv2.ROTATE_90_CLOCKWISE if display == "1" else cv2.ROTATE_90_COUNTERCLOCKWISE
    square = cv2.rotate(square, rotation)
    image = cv2.resize(square, (EYE_FRAME_SIZE, EYE_FRAME_SIZE), interpolation=cv2.INTER_AREA)
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB).astype(np.uint16)
    packed = ((rgb[:, :, 0] & 0xF8) << 8) | ((rgb[:, :, 1] & 0xFC) << 3) | (rgb[:, :, 2] >> 3)
    return packed.astype(">u2").tobytes()


def eye_frame_with_faces(frame: np.ndarray, face_boxes: np.ndarray | None, display: str) -> bytes:
    overlay = frame.copy()
    draw_face_boxes(overlay, face_boxes)
    return pack_eye_frame(overlay, display)


def eye_frame_with_yolo(
    frame: np.ndarray,
    face_boxes: np.ndarray | None,
    display: str,
    detector: RKNNLite,
    helpers,
) -> tuple[bytes, int, float]:
    detections, inference_ms = helpers.infer_frame(detector, frame)
    overlay = helpers.annotate(frame.copy(), detections, target="", tracking=True, banner="YOLO LIVE")
    draw_face_boxes(overlay, face_boxes)
    return pack_eye_frame(overlay, display), len(detections), inference_ms


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="run tracking without moving gimbal or eyes")
    parser.add_argument("--once", action="store_true", help="process one control iteration, then exit")
    parser.add_argument("--cutaway-min", type=float, default=CUTAWAY_MIN_SECONDS)
    parser.add_argument("--cutaway-max", type=float, default=CUTAWAY_MAX_SECONDS)
    parser.add_argument("--cutaway-duration", type=float, default=CUTAWAY_DURATION_SECONDS)
    parser.add_argument("--exit-after-cutaway", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--cutaway-display", choices=("1", "2"), default=None, help=argparse.SUPPRESS)
    parser.add_argument("--expression-min", type=float, default=AMBIENT_EXPRESSION_MIN_SECONDS)
    parser.add_argument("--expression-max", type=float, default=AMBIENT_EXPRESSION_MAX_SECONDS)
    parser.add_argument("--expression-duration", type=float, default=None,
                        help="override ambient emotion duration in seconds (default: full native timeline; search unchanged)")
    parser.add_argument("--exit-after-expression", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--expression-name", choices=tuple(TIMELINES), default=None)
    parser.add_argument("--transcription-eye", choices=("1", "2"), default=None,
                        help="temporarily show face-locked live speech on one eye")
    parser.add_argument("--voice-emotions", action="store_true",
                        help="perform eye and head emotions from face-locked final speech keywords")
    parser.add_argument("--emotion-audio", action="store_true",
                        default=os.environ.get("POLYBOT_EMOTION_AUDIO") == "1",
                        help="pair emotions with cached bird/robot whistles (also POLYBOT_EMOTION_AUDIO=1)")
    parser.add_argument("--emotion-audio-volume", type=float,
                        default=os.environ.get("POLYBOT_AUDIO_VOLUME", "1"),
                        help="whistle stream gain 0..1; speaker master volume is unchanged")
    args = parser.parse_args()
    if not 0 <= args.cutaway_min <= args.cutaway_max or args.cutaway_duration <= 0:
        parser.error("cutaway timing must satisfy 0 <= min <= max and duration > 0")
    if (not 0 <= args.expression_min <= args.expression_max
            or (args.expression_duration is not None and args.expression_duration <= 0)):
        parser.error("expression timing must satisfy 0 <= min <= max and an explicit duration > 0")
    if args.transcription_eye and (args.dry_run or DEBUG_EYE_ENABLED):
        parser.error("--transcription-eye cannot be combined with dry-run or debug-eye mode")
    if args.transcription_eye and args.exit_after_cutaway:
        parser.error("--transcription-eye disables cutaways")
    if args.voice_emotions and (args.transcription_eye or args.dry_run or DEBUG_EYE_ENABLED):
        parser.error("--voice-emotions cannot be combined with transcription-eye, dry-run or debug-eye mode")
    if not math.isfinite(args.emotion_audio_volume) or not 0 <= args.emotion_audio_volume <= 1:
        parser.error("emotion audio volume must be between 0 and 1")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    # Boot calibration is distinct from the autonomous no-face search home.
    # Never guess it or silently fall back to the old 1500/650 search pose.
    home_pan, home_tilt = map(int, subprocess.check_output(
        ["/usr/local/sbin/gimbal-hardware-pwm", "home"], timeout=2).split())
    if not (PAN_RANGE[0] <= home_pan <= PAN_RANGE[1]
            and TILT_RANGE[0] <= home_tilt <= TILT_RANGE[1]):
        raise ValueError("boot home outside calibration")
    tracking_enabled = True
    suppressed_command_session = None
    suppress_pending_prompt = False
    detector = None
    yolo_helpers = None
    yolo_detector = None

    pan_channel = tilt_channel = None
    if not args.dry_run:
        pan_channel = channel_path(PAN_CONTROLLER)
        tilt_channel = channel_path(TILT_CONTROLLER)

    eyes = None
    next_eye_retry = 0.0
    next_eye_update = 0.0
    normal_eye_display = DEBUG_EYE_OTHER_DISPLAY if DEBUG_EYE_ENABLED else "B"
    next_debug_eye_update = 0.0
    debug_worker = None
    caption_worker = None
    if args.transcription_eye:
        from transcription_eye import TranscriptionEyeWorker
        caption_worker = TranscriptionEyeWorker(args.transcription_eye, pack_eye_frame, IRIS)
    voice_worker = None
    voice_listen_until = 0.0
    command_eye = None
    closing_command_eyes = None
    command_phase = "idle"
    command_session = 0
    command_origin = None
    command_started = 0.0
    if args.voice_emotions:
        from voice_emotions import VoiceEmotionWorker
        voice_worker = VoiceEmotionWorker()
        from command_eye import CommandEyeWorker
        command_eye = CommandEyeWorker(pack_eye_frame, IRIS)
    last_voice_emotion = None
    last_voice_utterance_id = None
    target_center = None
    last_seen = time.monotonic()
    last_greeting = float("-inf")
    greeting_pending_until = 0.0
    last_eye_error_x = None
    last_eye_error_y = None
    frame_number = 0
    rng = random.Random()
    next_cutaway = time.monotonic() + rng.uniform(args.cutaway_min, args.cutaway_max)
    cutaway_until = 0.0
    cutaway_display = None
    cutaway_frames = 0
    cutaway_detections = 0
    cutaway_inference_ms = None
    completed_cutaway = False
    next_expression = time.monotonic() + rng.uniform(args.expression_min, args.expression_max)
    active_expression = None
    expression_source = None
    expression_started = 0.0
    expression_until = 0.0
    expression_base_pan = None
    expression_base_tilt = None
    # Actual small offsets from the continuously updated tracking position.
    # Unwind these, not an old face position, when an ambient gesture finishes.
    ambient_pan_offset = 0
    ambient_tilt_offset = 0
    return_pan = None
    return_tilt = None
    return_source = None
    completed_expression = False
    previous_expression = None
    expression_direction = 1
    next_search = time.monotonic() + SEARCH_AFTER_SECONDS
    last_motion_time = time.monotonic()
    logging.info("face tracker ready; model=%s", MODEL_PATH)
    stick = None
    stick_engagement = 0
    pan = tilt = None
    command_active = command_display_busy = False
    audio = None
    audio_init_error = None
    audio_windows = deque(maxlen=32)

    def cancel_audio():
        if audio is not None:
            audio.cancel()

    def play_emotion(emotion):
        nonlocal expression_until
        if audio is None:
            return
        if (emotion not in STICK_PRESETS[:8] or command_active or command_display_busy
                or (voice_worker is not None and
                    (voice_worker.command_state["phase"] != "idle" or voice_worker.prompt_requested))):
            cancel_audio()
            return
        duration = audio.play(emotion)
        if duration > 0:
            expression_until = max(expression_until, now + duration)
            # Ignore delayed keyword hypotheses captured from the speaker itself.
            # Do not toggle the recorder heartbeat: that would reset dictation.
            wall = time.time()
            audio_windows.append((wall - .1, wall + duration + .65))

    def audio_keyword(command):
        if audio is None or command is None:
            return False
        captured = command.get("captured_at")
        return audio.busy or (
            type(captured) in (int, float)
            and any(start <= captured <= end for start, end in audio_windows))

    def publish_status(**values):
        if stick is not None:
            state = stick.snapshot()
            actual_pan, actual_tilt = state.pan, state.tilt
        else:
            actual_pan = pulse_us(pan_channel) if pan_channel else None
            actual_tilt = pulse_us(tilt_channel) if tilt_channel else None
        audio_state = audio.status() if audio is not None else {
            "playing": None, "last": None, "error": audio_init_error}
        update_status(**{
            **values,
            "face_tracking_enabled": tracking_enabled,
            "idle_pan_us": home_pan,
            "idle_tilt_us": home_tilt,
            "pan_us": actual_pan,
            "tilt_us": actual_tilt,
            "emotion_audio_enabled": audio is not None,
            "emotion_audio_playing": audio_state["playing"],
            "emotion_audio_last": audio_state["last"],
            "emotion_audio_error": str(audio_state["error"])[:240] if audio_state["error"] else None,
        })

    def reset_mode(enabled):
        nonlocal tracking_enabled, suppressed_command_session, suppress_pending_prompt
        nonlocal target_center, last_seen, last_eye_error_x, last_eye_error_y
        nonlocal active_expression, expression_source, expression_until
        nonlocal expression_base_pan, expression_base_tilt
        nonlocal return_pan, return_tilt, return_source, ambient_pan_offset, ambient_tilt_offset
        nonlocal greeting_pending_until, cutaway_until, cutaway_display, voice_listen_until
        nonlocal next_search, next_expression, next_cutaway, next_eye_update
        nonlocal command_phase, command_active, command_display_busy
        nonlocal completed_expression, completed_cutaway
        cancel_audio()
        tracking_enabled = enabled
        target_center = last_eye_error_x = last_eye_error_y = None
        last_seen = now
        active_expression = expression_source = None
        expression_base_pan = expression_base_tilt = None
        expression_until = 0.0
        return_pan = return_tilt = return_source = None
        ambient_pan_offset = ambient_tilt_offset = 0
        greeting_pending_until = cutaway_until = voice_listen_until = 0.0
        cutaway_display = None
        next_eye_update = 0.0
        completed_expression = completed_cutaway = False
        next_search = now + SEARCH_AFTER_SECONDS
        next_expression = now + rng.uniform(args.expression_min, args.expression_max)
        next_cutaway = now + rng.uniform(args.cutaway_min, args.cutaway_max)
        if not enabled:
            # Keep submitted work alive, but never let its delayed feedback or
            # captured return origin regain the head after a disable.
            if voice_worker is not None:
                state = voice_worker.command_state
                suppressed_command_session = state["session_id"]
                suppress_pending_prompt = voice_worker.prompt_requested
            command_phase = "idle"
            command_active = command_display_busy = False
            if command_eye is not None:
                command_eye.update(eyes, "idle", command_session)
        set_camera_controls(enabled)

    def stick_command_mode():
        if voice_worker is None:
            return 0
        state = voice_worker.command_state
        if suppress_pending_prompt or state["session_id"] == suppressed_command_session:
            return 0
        return STICK_COMMAND_MODES.get(
            state["phase"], 3 if voice_worker.prompt_requested else 0)

    def stick_action(action):
        nonlocal active_expression, expression_source, expression_started, expression_until
        nonlocal expression_base_pan, expression_base_tilt, expression_direction
        nonlocal return_pan, return_tilt, return_source, ambient_pan_offset, ambient_tilt_offset
        nonlocal next_eye_update, greeting_pending_until, cutaway_until, completed_expression
        nonlocal suppress_pending_prompt
        if action in (16, 17):
            reset_mode(action == 16)
            return 0
        if action in STICK_PROMPTS:
            if voice_worker is None or eyes is None:
                return 3
            accepted = voice_worker.request_prompt(STICK_PROMPTS[action])
            if accepted and action == 12:
                cancel_audio()
                # A newly accepted explicit start is not an old queued prompt
                # that expired after disable.
                suppress_pending_prompt = False
            return 0 if accepted else 1
        if action == 15:
            cancel_audio()
            if expression_source == "stick":
                active_expression = expression_source = None
                next_eye_update = 0.0
            if return_source == "stick":
                return_pan = return_tilt = return_source = None
            return 0
        if (command_active or command_display_busy or stick_command_mode() >= 3
                or (voice_worker and voice_worker.prompt_requested)):
            return 1
        if not 1 <= action <= len(STICK_PRESETS):
            return 3
        if eyes is None:
            return 1
        active_expression = STICK_PRESETS[action - 1]
        expression_source = "stick"
        expression_started = now
        keys = STICK_MOTIONS.get(active_expression) or TIMELINES[active_expression]
        expression_until = now + keys[-1][0]
        expression_base_pan, expression_base_tilt = pan, tilt
        expression_direction *= -1
        return_pan = return_tilt = return_source = None
        ambient_pan_offset = ambient_tilt_offset = 0
        greeting_pending_until = next_eye_update = 0.0
        if cutaway_until > now:
            cutaway_until = now
        completed_expression = False
        play_emotion(active_expression)
        return 0

    if not args.dry_run and TRANSPORT_HOLD.exists():
        logging.info("motor transport hold; tracker not started")
        publish_status(running=False, locked=False, transport_inhibited=True)
        return 0
    if not args.dry_run:
        set_camera_controls(tracking_enabled)

    try:
        if not args.dry_run and STICK_KEY.exists():
            from stick_control import StickControl
            from stick_motion import StickMotion
            try:
                # The existing serialized owner is mandatory, including when
                # autonomy is off; there is no unguarded competing PWM writer.
                position = (pulse_us(pan_channel), pulse_us(tilt_channel))
                channels = (pan_channel, tilt_channel)
                control = StickControl(bytes.fromhex(STICK_KEY.read_text(encoding="ascii").strip()))
                stick = StickMotion(
                    control, (home_pan, home_tilt), PAN_RANGE, TILT_RANGE, position,
                    lambda axis, pulse: set_pulse(channels[axis], pulse),
                    lambda: stopping or TRANSPORT_HOLD.exists(), stick_command_mode,
                )
                stick.start()
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                raise RuntimeError("Stick control unavailable; refusing unguarded motion") from error
        if not args.dry_run and stick is None:
            raise RuntimeError("Stick control key required for guarded gimbal ownership")
        if caption_worker is not None:
            caption_worker.start()
        if voice_worker is not None:
            voice_worker.start()
            command_eye.start()
        if args.emotion_audio and not args.dry_run:
            try:
                from emotion_audio import EmotionAudio
                audio = EmotionAudio(
                    sink=os.environ.get("POLYBOT_AUDIO_SINK"),
                    server=os.environ.get("PULSE_SERVER"),
                    volume=args.emotion_audio_volume)
                audio.start()
            except (ImportError, OSError, ValueError, RuntimeError) as error:
                audio_init_error = str(error)
                if audio is not None:
                    audio.close()
                audio = None
                logging.exception("emotion audio unavailable")
        while not stopping:
            started = time.monotonic()
            try:
                now = started
                if not args.dry_run and TRANSPORT_HOLD.exists():
                    break
                # Handle control BEFORE camera access, including with no camera
                # or NPU at all in disabled mode.
                if stick is not None:
                    stick_state = stick.snapshot()
                    pan, tilt = stick_state.pan, stick_state.tilt
                    stick.set_tracker_policy(
                        2 if "stick" in (expression_source, return_source) else 0,
                        command_eye is not None and not command_eye.ready_to_connect)
                    stick.handle_action(stick_action)
                frame = detections = None
                frame_luma = None
                low_light_enhanced = False
                if tracking_enabled:
                    if detector is None:
                        detector = RKNNLite()
                        if detector.load_rknn(MODEL_PATH) != 0:
                            raise RuntimeError(f"cannot load {MODEL_PATH}")
                        if detector.init_runtime(core_mask=RKNNLite.NPU_CORE_0) != 0:
                            raise RuntimeError("cannot initialize RetinaFace on NPU core 0")
                    frame = snapshot()
                    height, width = frame.shape[:2]
                    detection_frame, frame_luma, low_light_enhanced = enhance_detection_frame(frame)
                    input_image, scale, offset = letterbox(detection_frame)
                    outputs = detector.inference(inputs=[np.expand_dims(input_image, axis=0)])
                    detections, _landmarks = face_detection.post_process_retinaface(
                        outputs, scale, offset, width, height, MODEL_SIZE, conf_thresh=CONFIDENCE
                    )
                now = time.monotonic()
                if not args.dry_run and TRANSPORT_HOLD.exists():
                    break
                if stick is not None:
                    # A disable arriving during inference must invalidate this
                    # very frame, before target selection or command feedback.
                    stick.handle_action(stick_action)
                if not tracking_enabled:
                    detections = None
                    frame_luma = None
                    low_light_enhanced = False
                eye_override_iris = eye_override_color()
                if eye_override_iris is not None:
                    cutaway_until = 0.0
                face_count = 0 if detections is None else len(detections)
                error_x = error_y = None
                target_box = None
                no_face_seconds = 0.0
                homing = False

                if detections is not None and len(detections):
                    target, target_center = choose_target(detections, target_center, width, height)
                    if now - last_seen >= 15.0 and now - last_greeting >= 60.0:
                        greeting_pending_until = now + 4.0
                    last_seen = now
                    error_x = target_center[0] - 0.5
                    error_y = target_center[1] - 0.5
                    last_eye_error_x = error_x
                    last_eye_error_y = error_y
                    target_box = [round(float(value), 1) for value in target[:5]]
                elif now - last_seen > TARGET_LOST_SECONDS:
                    target_center = None
                    last_eye_error_x = None
                    last_eye_error_y = None
                no_face_seconds = max(0.0, now - last_seen)
                homing = tracking_enabled and face_count == 0 and no_face_seconds >= NO_FACE_HOME_SECONDS
                face_locked = target_center is not None
                eye_error_x = error_x if error_x is not None else last_eye_error_x
                eye_error_y = error_y if error_y is not None else last_eye_error_y
                if caption_worker is not None:
                    caption_worker.update(eyes, face_locked, now)
                    normal_eye_display = (
                        ("2" if args.transcription_eye == "1" else "1") if face_locked else "B"
                    )
                if voice_worker is not None:
                    if face_locked:
                        voice_listen_until = now + 5.0
                    voice_worker.update(
                        voice_worker.command_state["phase"] != "idle"
                        or now < voice_listen_until or voice_worker.prompt_requested,
                        now,
                    )
                    if not tracking_enabled:
                        voice_worker.take()  # Discard old ambient keywords, never defer them.

                stick_state = None if stick is None else stick.snapshot()
                stick_manual = stick_state is not None and stick_state.manual
                if stick_state is None:
                    pan = pulse_us(pan_channel) if pan_channel else None
                    tilt = pulse_us(tilt_channel) if tilt_channel else None
                else:
                    pan, tilt = stick_state.pan, stick_state.tilt
                animated_pose = None
                motion_step = max(1, min(30, round(180 * min(0.15, now - last_motion_time))))
                last_motion_time = now
                command_state = None if voice_worker is None else voice_worker.command_state
                new_phase = "idle" if command_state is None else command_state["phase"]
                new_session = 0 if command_state is None else command_state["session_id"]
                if suppress_pending_prompt and new_phase != "idle":
                    suppressed_command_session = new_session
                    suppress_pending_prompt = False
                if new_session == suppressed_command_session:
                    if new_phase in ("ack", "error"):
                        voice_worker.finish_feedback()
                    new_phase = "idle"
                if new_phase != "idle" and (command_phase == "idle" or new_session != command_session):
                    cancel_audio()
                    command_origin = (pan, tilt)
                    command_started = now
                    active_expression = expression_source = None
                    return_pan = return_tilt = return_source = None
                    ambient_pan_offset = ambient_tilt_offset = 0
                    cutaway_until = 0.0
                    cutaway_display = None
                    completed_expression = False
                elif new_phase == "idle" and command_phase != "idle":
                    return_pan, return_tilt = command_origin if tracking_enabled else (home_pan, home_tilt)
                    return_source = "command"
                    next_expression = now + rng.uniform(args.expression_min, args.expression_max)
                    next_cutaway = now + rng.uniform(args.cutaway_min, args.cutaway_max)
                    next_search = now + SEARCH_AFTER_SECONDS
                    next_eye_update = 0.0
                command_phase, command_session = new_phase, new_session
                command_active = command_phase != "idle"
                if command_active:
                    greeting_pending_until = 0.0
                if command_eye is not None:
                    command_eye.update(eyes, command_phase, command_session)
                    if (command_phase in ("ack", "error")
                            and command_eye.visible_key == (command_session, command_phase)
                            and command_eye.visible_at is not None
                            and now - command_eye.visible_at >= 2.0):
                        voice_worker.finish_feedback()
                command_display_busy = command_active or (
                    command_eye is not None
                    and command_eye.visible_key != (command_session, "idle")
                )
                if stick is not None:
                    if stick_state.engagement != stick_engagement:
                        cancel_audio()
                        stick_engagement = stick_state.engagement
                        active_expression = expression_source = None
                        return_pan = return_tilt = return_source = None
                        ambient_pan_offset = ambient_tilt_offset = 0
                        greeting_pending_until = next_eye_update = 0.0
                        cutaway_until = 0.0
                        next_search = now + SEARCH_AFTER_SECONDS
                        next_expression = now + rng.uniform(args.expression_min, args.expression_max)
                    # An idle render request is briefly unacknowledged on eye
                    # reconnect. Only actual command-frame I/O holds motion.
                    stick.set_tracker_policy(
                        2 if "stick" in (expression_source, return_source) else 0,
                        command_eye is not None and not command_eye.ready_to_connect)
                if (tracking_enabled and voice_worker is not None and eyes is not None
                        and not command_active and not stick_manual and return_source not in ("command", "stick")
                        and expression_source not in ("voice", "stick") and return_source != "voice"):
                    command = voice_worker.take()
                    if audio_keyword(command):
                        command = None
                    if (command is not None and command.get("emotion") in AMBIENT_NAMES
                            and command.get("utterance_id") is not None
                            and command["utterance_id"] != last_voice_utterance_id):
                        active_expression = command["emotion"]
                        expression_source = "voice"
                        expression_started = now
                        expression_until = now + TIMELINES[active_expression][-1][0]
                        expression_base_pan, expression_base_tilt = pan, tilt
                        return_pan = return_tilt = return_source = None
                        ambient_pan_offset = ambient_tilt_offset = 0
                        expression_direction *= -1
                        completed_expression = False
                        last_voice_emotion = active_expression
                        last_voice_utterance_id = command["utterance_id"]
                        greeting_pending_until = 0.0
                        # Expire any frame cutaway so the normal render path restores both eyes.
                        if cutaway_until > now:
                            cutaway_until = now
                        next_eye_update = 0.0
                        play_emotion(active_expression)
                        logging.info("starting voice expression=%s", active_expression)
                if face_locked:
                    if expression_source not in ("voice", "stick"):
                        if active_expression == "search":
                            logging.info("face preempted search")
                            active_expression = None
                            expression_source = None
                            completed_expression = True
                        # Locked ambient motion uses a live tracking-relative overlay,
                        # never the absolute origin captured before acquiring a face.
                        expression_base_pan = expression_base_tilt = None
                    if return_source not in ("voice", "command", "stick"):
                        return_pan = return_tilt = return_source = None
                    next_search = now + SEARCH_AFTER_SECONDS
                elif active_expression is not None and expression_base_pan is None:
                    # Do not resume an absolute gesture from a stale face position.
                    # The small applied overlay below safely unwinds in place.
                    logging.info("face loss cancelled tracking-relative expression=%s", active_expression)
                    cancel_audio()
                    active_expression = None
                    expression_source = None
                    next_expression = now + rng.uniform(args.expression_min, args.expression_max)
                    completed_expression = True
                if active_expression is not None and now >= expression_until:
                    logging.info("finished %s expression=%s", expression_source, active_expression)
                    if active_expression != "search":
                        next_expression = now + rng.uniform(args.expression_min, args.expression_max)
                    active_expression = None
                    return_pan, return_tilt = (
                        (expression_base_pan, expression_base_tilt)
                        if tracking_enabled else (home_pan, home_tilt))
                    return_source = expression_source if return_pan is not None else None
                    expression_source = None
                    completed_expression = True
                    next_search = max(next_search, now + SEARCH_INTERVAL_SECONDS)
                searching = (
                    not face_locked
                    and no_face_seconds >= SEARCH_AFTER_SECONDS
                    and now >= next_search
                )
                if (
                    tracking_enabled and not DEBUG_EYE_ENABLED
                    and not command_active and not stick_manual
                    and not args.dry_run
                    and active_expression is None
                    and not (args.exit_after_expression and completed_expression)
                    and return_pan is None
                    and ambient_pan_offset == 0 and ambient_tilt_offset == 0
                    and eyes is not None
                    and cutaway_until <= 0
                    and (now >= next_expression or searching
                         or (caption_worker is not None and greeting_pending_until > now))
                    and (args.expression_name != "search" or not face_locked)
                ):
                    greeting = caption_worker is not None and greeting_pending_until > now
                    active_expression = args.expression_name or (
                        "delighted" if greeting else
                        "search" if searching else rng.choice([name for name in AMBIENT_NAMES if name != previous_expression])
                    )
                    expression_source = "ambient"
                    if greeting:
                        last_greeting = now
                        greeting_pending_until = 0.0
                    previous_expression = active_expression
                    expression_direction *= -1
                    expression_started = now
                    duration = TIMELINES[active_expression][-1][0]
                    if active_expression != "search" and args.expression_duration is not None:
                        duration = args.expression_duration
                    expression_until = now + duration
                    expression_base_pan, expression_base_tilt = (None, None) if face_locked else (pan, tilt)
                    completed_expression = False
                    next_eye_update = 0.0
                    play_emotion(active_expression)
                    logging.info("starting ambient expression=%s duration=%.1fs", active_expression, expression_until - now)

                if not args.dry_run:
                    if active_expression is not None:
                        pan_offset, tilt_offset, animated_pose = sample_expression(
                            active_expression, now - expression_started, expression_direction,
                            expression_until - expression_started,
                        )
                    if command_active:
                        origin_pan, origin_tilt = command_origin
                        if command_phase in ("dictating", "draining", "submitting"):
                            elapsed = now - command_started
                            radius = 40.0 * min(1.0, elapsed / 0.75)
                            angle = elapsed * math.tau / 4.0
                            center_pan = max(PAN_RANGE[0] + 40, min(PAN_RANGE[1] - 40, origin_pan))
                            center_tilt = max(TILT_RANGE[0] + 40, min(TILT_RANGE[1] - 40, origin_tilt))
                            target_pan = round(center_pan + radius * math.sin(angle))
                            target_tilt = round(center_tilt + radius * math.cos(angle))
                        else:
                            target_pan, target_tilt = origin_pan, origin_tilt
                        new_pan = move_toward(pan, target_pan, motion_step)
                        new_tilt = move_toward(tilt, target_tilt, motion_step)
                    elif stick_manual:
                        # The Stick loop advances the head while vision/eye I/O is blocked.
                        new_pan, new_tilt = pan, tilt
                    elif active_expression is not None and expression_base_pan is not None:
                        target_pan = max(PAN_RANGE[0], min(PAN_RANGE[1], expression_base_pan + pan_offset))
                        target_tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], expression_base_tilt + tilt_offset))
                        new_pan = move_toward(pan, target_pan, motion_step)
                        new_tilt = move_toward(tilt, target_tilt, motion_step)
                    elif (return_pan is not None and return_tilt is not None
                          and (return_source in ("voice", "command", "stick") or not face_locked)):
                        new_pan = move_toward(pan, return_pan, motion_step)
                        new_tilt = move_toward(tilt, return_tilt, motion_step)
                        if new_pan == return_pan and new_tilt == return_tilt:
                            return_pan = return_tilt = return_source = None
                    elif not tracking_enabled:
                        new_pan = move_toward(pan, home_pan, motion_step)
                        new_tilt = move_toward(tilt, home_tilt, motion_step)
                    elif ((face_locked and expression_source == "ambient")
                          or ambient_pan_offset or ambient_tilt_offset):
                        # Track throughout the performance. Subtract only the offset
                        # actually applied last frame so neither slew nor clipping
                        # accumulates a false origin. Tracking may trim a held gesture,
                        # but moving faces always continue to steer the gimbal.
                        tracking_pan = max(PAN_RANGE[0], min(PAN_RANGE[1],
                            pan - ambient_pan_offset + (
                                move_toward(0, step_for(error_x), motion_step) if error_x is not None else 0)))
                        tracking_tilt = max(TILT_RANGE[0], min(TILT_RANGE[1],
                            tilt - ambient_tilt_offset + (
                                move_toward(0, step_for(error_y), motion_step) if error_y is not None else 0)))
                        desired_pan = desired_tilt = 0
                        if face_locked and expression_source == "ambient":
                            desired_pan = round(max(-LOCKED_EXPRESSION_PAN_US, min(
                                LOCKED_EXPRESSION_PAN_US, pan_offset * LOCKED_EXPRESSION_SCALE)))
                            desired_tilt = round(max(-LOCKED_EXPRESSION_TILT_US, min(
                                LOCKED_EXPRESSION_TILT_US, tilt_offset * LOCKED_EXPRESSION_SCALE)))
                        target_pan = max(PAN_RANGE[0], min(PAN_RANGE[1], tracking_pan + desired_pan))
                        target_tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], tracking_tilt + desired_tilt))
                        new_pan = move_toward(pan, target_pan, motion_step)
                        new_tilt = move_toward(tilt, target_tilt, motion_step)
                        ambient_pan_offset = new_pan - tracking_pan
                        ambient_tilt_offset = new_tilt - tracking_tilt
                    elif face_locked:
                        new_pan = max(PAN_RANGE[0], min(PAN_RANGE[1], pan + step_for(error_x))) if error_x is not None else pan
                        new_tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], tilt + step_for(error_y))) if error_y is not None else tilt
                    elif homing:
                        new_pan = move_toward(pan, HOME_PAN)
                        new_tilt = move_toward(tilt, HOME_TILT)
                    else:
                        new_pan, new_tilt = pan, tilt
                    if stick_state is not None:
                        new_pan = move_toward(pan, new_pan, motion_step)
                        new_tilt = move_toward(tilt, new_tilt, motion_step)
                        if not stick_manual:
                            pan, tilt = stick.apply_tracker(stick_state.epoch, new_pan, new_tilt)

                if caption_worker is not None and eyes is not None and caption_worker.failed_device is eyes:
                    caption_worker.detach(eyes)
                    eyes = None
                    next_eye_retry = now + 5.0
                if command_eye is not None:
                    if eyes is not None and command_eye.failed_device is eyes:
                        closing_command_eyes, eyes = eyes, None
                        command_eye.update(None, "idle", command_session)
                        next_eye_retry = now + 5.0
                    if closing_command_eyes is not None and command_eye.ready_to_connect:
                        closing_command_eyes.close()
                        closing_command_eyes = None

                if (not args.dry_run and eyes is None and now >= next_eye_retry
                        and (caption_worker is None or caption_worker.ready_to_connect)
                        and (command_eye is None or command_eye.ready_to_connect)
                        and closing_command_eyes is None):
                    try:
                        eyes = SharedEyeDevice(Device(find_port()))
                        debug_worker = DebugEyeWorker(eyes, DEBUG_EYE_DISPLAY) if DEBUG_EYE_ENABLED else None
                        if debug_worker is not None:
                            debug_worker.start()
                        if caption_worker is not None:
                            caption_worker.update(eyes, face_locked, now)
                        if command_active:
                            command_eye.update(eyes, command_phase, command_session)
                        else:
                            render_eyes(
                                eyes, eye_error_x, eye_error_y, face_locked=face_locked,
                                display=normal_eye_display, animated_pose=animated_pose,
                                authored_gaze=active_expression is not None,
                                iris_color=eye_override_iris or IRIS,
                                static_idle=not tracking_enabled,
                            )
                        logging.info("DualEye connected")
                    except (Exception, SystemExit) as error:
                        logging.warning("DualEye unavailable: %s", error)
                        if eyes is not None:
                            if caption_worker is not None:
                                caption_worker.detach(eyes)
                            elif command_eye is not None:
                                closing_command_eyes = eyes
                                command_eye.update(None, "idle", command_session)
                            else:
                                eyes.close()
                        eyes = None
                        next_eye_retry = now + 5.0

                if (tracking_enabled and eyes is not None and caption_worker is None and not DEBUG_EYE_ENABLED
                        and eye_override_iris is None and not stick_manual
                        and not command_display_busy and active_expression is None
                        and return_source not in ("voice", "command", "stick")
                        and cutaway_until <= 0 and now >= next_cutaway):
                    cutaway_display = args.cutaway_display or rng.choice(("1", "2"))
                    cutaway_until = now + args.cutaway_duration
                    cutaway_frames = 0
                    cutaway_detections = 0
                    cutaway_inference_ms = None
                    logging.info("starting YOLO eye cutaway display=%s duration=%.1fs", cutaway_display, args.cutaway_duration)

                cutaway_active = eyes is not None and cutaway_until > now
                if cutaway_active:
                    try:
                        if yolo_detector is None:
                            yolo_helpers = load_yolo_helpers()
                            yolo_detector = RKNNLite()
                            if yolo_detector.load_rknn(YOLO_MODEL_PATH) != 0:
                                raise RuntimeError(f"cannot load {YOLO_MODEL_PATH}")
                            if yolo_detector.init_runtime(core_mask=RKNNLite.NPU_CORE_1) != 0:
                                raise RuntimeError("cannot initialize YOLO on NPU core 1")
                        eyes.set_face_lock(face_locked)
                        pixels, cutaway_detections, cutaway_inference_ms = eye_frame_with_yolo(
                            frame, detections, cutaway_display, yolo_detector, yolo_helpers
                        )
                        eyes.frame(cutaway_display, pixels)
                        cutaway_frames += 1
                    except Exception as error:
                        logging.warning("YOLO eye cutaway failed: %s", error)
                        if debug_worker is not None:
                            debug_worker.close()
                            debug_worker = None
                        if command_eye is not None:
                            closing_command_eyes = eyes
                            command_eye.update(None, "idle", command_session)
                        else:
                            eyes.close()
                        eyes = None
                        next_eye_retry = now + 5.0
                elif eyes is not None and not command_display_busy:
                    try:
                        if cutaway_until > 0:
                            next_eye_update = 0.0
                            logging.info("finished YOLO eye cutaway frames=%d", cutaway_frames)
                            cutaway_until = 0.0
                            cutaway_display = None
                            next_cutaway = now + rng.uniform(args.cutaway_min, args.cutaway_max)
                            completed_cutaway = True
                        if now >= next_eye_update:
                            if (greeting_pending_until > now and not DEBUG_EYE_ENABLED and caption_worker is None
                                    and not stick_manual and active_expression is None and return_source != "voice"):
                                eyes.play("greet")
                                logging.info("playing face-reacquisition greeting")
                                last_greeting = now
                                greeting_pending_until = 0.0
                            render_eyes(
                                eyes,
                                eye_error_x,
                                eye_error_y,
                                face_locked=face_locked,
                                expression=active_expression,
                                now=now,
                                display=normal_eye_display,
                                animated_pose=animated_pose,
                                authored_gaze=active_expression is not None,
                                iris_color=eye_override_iris or IRIS,
                                static_idle=not tracking_enabled,
                            )
                            next_eye_update = now + (LOOP_INTERVAL if active_expression is not None else 0.10)
                        if tracking_enabled and DEBUG_EYE_ENABLED and now >= next_debug_eye_update:
                            if debug_worker is None:
                                raise RuntimeError("debug eye worker is unavailable")
                            pixels = eye_frame_with_faces(frame, detections, DEBUG_EYE_DISPLAY)
                            debug_worker.submit(pixels)
                            next_debug_eye_update = now + DEBUG_EYE_INTERVAL_SECONDS
                    except Exception as error:
                        logging.warning("DualEye update failed: %s", error)
                        if debug_worker is not None:
                            debug_worker.close()
                            debug_worker = None
                        if caption_worker is not None:
                            caption_worker.detach(eyes)
                        elif command_eye is not None:
                            closing_command_eyes = eyes
                            command_eye.update(None, "idle", command_session)
                        else:
                            eyes.close()
                        eyes = None
                        next_eye_retry = now + 5.0

                if stick is not None:
                    stick_state = stick.snapshot()
                    pan, tilt = stick_state.pan, stick_state.tilt

                publish_status(
                    running=True,
                    dry_run=args.dry_run,
                    stick_control=stick is not None,
                    stick_manual=stick_state is not None and stick_state.manual,
                    stick_centering=stick_state is not None and stick_state.centering,
                    stick_error=None if stick is None else stick.error,
                    face_count=face_count,
                    locked=target_center is not None,
                    target_box=target_box,
                    error_x=None if error_x is None else round(error_x, 4),
                    error_y=None if error_y is None else round(error_y, 4),
                    pan_us=pan,
                    tilt_us=tilt,
                    eyes_connected=eyes is not None,
                    no_face_seconds=round(no_face_seconds, 1),
                    homing=homing,
                    indicator_green=face_locked and not command_active,
                    command_phase=command_phase,
                    command_session=command_session,
                    command_error=None if command_state is None else command_state.get("error"),
                    command_eye_error=None if command_eye is None else command_eye.error,
                    frame_luma=None if frame_luma is None else round(frame_luma, 1),
                    low_light_enhanced=low_light_enhanced,
                    inference_ms=round((time.monotonic() - started) * 1000, 1),
                    debug_eye_enabled=DEBUG_EYE_ENABLED,
                    debug_eye_display=DEBUG_EYE_DISPLAY if DEBUG_EYE_ENABLED else None,
                    debug_eye_frames=0 if debug_worker is None else debug_worker.frame_count,
                    debug_eye_fps=None if debug_worker is None else round(debug_worker.fps, 2),
                    debug_eye_upload_ms=None if debug_worker is None or debug_worker.last_upload_ms is None else round(debug_worker.last_upload_ms, 1),
                    transcription_eye_enabled=caption_worker is not None,
                    transcription_eye_display=args.transcription_eye,
                    transcription_eye_frames=0 if caption_worker is None else caption_worker.frame_count,
                    transcription_eye_error=None if caption_worker is None else caption_worker.error,
                    voice_emotions_enabled=voice_worker is not None,
                    voice_emotions_error=None if voice_worker is None else voice_worker.error,
                    expression_source=expression_source or return_source,
                    last_voice_emotion=last_voice_emotion,
                    last_voice_utterance_id=last_voice_utterance_id,
                    cutaway_active=cutaway_active,
                    cutaway_display=cutaway_display,
                    cutaway_frames=cutaway_frames,
                    cutaway_detections=cutaway_detections,
                    cutaway_inference_ms=None if cutaway_inference_ms is None else round(cutaway_inference_ms, 1),
                    next_cutaway_seconds=None if caption_worker is not None else round(max(0.0, next_cutaway - now), 1),
                    expression=active_expression,
                    expression_seconds=round(max(0.0, expression_until - now), 1) if active_expression else 0.0,
                    next_expression_seconds=round(max(0.0, next_expression - now), 1),
                )
                frame_number += 1
                if frame_number == 1 or frame_number % 30 == 0:
                    logging.info("faces=%d locked=%s error=(%s,%s) pan=%s tilt=%s eyes=%s", face_count, target_center is not None, error_x, error_y, pan, tilt, eyes is not None)
                if args.exit_after_cutaway and completed_cutaway:
                    return 0
                if (args.exit_after_expression and completed_expression and return_pan is None
                        and ambient_pan_offset == 0 and ambient_tilt_offset == 0):
                    return 0
                if args.once:
                    return 0
            except Exception as error:
                logging.exception("tracking iteration failed")
                cancel_audio()
                if stick is not None:
                    stick.disarm()
                if voice_worker is not None:
                    voice_worker.update(
                        voice_worker.command_state["phase"] != "idle"
                        or time.monotonic() < voice_listen_until
                    )
                if caption_worker is not None:
                    caption_worker.update(eyes, False)
                publish_status(
                    running=True, locked=False, error=str(error), eyes_connected=eyes is not None,
                    transcription_eye_enabled=caption_worker is not None,
                    transcription_eye_display=args.transcription_eye,
                    transcription_eye_frames=0 if caption_worker is None else caption_worker.frame_count,
                    transcription_eye_error=None if caption_worker is None else caption_worker.error,
                    voice_emotions_enabled=voice_worker is not None,
                    voice_emotions_error=None if voice_worker is None else voice_worker.error,
                    expression_source=expression_source or return_source,
                    last_voice_emotion=last_voice_emotion,
                    last_voice_utterance_id=last_voice_utterance_id,
                )
                if args.once:
                    return 1
                time.sleep(1.0)

            time.sleep(max(0.0, LOOP_INTERVAL - (time.monotonic() - started)))
    finally:
        if audio is not None:
            audio.close()
        if stick is not None:
            stick.close()
        if voice_worker is not None:
            voice_worker.close()
        if command_eye is not None:
            command_eye.close()
        if closing_command_eyes is not None:
            closing_command_eyes.close()
        if caption_worker is not None:
            caption_worker.close()
        if debug_worker is not None:
            debug_worker.close()
        if eyes is not None:
            try:
                render_eyes(eyes, None, None, static_idle=not tracking_enabled)
            finally:
                eyes.close()
        if detector is not None:
            detector.release()
        if yolo_detector is not None:
            yolo_detector.release()
        publish_status(
            running=False,
            transcription_eye_enabled=caption_worker is not None,
            transcription_eye_display=args.transcription_eye,
            transcription_eye_frames=0 if caption_worker is None else caption_worker.frame_count,
            transcription_eye_error=None if caption_worker is None else caption_worker.error,
            voice_emotions_enabled=voice_worker is not None,
            voice_emotions_error=None if voice_worker is None else voice_worker.error,
            expression_source=None,
            last_voice_emotion=last_voice_emotion,
            last_voice_utterance_id=last_voice_utterance_id,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
