"""The learned features of the map and of each live picture: SuperPoint keypoints, LightGlue matches and a MegaLoc
place descriptor.

The map build (mapping/fal_neural_map.py, on a fal.ai GPU) and the locate service (on the Mac) both use this module,
so a map frame and a live picture get their features in exactly the same way. Keep it free of robomap imports: the
map build sends the text of this file to the GPU runner.

Keypoint coordinates are pixels of the full picture, with the centre of the top-left pixel at (0, 0). COLMAP puts that
centre at (0.5, 0.5): add COLMAP_SHIFT before a keypoint goes to COLMAP.
"""
import cv2
import numpy as np
import torch

MAX_KEYPOINTS = 2048    # SuperPoint keypoints per picture
FEATURE_SIDE = 1024     # SuperPoint sees the picture with this longest side
PLACE_SIDE = 322        # MegaLoc sees the picture with this shorter side
PATCH = 14              # MegaLoc (DINOv2) works on 14-pixel patches
COLMAP_SHIFT = 0.5
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def pick_device() -> torch.device:
    if torch.cuda.is_available():
        return torch.device("cuda")
    if torch.backends.mps.is_available():
        return torch.device("mps")
    return torch.device("cpu")


def decode(jpeg: bytes) -> np.ndarray | None:
    """BGR picture of a JPEG, or None when the bytes are no picture."""
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


class Models:
    """SuperPoint, LightGlue and MegaLoc on one device. Loading takes a few seconds; keep one instance."""

    def __init__(self, device: torch.device | None = None):
        from lightglue import LightGlue, SuperPoint
        self.device = device or pick_device()
        self.superpoint = SuperPoint(max_num_keypoints=MAX_KEYPOINTS).eval().to(self.device)
        self.lightglue = LightGlue(features="superpoint").eval().to(self.device)
        # trust_repo: torch.hub would otherwise ask on standard input, which carries the requests of the service
        self.megaloc = torch.hub.load("gmberton/MegaLoc", "get_trained_model", trust_repo=True, verbose=False)
        self.megaloc = self.megaloc.eval().to(self.device)

    @torch.inference_mode()
    def features(self, bgr: np.ndarray) -> dict:
        """Keypoints (N x 2, float32, full-picture pixels), descriptors (N x 256, float16) and the picture size."""
        height, width = bgr.shape[:2]
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        scale = FEATURE_SIDE / max(width, height)
        if scale < 1:
            gray = cv2.resize(gray, (round(width * scale), round(height * scale)), interpolation=cv2.INTER_AREA)
        image = torch.from_numpy(gray).to(self.device, torch.float32).div_(255)[None, None]
        found = self.superpoint({"image": image})
        stretch = np.array([width / gray.shape[1], height / gray.shape[0]], dtype=np.float32)
        keypoints = (found["keypoints"][0].cpu().numpy() + 0.5) * stretch - 0.5
        return {"keypoints": keypoints.astype(np.float32),
                "descriptors": found["descriptors"][0].cpu().numpy().astype(np.float16),
                "size": np.array([width, height], dtype=np.int32)}

    @torch.inference_mode()
    def place(self, bgr: np.ndarray) -> np.ndarray:
        """MegaLoc descriptor of the whole picture: a unit vector (float32). Similar places give a large dot product."""
        height, width = bgr.shape[:2]
        scale = PLACE_SIDE / min(width, height)
        size = (max(PATCH, round(width * scale / PATCH) * PATCH), max(PATCH, round(height * scale / PATCH) * PATCH))
        rgb = cv2.cvtColor(cv2.resize(bgr, size, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
        image = torch.from_numpy((rgb.astype(np.float32) / 255 - MEAN) / STD).permute(2, 0, 1)[None].to(self.device)
        return self.megaloc(image)[0].float().cpu().numpy()

    def _side(self, features: dict) -> dict:
        return {"keypoints": torch.from_numpy(np.asarray(features["keypoints"], np.float32))[None].to(self.device),
                "descriptors": torch.from_numpy(np.asarray(features["descriptors"], np.float32))[None].to(self.device),
                "image_size": torch.from_numpy(np.asarray(features["size"], np.float32))[None].to(self.device)}

    @torch.inference_mode()
    def match(self, query: dict, others: list[dict]) -> list[np.ndarray]:
        """LightGlue matches of `query` with each of `others`: per other, an M x 2 array of (query index, other index).
        One pair at a time: batched pairs fail on MPS (PyTorch 2.9, "Invalid buffer size")."""
        side0 = self._side(query)
        found = []
        for other in others:
            result = self.lightglue({"image0": side0, "image1": self._side(other)})
            found.append(result["matches"][0].cpu().numpy())
        return found
