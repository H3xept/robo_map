"""The learned features of the map and of each live picture: SuperPoint keypoints, LightGlue matches and a MegaLoc
place descriptor.

The map build (mapping/fal_neural_map.py, on a fal.ai GPU) and the locate service (on the Mac) both use this module,
so a map frame and a live picture get their features in exactly the same way. Keep it free of robomap imports: the
map build sends the text of this file to the GPU runner.

Keypoint coordinates are pixels of the full picture, with the centre of the top-left pixel at (0, 0). COLMAP puts that
centre at (0.5, 0.5): add COLMAP_SHIFT before a keypoint goes to COLMAP.

The weights come from a local folder (`fetch` fills it once), so the models load without the network:
  checkpoints/  SuperPoint and LightGlue (torch.hub cache names, which LightGlue looks for)
  megaloc/      the MegaLoc model code and its weights
Download once: `python robomap/locator/neural.py data/map/weights` (part of `just locator-venv`).
"""
import importlib.util
import sys
import urllib.request
from pathlib import Path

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

# Each weight file: path in the weights folder, and its pinned download address.
WEIGHTS = {
    "checkpoints/superpoint_v1.pth":
        "https://github.com/cvg/LightGlue/releases/download/v0.1_arxiv/superpoint_v1.pth",
    "checkpoints/superpoint_lightglue_v0-1_arxiv.pth":
        "https://github.com/cvg/LightGlue/releases/download/v0.1_arxiv/superpoint_lightglue.pth",
    "megaloc/megaloc_model.py":
        "https://raw.githubusercontent.com/gmberton/MegaLoc/5fe0dd697c4a70ba3e23607f6716ab3c606b16db/megaloc_model.py",
    "megaloc/model.safetensors":
        "https://huggingface.co/gberton/MegaLoc/resolve/a0f34722c4297ff787e022433799250180860af7/model.safetensors",
}


def fetch(weights: Path) -> None:
    """Download each missing weight file into `weights`."""
    for name, url in WEIGHTS.items():
        path = weights / name
        if path.exists():
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[weights] {name} <- {url}", flush=True)
        part = path.with_name(path.name + ".part")
        with urllib.request.urlopen(url) as response, part.open("wb") as file:
            while chunk := response.read(1 << 20):
                file.write(chunk)
        part.rename(path)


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
    """SuperPoint, LightGlue and MegaLoc on one device, from the weights folder only. Loading takes a few seconds;
    keep one instance."""

    def __init__(self, weights: Path, device: torch.device | None = None):
        missing = [name for name in WEIGHTS if not (weights / name).exists()]
        if missing:
            raise FileNotFoundError(f"weights missing in {weights}: {missing}. Download them once with "
                                    f"`python robomap/locator/neural.py {weights}` (or `just locator-venv`).")
        from lightglue import LightGlue, SuperPoint
        from safetensors.torch import load_file
        self.device = device or pick_device()
        # LightGlue reads its weights from the torch.hub cache. Pointed at the folder, it finds them there and
        # downloads nothing.
        torch.hub.set_dir(str(weights))
        self.superpoint = SuperPoint(max_num_keypoints=MAX_KEYPOINTS).eval().to(self.device)
        self.lightglue = LightGlue(features="superpoint").eval().to(self.device)
        spec = importlib.util.spec_from_file_location("megaloc_model", weights / "megaloc" / "megaloc_model.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.megaloc = module.MegaLoc()
        self.megaloc.load_state_dict(load_file(str(weights / "megaloc" / "model.safetensors")))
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


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: python robomap/locator/neural.py <weights folder>")
    fetch(Path(sys.argv[1]))
    print(f"[weights] all {len(WEIGHTS)} files in {sys.argv[1]}")
