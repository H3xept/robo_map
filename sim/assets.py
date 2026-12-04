"""Download the M3 robot models release into sim/assets/ on first use."""

import hashlib
import io
import shutil
import tarfile
import tempfile
import urllib.request
from pathlib import Path

RELEASE = "https://github.com/mimicverse/onboard/releases/download/m3-linux-v0.1.0"
# SHA-256 of the archives published with the m3-linux-v0.1.0 release.
ARCHIVES = {
    "m3-mjcf": "b48c8fce29c6736a9713fa8cd3a01d9ca33d54424472ec11efc798502cfbd366",
    "m3-onnx": "425f25208a9a0c68232e858b901b23d1d4337ac28b3ca67b4ddef5941c681b9f",
}
ASSETS = Path(__file__).resolve().parent / "assets"


def ensure_assets() -> Path:
    """Return the assets directory, downloading and verifying missing archives."""
    ASSETS.mkdir(exist_ok=True)
    for name, digest in ARCHIVES.items():
        if (ASSETS / name).is_dir():
            continue
        print(f"Downloading {name}.tar.gz from {RELEASE}")
        with urllib.request.urlopen(f"{RELEASE}/{name}.tar.gz") as response:
            data = response.read()
        if hashlib.sha256(data).hexdigest() != digest:
            raise RuntimeError(f"{name}.tar.gz does not match the pinned release SHA-256")
        # Extract next to the target and rename, so an interrupted run leaves no partial tree.
        with tempfile.TemporaryDirectory(dir=ASSETS) as staging:
            with tarfile.open(fileobj=io.BytesIO(data)) as archive:
                archive.extractall(staging, filter="data")
            shutil.move(Path(staging) / name, ASSETS / name)
    return ASSETS


if __name__ == "__main__":
    print(ensure_assets())
