# /// script
# requires-python = ">=3.10,<3.11"
# dependencies = ["fal"]
# ///
"""Build a venue map from all three walk-A loops on a fal H100.

Usage (on the Mac, FAL_KEY in ./.env):
  set -a; . ./.env; set +a
  uv run --python 3.10 robomap/mapping/fal_remap.py probe
  uv run --python 3.10 robomap/mapping/fal_remap.py extract
  uv run --python 3.10 robomap/mapping/fal_remap.py match
  uv run --python 3.10 robomap/mapping/fal_remap.py map --mapper global
  uv run --python 3.10 robomap/mapping/fal_remap.py map --mapper incremental

Input on fal storage: /data/venue/walk-a-frames.tar (walk-a/frames/loop1..3/*.jpg).
Output on fal storage, folder /data/venue/remap/:
  features.db           CPU SIFT features, same settings as pipeline.extract
  matched.db            features + verified matches (renamed to map.db by hand after mapping)
  model-<mapper>.tar    the map of one mapper (folder model-<mapper>/)
  summary-<mapper>.json frames placed, pieces, mean reprojection error, timings

Each stage is one call on a fresh or warm runner. A stage copies its input from /data to the
runner's own disk, works there, and writes its result back to /data.
"""
import argparse
import json
import time

import fal

STORE = "/data/venue"
OUT = f"{STORE}/remap"
WORK = "/tmp/m1"                       # the m1 root on the runner: image names stay walk-a/frames/loopN/00001.jpg
LOOPS = ["walk-a/frames/loop1", "walk-a/frames/loop2", "walk-a/frames/loop3"]


@fal.function(
    "virtualenv",
    python_version="3.10",
    requirements=["pycolmap-cuda12==4.2.1", "numpy"],
    machine_type="GPU-H100",
    keep_alive=30,
    request_timeout=4 * 3600,
    max_concurrency=2,
)
def remote(stage: str, opts: dict) -> dict:
    import os
    import shutil
    import subprocess
    import tarfile
    import urllib.request
    from pathlib import Path

    os.environ.setdefault("GLOG_minloglevel", "1")
    import pycolmap

    pycolmap.logging.minloglevel = 1
    root, out, work = Path(WORK), Path(OUT), Path(WORK) / "out"
    out.mkdir(parents=True, exist_ok=True)
    work.mkdir(parents=True, exist_ok=True)
    threads = os.cpu_count()
    clock = time.time()
    info = {"stage": stage, "cpus": threads}

    def say(text: str) -> None:
        print(f"[remap {time.time() - clock:6.0f} s] {text}", flush=True)

    def unpack_frames() -> list[str]:
        if not (root / LOOPS[-1]).exists():
            with tarfile.open(f"{STORE}/walk-a-frames.tar") as tar:
                tar.extractall(root)
        names = []
        for folder in LOOPS:
            found = sorted(str(p.relative_to(root)) for p in (root / folder).glob("*.jpg"))
            info[f"frames {Path(folder).name}"] = len(found)
            names += found
        return names

    def per_loop(names: list[str]) -> dict:
        return {Path(f).name: sum(1 for n in names if n.startswith(f + "/")) for f in LOOPS}

    if stage == "probe":
        info["nvidia-smi"] = subprocess.run(["nvidia-smi", "-L"], capture_output=True, text=True).stdout.strip()
        info["cuda"] = pycolmap.has_cuda
        info["version"] = pycolmap.__version__
        info["disk"] = shutil.disk_usage("/tmp").free // 2**30
        with tarfile.open(f"{STORE}/walk-a-frames.tar") as tar:
            members = [m.name for m in tar.getmembers() if m.name.endswith(".jpg")]
        info["tar frames"] = len(members)
        info["tar first"] = sorted(members)[0]
        return info

    if stage == "extract":
        names = unpack_frames()
        db = work / "features.db"
        db.unlink(missing_ok=True)
        reader = pycolmap.ImageReaderOptions()
        reader.camera_model = "SIMPLE_RADIAL"
        options = pycolmap.FeatureExtractionOptions()
        options.max_image_size = 1280
        options.sift.max_num_features = opts["max_features"]
        options.num_threads = threads
        # CPU SIFT on purpose: the live service extracts query pictures with CPU SIFT on the Halo
        pycolmap.extract_features(db, root, image_names=names, camera_mode=pycolmap.CameraMode.PER_FOLDER,
                                  reader_options=reader, extraction_options=options, device=pycolmap.Device.cpu)
        info["extract seconds"] = round(time.time() - clock)
        shutil.copy(db, out / "features.db")
        say(f"features for {len(names)} frames -> {out / 'features.db'}")
        return info

    if stage == "match":
        names = unpack_frames()
        db = work / "matched.db"
        # resume: COLMAP skips the pairs that the database already holds
        shutil.copy(out / ("matched.db" if (out / "matched.db").exists() else "features.db"), db)
        matching = pycolmap.FeatureMatchingOptions()
        matching.num_threads = threads
        matching.gpu_index = ",".join(["0"] * opts["gpu_threads"])
        saved = [time.time()]

        def checkpoint() -> None:
            shutil.copy(db, out / "matched.db.part")
            os.replace(out / "matched.db.part", out / "matched.db")
            saved[0] = time.time()
            say("checkpoint -> matched.db")

        def run(group: str, pairs: list) -> bool:
            """Match the pairs in chunks. False when the time budget ran out."""
            pair_file = work / "pairs-chunk.txt"
            pairing = pycolmap.ImportedPairingOptions()
            pairing.match_list_path = pair_file
            started = time.time()
            for k in range(0, len(pairs), opts["chunk"]):
                part = pairs[k:k + opts["chunk"]]
                pair_file.write_text("".join(f"{a} {b}\n" for a, b in part))
                t = time.time()
                pycolmap.match_image_pairs(db, matching_options=matching, pairing_options=pairing, device=pycolmap.Device.cuda)
                say(f"{group}: {k + len(part)} of {len(pairs)} pairs, {len(part) / (time.time() - t):.0f} pairs/s")
                if time.time() - saved[0] > 900:
                    checkpoint()
                if time.time() - clock > opts["budget"]:
                    return False
            info[f"{group} pairs"] = len(pairs)
            info[f"{group} seconds"] = round(time.time() - started)
            return True

        # 1. neighbours in time inside each loop
        sequential = []
        for folder in LOOPS:
            loop = [n for n in names if n.startswith(folder + "/")]
            sequential += [(loop[i], loop[j]) for i in range(len(loop)) for j in range(i + 1, min(i + 1 + opts["overlap"], len(loop)))]
        # 2. image retrieval (vocabulary tree): each frame against its most similar frames of all loops
        tree = work / "vocab_tree.bin"
        if not tree.exists():
            urllib.request.urlretrieve(opts["vocab_url"], tree)
        retrieval_options = pycolmap.VocabTreePairingOptions()
        retrieval_options.num_images = opts["retrieval"]
        retrieval_options.vocab_tree_path = tree
        retrieval_options.num_threads = threads
        database = pycolmap.Database.open(db)
        name_of = {i.image_id: i.name for i in database.read_all_images()}
        t = time.time()
        retrieved = pycolmap.VocabTreePairGenerator(retrieval_options, database).all_pairs()
        database.close()
        known = set(sequential)
        retrieval = sorted({tuple(sorted((name_of[a], name_of[b]))) for a, b in retrieved} - known)
        say(f"retrieval pairs: {len(retrieval)} new in {time.time() - t:.0f} s")
        known |= set(retrieval)
        # 3. every loop_step-th frame of all loops against each other, as in pipeline.cmd_map
        sparse = names[::opts["loop_step"]]
        cross = sorted({(x, y) for i, x in enumerate(sparse) for y in sparse[i + 1:]} - known)
        finished = run("sequential", sequential) and run("retrieval", retrieval) and run("cross", cross)
        info["finished"] = finished
        database = pycolmap.Database.open(db)
        geometries = database.read_two_view_geometry_num_inliers()
        database.close()
        info["verified pairs"] = sum(1 for n in geometries[1] if n >= 15)
        checkpoint()
        say(json.dumps(info))
        return info

    if stage == "map":
        names = unpack_frames()
        db = work / "matched.db"
        if not db.exists():
            shutil.copy(out / "matched.db", db)
        mapper = opts["mapper"]
        sparse = work / f"sparse-{mapper}"
        shutil.rmtree(sparse, ignore_errors=True)
        sparse.mkdir()
        t = time.time()
        if mapper == "global":
            options = pycolmap.GlobalPipelineOptions()
            options.num_threads = threads
            options.min_model_size = 10
            models = pycolmap.global_mapping(db, root, sparse, options=options)
        else:
            options = pycolmap.IncrementalPipelineOptions()
            options.num_threads = threads
            options.min_model_size = 10
            count = [0]

            def progress() -> None:
                count[0] += 1
                if count[0] % 250 == 0:
                    say(f"incremental: {count[0]} frames tried")

            models = pycolmap.incremental_mapping(db, root, sparse, options=options, next_image_callback=progress)
        info["mapping seconds"] = round(time.time() - t)
        pieces = sorted(models.values(), key=lambda m: -m.num_reg_images())
        info["pieces"] = [m.num_reg_images() for m in pieces]
        say(f"{mapper} mapping: {info['mapping seconds']} s, pieces {info['pieces']}")
        if not pieces:
            return info
        best = pieces[0]
        placed = [i.name for i in best.images.values() if i.has_pose]
        info["placed"] = len(placed)
        info["of"] = len(names)
        info["placed per loop"] = per_loop(placed)
        info["points"] = best.num_points3D()
        info["mean error px"] = round(best.compute_mean_reprojection_error(), 3)
        info["cameras"] = {c.camera_id: [c.model.name, c.width, c.height, [round(float(v), 4) for v in c.params]]
                           for c in best.cameras.values()}
        model_dir = work / f"model-{mapper}"
        shutil.rmtree(model_dir, ignore_errors=True)
        model_dir.mkdir()
        best.write(model_dir)
        with tarfile.open(out / f"model-{mapper}.tar", "w") as tar:
            tar.add(model_dir, arcname=f"model-{mapper}")
        (out / f"summary-{mapper}.json").write_text(json.dumps(info, indent=1))
        say(json.dumps(info))
        return info

    raise ValueError(f"unknown stage {stage}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=["probe", "extract", "match", "map"])
    parser.add_argument("--max-features", type=int, default=4096)
    parser.add_argument("--overlap", type=int, default=15, help="match each frame with this many next frames of its loop")
    parser.add_argument("--loop-step", type=int, default=10, help="every n-th frame of all loops is matched with all others")
    parser.add_argument("--retrieval", type=int, default=30, help="vocabulary-tree pairs per frame")
    parser.add_argument("--gpu-threads", type=int, default=4, help="matcher threads on the one GPU")
    parser.add_argument("--chunk", type=int, default=5000, help="pairs per matching call (progress and checkpoints)")
    parser.add_argument("--budget", type=int, default=2400, help="match: stop after this many seconds, the result is kept")
    parser.add_argument("--vocab-url", default="https://github.com/colmap/colmap/releases/download/3.11.1/"
                                               "vocab_tree_faiss_flickr100K_words256K.bin")
    parser.add_argument("--mapper", choices=["global", "incremental"], default="global")
    a = parser.parse_args()
    opts = {"max_features": a.max_features, "overlap": a.overlap, "loop_step": a.loop_step, "retrieval": a.retrieval,
            "gpu_threads": a.gpu_threads, "vocab_url": a.vocab_url, "mapper": a.mapper, "chunk": a.chunk, "budget": a.budget}
    start = time.time()
    print(f"[remap] {a.stage} started {time.strftime('%H:%M:%S')}", flush=True)
    result = remote(a.stage, opts)
    print(json.dumps(result, indent=1))
    print(f"[remap] {a.stage} took {time.time() - start:.0f} s wall time (runner setup included)", flush=True)


if __name__ == "__main__":
    main()
