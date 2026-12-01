#!/usr/bin/env python3
"""Reproducibly download OpenMMLab RTMDet-Nano Hand & RTMPose-m Hand5 ONNX models.

Uses only the Python 3 standard library to download, extract, and verify SHA-256
checksums of the official OpenMMLab ONNX SDK archives.

For Qualcomm Hexagon NPU (QNN HTP), static-shape ONNX models (batch=1, batch=2)
can be generated on the x86_64 host via isolated `uv run --with`:

    uv run --with onnx --with onnxsim python3 models/download_rtmpose_hand.py --make-static
"""

from __future__ import annotations

import argparse
import hashlib
import io
import urllib.request
import zipfile
from pathlib import Path

USER_AGENT = "ventunoq-fast-teleop-models/1.0"

ARCHIVES = {
    "rtmdet_nano_hand": {
        "url": "https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmdet_nano_8xb32-300e_hand-267f9c8f.zip",
        "sha256": {
            "end2end.onnx": "568d3ea97a5b142488366b67e036b6a5cb0a1fef9087a710cb8e66b6979fbac2",
            "pipeline.json": "1cfed7b50641301f5b92da0629c263306c5d99818cb58b240923f7d4aa7e6060",
            "deploy.json": "245495bae917740d2dd3f252d3c784c5325b6645b917a7a265156c12d251f15a",
            "detail.json": "ddbc7e74ef16c49f3cf8dc0fac5ad643ae9d6c881016b5e0b2a5c7a5bacc5656",
        },
    },
    "rtmpose_m_hand5": {
        "url": "https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.zip",
        "sha256": {
            "end2end.onnx": "39e858936bca0f94c09847d4e70b68a51d6c0adac61f36b457fcadb54621cd29",
            "pipeline.json": "86e6ee3d71e713abc454e44359e4c44a77da4514bcbff69307f7623239e9dc41",
            "deploy.json": "42cdb5a0b67478b5650aa499a9c2ba7f852d5c168e1b482c330b57f4cc2c324e",
            "detail.json": "3d20869530eb9ab9499d8fca0b036d1103749e65c29c6d0b400923f19dd76a7e",
        },
    },
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def download_and_extract(base_dir: Path, force: bool = False) -> None:
    for subdir, spec in ARCHIVES.items():
        dst = base_dir / subdir
        dst.mkdir(parents=True, exist_ok=True)
        expected_files = tuple(spec["sha256"].keys())
        need = force or any(not (dst / f).exists() for f in expected_files)
        if not need:
            print(f"[skip] {dst} already exists")
            continue
        url = spec["url"]
        print(f"[download] {url}")
        req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(req, timeout=120) as resp:
            raw = resp.read()
        with zipfile.ZipFile(io.BytesIO(raw)) as zf:
            for member in zf.infolist():
                if member.is_dir():
                    continue
                fname = Path(member.filename).name
                if fname in expected_files:
                    out = dst / fname
                    out.write_bytes(zf.read(member))
                    print(f"[extracted] {out} ({out.stat().st_size / 1e6:.2f} MB)")


def verify_all(base_dir: Path) -> bool:
    ok = True
    for subdir, spec in ARCHIVES.items():
        dst = base_dir / subdir
        for fname, expected in spec["sha256"].items():
            fpath = dst / fname
            if not fpath.exists():
                print(f"[missing] {fpath}")
                ok = False
                continue
            actual = sha256_file(fpath)
            if actual != expected:
                print(f"[mismatch] {fpath}: expected {expected}, got {actual}")
                ok = False
            else:
                print(f"[ok] {fpath} ({fpath.stat().st_size / 1e6:.2f} MB)")
    return ok


def make_static_rtmpose(base_dir: Path, force: bool = False) -> None:
    """Create static-shape ONNX models (batch=1, batch=2) for QNN HTP delegation.

    Requires `onnx` and `onnxsim` (run via `uv run --with onnx --with onnxsim`).
    """
    import onnx
    from onnxsim import simplify

    src = base_dir / "rtmpose_m_hand5" / "end2end.onnx"
    if not src.exists():
        raise FileNotFoundError(f"Source model not found: {src}")

    for batch in (1, 2):
        dst = base_dir / "rtmpose_m_hand5" / f"end2end_b{batch}.onnx"
        if dst.exists() and not force:
            print(f"[skip] {dst} already exists")
            continue
        model = onnx.load(str(src))
        model_simp, check = simplify(
            model,
            overwrite_input_shapes={"input": [batch, 3, 256, 256]},
        )
        if not check:
            raise RuntimeError(f"onnxsim validation failed for batch={batch}")
        onnx.save(model_simp, str(dst))
        print(f"[static] {dst} ({dst.stat().st_size / 1e6:.2f} MB, batch={batch})")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Download OpenMMLab RTMDet-Nano Hand & RTMPose-m Hand5 ONNX models"
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "rtmpose_hand",
        help="Destination root directory",
    )
    parser.add_argument("--force", action="store_true", help="Re-download/regenerate existing files")
    parser.add_argument("--verify-only", action="store_true", help="Only verify SHA-256 checksums")
    parser.add_argument(
        "--make-static",
        action="store_true",
        help="Generate static-shape batch=1 and batch=2 ONNX files (use with `uv run --with onnx --with onnxsim`)",
    )
    args = parser.parse_args()

    base_dir: Path = args.out_dir.resolve()
    if not args.verify_only:
        download_and_extract(base_dir, force=args.force)

    if not verify_all(base_dir):
        raise SystemExit(1)

    if args.make_static:
        make_static_rtmpose(base_dir, force=args.force)


if __name__ == "__main__":
    main()
