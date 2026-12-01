# Hand Pose Models

Reproducible download, static-shape conversion, and `W8A16` static QDQ quantization scripts for the vision models used by `RTMPoseHandStereoBackend` on Arduino VENTUNO Q (`Qualcomm Hexagon HTP`).

## Model Sources

All base weights originate from [OpenMMLab MMPose](https://github.com/open-mmlab/mmpose) (`rtmposev1/onnx_sdk`, ONNX opset 11).

| Model | Role | Input -> Output | Upstream Archive |
| :--- | :--- | :--- | :--- |
| `rtmdet_nano_hand` | Stage 1 hand detector | `(1, 3, 320, 320)` BGR float32 -> `dets (1, N, 5)`, `labels (1, N)` | [rtmdet_nano_8xb32-300e_hand-267f9c8f.zip](https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmdet_nano_8xb32-300e_hand-267f9c8f.zip) |
| `rtmpose_m_hand5` | Stage 2 2D hand pose estimator | `(B, 3, 256, 256)` RGB float32 -> `simcc_x (B, 21, 512)`, `simcc_y (B, 21, 512)` | [rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.zip](https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.zip) |

## Download and Conversion

Binary weights are excluded from Git and generated under `models/rtmpose_hand/`. Run download and conversion on the `x86_64` host; static-shape export and quantization run in isolated `uv run --with` environments without modifying the root `.venv`.

```bash
# 1. Download original ONNX models and verify SHA-256 checksums (stdlib only)
python3 models/download_rtmpose_hand.py

# 2. Export static-shape ONNX models (end2end_b1.onnx, end2end_b2.onnx) for Hexagon HTP
uv run --with onnx --with onnxsim \
  python3 models/download_rtmpose_hand.py --make-static

# 3. Generate the default W8A16 static QDQ quantized model (end2end_b2_w8a16.onnx)
#    Requires a calibration dataset directory containing manifest.json and videos/
uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
  python3 models/quantize_rtmpose_int8.py --dataset-dir <calibration_dataset_dir>
```

- `download_rtmpose_hand.py`: `--out-dir <path>`, `--force`, `--verify-only`, `--make-static`
- `quantize_rtmpose_int8.py`: `--dataset-dir <path>`, `--max-frames <int>` (default: `120`), `--workspace-root <path>`, `--include-w8a8`

## W8A16 Quantization

- **Calibration**: `MinMax` static QDQ quantization over 120 frames sampled from the calibration dataset (`per_channel=True`, `WeightSymmetric=True`, `ActivationSymmetric=False`).
- **Precision policy**:
  - `rtmpose_m_hand5` uses `W8A16` (8-bit weights, 16-bit activations, ONNX opset 21) as the default (`precision:=w8a16`). `W8A8` (opset 11) fails on Hexagon HTP due to SimCC coordinate regression sensitivity. `W8A16` reduces HTP inference time by 30% (`5.11 -> 3.58 ms`) and HTP context size by 48.5% (`29.5 -> 15.1 MB`) while preserving detection rate (`76.33% -> 76.64%`, `PA-MPJPE +0.57 mm`).
  - `rtmdet_nano_hand` remains `FP16` to preserve hand detection recall.

## Target Deployment

Synchronize the generated weights from the host to the target workspace:

```bash
tools/target_sync.sh \
  --remote-dir /home/arduino/workspace/ventunoq-fast-teleop \
  --path models
```

For target execution and precision selection, see [ros2/README.md](../ros2/README.md).
