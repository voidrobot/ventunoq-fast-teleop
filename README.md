# ventunoq-fast-teleop

Arduino VENTUNO Q (`Qualcomm Dragonwing QCS8275`)에서 [`realsense-qcom-bolt`](ros2/extern/realsense-qcom-bolt)의 **Qualcomm QIRP DMA-BUF Zero-Copy** 파이프라인을 실증하는 비전 기반 로봇 핸드 원격 조작 애플리케이션이다.

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](ros2/README.md)
[![Platform](https://img.shields.io/badge/Target-Arduino%20VENTUNO%20Q%20(QCS8275)-00979D)](ros2/README.md)
[![NPU](https://img.shields.io/badge/Accelerator-Hexagon%20HTP%20%7C%20Vulkan-3253DC)](models/README.md)

---

## 개요

이 저장소는 Intel RealSense D455의 RGB(`rgb8`) + IR 스테레오(`mono8`) 3개 스트림을 60 Hz로 캡처해 단일 `rclcpp_components` 컨테이너(`component_container_mt`, 빅코어 `CPU 0–3` 고정) 내부에서 QIRP DMA-BUF Zero-Copy(지연 CPU 캐시 동기화)로 전달하고, 입력 어댑터 2:1 스킵(`frame_stride=2`)·Adreno 623 GPU Vulkan Compute 전처리(`run_batch2`)·Hexagon HTP `W8A16` NPU 추론(`OrtIoBinding`)·C++17 로봇 핸드 리타게팅까지 30 FPS로 처리하는 전체 스택을 제공한다.

- **타겟 보드 (`ventuno-q`, `aarch64`)**: 카메라 캡처(`realsense_qcom_bolt`), `rgb8`/`mono8` DMA-BUF Zero-Copy 입력 어댑터(`QirpDmaInputAdapter` | `StandardInputAdapter`)·Adreno 623 Vulkan 전처리·Hexagon HTP `W8A16` NPU 추론(`teleop_detection`), C++17 `dex-retargeting` 솔버(`teleop_action`), 선택적 출력 어댑터(`teleop_output_adapter`)를 단일 프로세스 인트라프로세스 통신으로 실행한다.
- **실측 성능 (`848×480@60` + `frame_stride=2` 30 Hz 추론, `CPU 0–3` 격리)**: 카메라 원본 프레임 CPU 복사 `0 MB/프레임` 및 GPU 전용 스트림 CPU 캐시 동기화 생략, 카메라 노출→수신 지연(`Xfer`) `21.43 ms`(P95 `22.60 ms`), 후처리(`post`) `0.10–0.15 ms`, 리타게팅(`avg_retarget`) `0.16–0.35 ms`, `W8A16` HTP 컨텍스트 캐시 `15 MB`(`FP16` `29 MB` 대비 `-48.3%`).
- **디버그 오버레이 (`DebugOverlayPublisher`)**: `HandPoseNode` 내부 Fire-and-Forget 워커 스레드(`overlay_worker`, 리틀코어 `CPU 4–7` · `nice +10` 격리)가 구독자가 존재할 때만 스켈레톤과 FreeType2 고정폭 4행 OSD(`DET` · `Xfer` · `Pose` · `Rtgt`, 지연 5종 EMA `alpha=0.2`)를 합성해 `/teleop_debug/overlay/image/compressed` (JPEG, ~0.33 MB/s)로 발행한다. 외부 구독자가 없으면 CPU 매핑·복사·인코딩 비용이 0이며, 원본 카메라 토픽에 외부 DDS 구독을 붙이지 않으므로 `BoltNode`의 `TypeAdapter` 동기 블로킹을 우회한다.
- **호스트 PC (`x86_64`)**: 네이티브 ROS 2 설치 없이 `host-ros2` Docker로 2D 오버레이 시청과 bag 녹화·재생을 실행하고, 독립 `uv` 환경(`visualize/`)으로 3D SAPIEN 로봇 핸드를 렌더링한다.

---

## 시스템 구조

```mermaid
flowchart LR
    subgraph TARGET["Arduino VENTUNO Q (component_container_mt, intra-process)"]
        CAM["BoltNode (realsense_qcom_bolt)<br/>D455 RGB(rgb8) + IR1/IR2(mono8)"]
        DET["HandPoseNode (teleop_detection)<br/>Adreno 623 Vulkan (Zero-Copy) + Hexagon HTP (NPU)"]
        DBG["DebugOverlayPublisher<br/>Worker Thread (JPEG, 구독 시 활성)"]
        ACT["HandRetargetingNode (teleop_action)<br/>C++17 Pinocchio + NLopt"]
        OUT_U["VisualizerOutputNode (teleop_output_adapter)<br/>옵셔널 (visualizer)"]
        OUT_R["RosJointOutputNode (teleop_output_adapter)<br/>옵셔널 (ros_joint)"]

        CAM -- "color: qrb_ros::Image (DMA-BUF)<br/>infra1/2: DmaImage (DMA-BUF)" --> DET
        DET -- "HandPose3D (intra-process)" --> ACT
        DET -. "Fire-and-Forget (2-Slot)" .-> DBG
        ACT -- "HandJointTargets (intra-process)" --> OUT_U
        ACT -- "HandJointTargets (intra-process)" --> OUT_R
    end

    subgraph HOST["Host PC (x86_64, LAN)"]
        V2D["tools/view_overlay.sh<br/>host-ros2 Docker (OpenCV)"]
        V3D["visualize/ (teleop-visualize)<br/>Native uv + SAPIEN 3D"]
    end

    DBG -- "/teleop_debug/overlay/image/compressed<br/>(DDS, ~0.33 MB/s)" --> V2D
    OUT_U -- "Joint Targets<br/>(UDP :9870)" --> V3D
```

---

## 저장소 구조

| 경로 | 실행 위치 | 역할 | 세부 문서 |
| :--- | :--- | :--- | :--- |
| `ros2/src/` | 타겟 (`aarch64`) | 자체 C++ ROS 2 패키지 (`teleop_interfaces`, `teleop_detection`, `teleop_action`, `teleop_output_adapter`, `teleop_bringup`) | [ros2/README.md](ros2/README.md) |
| `ros2/extern/` | 타겟 (`aarch64`) | 외부 ROS 2 서브모듈 (`realsense-qcom-bolt`) | [ros2/colcon.meta](ros2/colcon.meta) |
| `sdk/` | 타겟 (`aarch64`) | 외부 C++ SDK 서브모듈 (`librealsense` `v2.59.1`, `RSUSB` 전용 빌드) | [ros2/colcon.meta](ros2/colcon.meta) |
| `tools/` | 호스트 (`x86_64`) | 무빌드 대칭 진입점 (`record_bag.sh`, `play_bag_e2e.sh`, `view_overlay.sh`, `check_drop.sh`) 및 `internal/` | [tools/README.md](tools/README.md) |
| `visualize/` | 호스트 (`x86_64`) | ROS 비의존 실시간 SAPIEN 3D 로봇 핸드 뷰어 및 6종 핸드 에셋 | [visualize/README.md](visualize/README.md) |
| `models/` | 호스트 변환 / 타겟 추론 | 비전 모델 다운로드·정적 Shape 변환·`W8A16` 양자화 스크립트 | [models/README.md](models/README.md) |
| `colcon_ws/` | 타겟 / 호스트 격리 | `colcon` 빌드 산출물 (`build/`, `install/`, `log/`) 단일 격리 루트 (Git 제외) | [ros2/README.md](ros2/README.md) |
| `dataset/rosbags/` | 호스트 (`x86_64`) | D455 테스트용 `.mcap` ros2 bag 저장 위치 (Git·타겟 동기화 제외) | [tools/README.md](tools/README.md) |
| `dev_docs/` | 공통 | 하드웨어·모델 최적화 조사, 통합 계획서 및 A/B 벤치마크 보고서 (타겟 동기화 제외) | [dev_docs/](dev_docs/) |
| `archive/` | 오프라인 보관 | 모델 연구·데이터셋 벤치마크 아카이브 (타겟 동기화 제외) | — |

---

## 요구 사항

### 타겟 보드
- **하드웨어**: Arduino VENTUNO Q (`Qualcomm Dragonwing QCS8275`, USB-C PD 65W 전원)
- **카메라**: Intel RealSense D455 (USB 3.2 연결)
- **OS 및 스택**: Ubuntu 24.04.5 LTS (`aarch64`), Qualcomm QIRP (`lib_mem_dmabuf`, `qrb_ros_transport_image_type`), ROS 2 Jazzy
- **SSH 접속**: 호스트 `~/.ssh/config`에 `ventuno-q` 별칭과 공개키 인증을 구성한다.

### 호스트 PC
- Ubuntu Linux (`x86_64`), Docker (호스트 네이티브 ROS 2 설치 불필요)
- `uv` (Python 가상환경 및 `visualize/` 3D 뷰어 실행용)

---

## 초기 준비 및 빌드

### 1. 저장소 클론 및 서브모듈 초기화
```bash
git clone --recursive <repository-url>
cd ventunoq-fast-teleop
```

### 2. 비전 모델 준비 (호스트 변환 → 타겟 동기화)
호스트에서 모델 가중치를 내려받아 정적 Shape 변환과 `W8A16` 정적 QDQ 양자화를 수행한 뒤 타겟으로 동기화한다. `W8A16` 캘리브레이션 영상이 없는 새 환경에서는 먼저 `archive/gigahands/download_gigahands.py`로 영상을 내려받거나 `--dataset-dir`로 기존 경로를 지정한다. 세부 절차는 [models/README.md](models/README.md)를 참조한다.

```bash
# (최초 1회, 캘리브레이션 영상이 없을 때)
python3 archive/gigahands/download_gigahands.py

python3 models/download_rtmpose_hand.py
uv run --with onnx --with onnxsim python3 models/download_rtmpose_hand.py --make-static
uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
  python3 models/quantize_rtmpose_int8.py
tools/target_sync.sh --path models
```

### 3. 타겟 보드 ROS 2 전체 빌드
타겟 보드에서는 Python 가상환경(`uv`)이 필요 없다. `teleop_detection` 빌드 시 CMake가 `ONNX Runtime 1.32.0` + `QNN 2.8.0` 공유 라이브러리를 `colcon_ws/build/_deps/`로 자동 취득해 `colcon_ws/install/teleop_detection/lib/ort_qnn/`에 독립 스테이징한다.

```bash
# 호스트 -> 타겟 동기화
tools/target_sync.sh

# 타겟 최초 전체 빌드 (librealsense2 + realsense_qcom_bolt + teleop_*)
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=8 colcon --log-base colcon_ws/log build \
  --base-paths sdk ros2/src ros2/extern \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
'
```

자체 패키지(`ros2/src/`)만 수정한 경우에는 증분 빌드한다.

```bash
tools/target_sync.sh --path ros2/src
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=8 colcon --log-base colcon_ws/log build \
  --base-paths ros2/src --packages-select teleop_detection \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
'
```

### 4. 호스트 Docker 이미지 및 3D 뷰어 준비
호스트에서는 ROS 2 패키지를 빌드할 필요가 없다. Docker 이미지(`host-ros2`)를 1회 빌드하고 워크스페이스 루트 `.venv`에 3D 뷰어(`visualize/`) 의존성을 동기화한다.

```bash
tools/host_ros2_build.sh
uv sync
```

---

## 실기 라이브 데모 실행 방법

RealSense D455를 **타겟 보드(`ventuno-q`)의 USB 3.2 포트에 직접 연결**하고, 호스트 PC와 동일 LAN에 연결한 상태에서 실행한다.

### 1단계: 타겟 보드 USB 카메라 인식 확인
```bash
tools/target_exec.sh "lsusb | grep -i 8086"
```
출력에 `8086:0b5c Intel Corp. Intel(R) RealSense(TM) Depth Camera 455`가 표시되어야 한다.

### 2단계: 호스트 LAN IP 확인 (3D 뷰어 UDP 수신용)
타겟 보드가 호스트로 관절각 UDP 패킷을 보낼 IP를 확인한다.

```bash
TARGET_IP="$(ssh -G ventuno-q | awk '/^hostname / {print $2; exit}')"
ip route get "${TARGET_IP}" | awk '{for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}'
```
아래 예시에서는 확인된 호스트 IP를 `<HOST_IP>`로 표기한다.

### 3단계: 호스트 3D 로봇 핸드 뷰어 실행 (터미널 1)
```bash
uv run teleop-visualize --port 9870
```
- 첫 UDP 패킷이 도착하면 타겟에서 지정한 `hand_config`에 맞는 로봇 핸드 URDF를 자동 로드한다.
- 사용 가능한 핸드 설정 목록은 `uv run teleop-visualize --list-hands`로 확인한다.

### 4단계: 호스트 2D 스켈레톤 오버레이 뷰어 실행 (터미널 2, 선택)
```bash
tools/view_overlay.sh
```
- 타겟의 `/teleop_debug/overlay/image/compressed` (JPEG) 토픽만 구독한다.
- 이 창을 띄우지 않으면 타겟의 `DebugOverlayPublisher`는 유휴 상태(CPU 0%)를 유지한다.

### 5단계: 타겟 보드 실기 라이브 파이프라인 실행 (터미널 3)
주력 파이프라인(`RTMPose-Hand Stereo`: RGB 손 검출 가이드 + 좌/우 IR 스테레오 3D 자세 추정, 3-스트림 QIRP DMA-BUF Zero-Copy, IR 수동 노출 고정)으로 실행한다.

```bash
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop "
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
ros2 launch teleop_bringup teleop_live.launch.py \
  enable_camera:=true \
  use_color_detector:=true \
  color_profile:=848x480x60 \
  infra_profile:=848x480x60 \
  ir_emitter_enabled:=0 \
  ir_auto_exposure:=false \
  ir_exposure:=8000 \
  ir_gain:=32 \
  frame_stride:=auto \
  hand_config:=schunk_svh_hand_right.yml \
  output_adapters:=ros_joint,visualizer \
  udp_target:=<HOST_IP>:9870
"
```

### 정상 동작 확인 로그
타겟 터미널에 아래 로그가 출력되면 3-스트림 QIRP DMA-BUF Zero-Copy 파이프라인이 정상 기동된 것이다.

```text
[hand_pose_node]: HandPoseNode initialized (backend=rtmpose_hand_stereo_npu, ..., transport=qirp, stride=2, ...)
[hand_pose_node]: Stereo calibration ready (baseline=0.0951m, ...)
[hand_pose_node]: ColorGuideCalibration ready (camera_color_optical_frame -> left tx=0.0590m, -> right tx=-0.0361m)
[hand_pose_node]: First stereo+color pair bound (dmabuf_fd: L=111, R=112, C=123)
[hand_pose_node]: [profile:rtmpose_hand_stereo_npu] n=240 pre=1.64ms h2d=0.00ms npu=4.20ms post=0.10ms total=6.05ms vk_pose=60/60 drops=0
```
- `dmabuf_fd`의 `L`, `R`, `C`가 모두 양수이고 손 추적 중 `vk_pose=60/60`이 출력되면, 3개 스트림(`rgb8` + `mono8`×2)이 CPU 복사 없이 QIRP DMA-BUF → Adreno 623 GPU Vulkan Compute(`run_batch2`)로 실행되고 있음을 뜻한다.

### 주요 런치 파라미터 (`teleop_live.launch.py`)

| 파라미터 | 기본값 | 설명 |
| :--- | :--- | :--- |
| `precision` | `w8a16` | RTMPose NPU 추론 정밀도 (`w8a16` 기본 양자화 \| `fp16` 대조군/폴백 \| `w8a8`) |
| `enable_camera` | `false` | `true` 시 타겟 `BoltNode` 기동, `false` 시 외부 bag 입력 대기 |
| `use_color_detector` | `true` | RGB Stage 1 손 검출 가이드 활성화 (`false` 시 IR 양안 단독 검출) |
| `input_transport` | `auto` | `auto` 시 실기 카메라는 `qirp`(`QirpDmaInputAdapter`), bag은 `standard`(`StandardInputAdapter`) 자동 선택 |
| `rs2_backend` | `auto` | `librealsense2` 백엔드 전환 (`auto`: `848p` 이하 `v4l2`, `1280p` `rsusb` \| `v4l2` \| `rsusb`) |
| `color_profile` / `infra_profile` | `848x480x60` | RealSense 컬러·IR 스트림 해상도 및 프레임 레이트 |
| `ir_emitter_enabled` | `0` | IR 구조광 도트 프로젝터 (`0`: 꺼짐, `1`: 켜짐) |
| `ir_auto_exposure` | `false` | IR 자동 노출 (`false`: 수동 고정, 현장 조도에 따라 `ir_exposure`·`ir_gain` 조정) |
| `ir_exposure` / `ir_gain` | `8000` / `32` | 수동 IR 노출 시간(µs) 및 게인 |
| `frame_stride` | `auto` | 입력 어댑터 프레임 간격 (`auto`: 60 Hz 실기 카메라 `2`→30 Hz 추론, 30 Hz 실기·bag `1` \| 정수 `>= 1`) |
| `container_cpu_affinity` | `auto` | 컨테이너 빅코어 고정 (`auto`: `aarch64` 8코어 이상 `0-3`, `none`: 비활성) |
| `overlay_cpu_affinity` | `auto` | 2D 오버레이 워커 리틀코어 격리 (`auto`: `4-7` + `nice +10`, `none`: 비활성) |
| `hand_config` | `schunk_svh_hand_right.yml` | 리타게팅 로봇 핸드 설정 (`allegro_hand_v4_right.yml` 등 6종 지원) |
| `output_adapters` | `ros_joint` | 쉼표 구분 복수 출력 어댑터 (`ros_joint`, `visualizer`, `none`) |
| `ros_output_type` | `joint_state` | `ros_joint` 활성 시 표준 ROS 2 출력 형식 (`joint_state` \| `ros2_control_forward` \| `ros2_control_trajectory`) |
| `udp_target` | `""` | `<HOST_IP>:9870` 지정 시 `VisualizerOutputNode`로 호스트 3D 뷰어 UDP 송출 |

### 종료 및 프로세스 정리
각 터미널에서 `Ctrl+C`로 종료한다. 타겟 컨테이너가 남아 있는 경우 USB 핸들의 정상 해제를 위해 `SIGINT`를 우선 전달한다.

```bash
tools/target_exec.sh "pkill -INT -x component_conta 2>/dev/null || true"
```

---

## 호스트 Bag 녹화 및 오프라인 E2E 테스트

타겟에 카메라를 연결하지 않고 호스트 로컬 ros2 bag으로 전체 파이프라인을 반복 검증할 수 있다. 세부 옵션은 [tools/README.md](tools/README.md)를 참조한다.

```bash
# 1) 호스트 USB D455에서 테스트용 RGB + IR 스테레오 MCAP bag 녹화
tools/record_bag.sh --profile 848x480@30 --out dataset/rosbags/d455_848x480_30

# 2) 원스톱 Bag E2E 실행 (타겟 파이프라인 + 호스트 2D 오버레이 + 호스트 3D 뷰어, Ctrl+C 일괄 종료)
tools/play_bag_e2e.sh --bag d455_848x480_30 --overlay --visualize

# 3) 헤드리스 1회 전체 재생 회귀 검증
tools/play_bag_e2e.sh --bag d455_848x480_30 --once --domain 50
```

---

## 참고 문서

- [ROS 2 타겟 워크스페이스 안내](ros2/README.md)
- [호스트 무빌드 도구 안내](tools/README.md)
- [호스트 3D 로봇 핸드 뷰어 안내](visualize/README.md)
- [비전 모델 다운로드 및 양자화 안내](models/README.md)
- [Qualcomm Dragonwing IQ8 비전 실행 최적화 및 A-B 벤치마크 보고서](dev_docs/2026.11.26.16.10.00%20-%20Qualcomm%20Dragonwing%20IQ8%20비전%20실행%20최적화%20및%20A-B%20벤치마크%20보고서.md)
- [VENTUNO Q 초저지연 비전 원격 조작 NPU 벤치마크 및 Zero-Copy 통합 계획서](dev_docs/2026.11.26.00.07.36%20-%20VENTUNO%20Q%20초저지연%20비전%20원격%20조작%20NPU%20벤치마크%20및%20Zero-Copy%20통합%20계획서.md)
- [Arduino VENTUNO Q 및 엣지 플랫폼용 카메라 기반 로봇 핸드 리타게팅 GitHub 라이브러리 조사](dev_docs/2026.11.25%20-%20Arduino%20VENTUNO%20Q%20및%20엣지%20플랫폼용%20카메라%20기반%20로봇%20핸드%20리타게팅%20GitHub%20라이브러리%20조사.md)
