# Standardized 21-joint hand pose message aligned with dex-retargeting input contract.
# Keypoint index order follows MediaPipe Hands / OpenMMLab hand5 (0=wrist, 1-4=thumb,
# 5-8=index, 9-12=middle, 13-16=ring, 17-20=pinky).

std_msgs/Header header

bool detected

uint8 HANDEDNESS_UNKNOWN = 0
uint8 HANDEDNESS_LEFT = 1
uint8 HANDEDNESS_RIGHT = 2
uint8 handedness

float32 score
string backend_name

# 21 3D keypoints in meters (wrist-centered or camera/world frame depending on backend)
geometry_msgs/Point[21] keypoints_3d

# 21 2D keypoints in source image pixel coordinates (left view for stereo backends)
geometry_msgs/Point[21] keypoints_2d

# Per-frame timing telemetry in milliseconds
float32 inference_ms
float32 pipeline_ms
