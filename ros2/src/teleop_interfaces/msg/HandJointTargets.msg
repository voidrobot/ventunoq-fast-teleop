# Internal target joint command contract between teleop_action and teleop_output_adapter.
# Carries retargeted joint positions together with hand_config and latency telemetry so
# downstream output nodes (UDP visualizer, standard ROS 2 bridges, hardware drivers)
# stay decoupled from teleop_action without losing metadata.

std_msgs/Header header

string hand_config
string[] joint_names
float64[] positions

float32 vision_ms
float32 retarget_ms
