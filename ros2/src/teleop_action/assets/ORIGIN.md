# Robot Hand URDF & YAML Assets (`teleop_action/assets/`)

- **Source**:
  - 6 dexterous hands (`ability_hand`, `allegro_hand_v4`, `inspire_hand`, `leap_hand`, `schunk_hand`, `shadow_hand`): [dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting) (`v0.5.0`, Copyright (c) 2023 Yuzhe Qin, MIT License — full text in `../LICENSE.dex-retargeting`).
  - `allegro_hand_v6` (`allegro_hand_v6_right`, `allegro_hand_v6_left`, adapted from `allegro_hand_v6_f`): Wonik Robotics (`allegro_hand_v6_description`, BSD License; kinematics-only URDF with `world_base -> base_link` +90° Z-axis root alignment).
- **Per-hand Licenses**: Individual robot hand URDF licenses are preserved in each `robots/<hand>/LICENSE*` file.
- **Included**: Lightweight `.urdf` kinematic descriptions (`7` dexterous hands: `ability_hand`, `allegro_hand_v4`, `allegro_hand_v6`, `inspire_hand`, `leap_hand`, `schunk_hand`, `shadow_hand`) and matching `configs/*.yml` files (28 configs).
- **Excluded**: Visual/collision 3D meshes (`.stl`, `.obj`, `.glb`, ~80 MB) and grippers (`panda_gripper`, `dclaw_gripper`). `Pinocchio` builds kinematic trees solely from `.urdf` XML.
- **Host 3D Visualization**: Stream `joint targets` (`qpos`) emitted by `teleop_action` over UDP (`VisualizerOutputNode`) to the host `SAPIEN 3D viewer` (`visualize/`, `teleop-visualize`) using the same hand config name to render full 3D robot hand motion.
