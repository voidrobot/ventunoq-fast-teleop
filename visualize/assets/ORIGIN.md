# Robot Hand 3D Visualization Assets (`visualize/assets/`)

- **Source**:
  - 6 dexterous hands (`ability_hand`, `allegro_hand_v4`, `inspire_hand`, `leap_hand`, `schunk_hand`, `shadow_hand`): [dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting) (`v0.5.0`, Copyright (c) 2023 Yuzhe Qin, MIT License — full text in `LICENSE.dex-retargeting`).
  - `allegro_hand_v6` (`allegro_hand_v6_right`, `allegro_hand_v6_left`, adapted from `allegro_hand_v6_f`): Wonik Robotics (`allegro_hand_v6_description`, BSD License; visual `.dae` meshes only, collision `.STL` excluded, `world_base -> base_link` +90° Z-axis root alignment added).
- **Per-hand Licenses**: Individual robot hand URDF/mesh licenses are preserved in each `robots/hands/<hand>/LICENSE*` file.
- **Included**:
  - 7 dexterous robot hands (`ability_hand`, `allegro_hand_v4`, `allegro_hand_v6`, `inspire_hand`, `leap_hand`, `schunk_hand`, `shadow_hand`) with `.urdf` and visual meshes.
  - 28 matching hand retargeting `.yml` configurations (`configs/`).
- **Excluded**: Parallel/claw grippers (`panda_gripper`, `dclaw_gripper`).
- **Scope**: Host PC (`x86_64`) 3D visualization only. Excluded from `ventuno-q` target synchronization via `tools/target_sync.sh`.
