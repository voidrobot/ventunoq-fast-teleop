# Robot Hand 3D Visualization Assets (`visualize/assets/`)

- **Source**: [dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting) (`v0.5.0`, Copyright (c) 2023 Yuzhe Qin, MIT License — full text in `LICENSE.dex-retargeting`)
- **Per-hand Licenses**: Individual robot hand URDF/mesh licenses are preserved in each `robots/hands/<hand>/LICENSE*` file.
- **Included**:
  - 6 dexterous robot hands (`ability_hand`, `allegro_hand_v4`, `inspire_hand`, `leap_hand`, `schunk_hand`, `shadow_hand`) with `.urdf`, `_glb.urdf`, and visual/collision meshes.
  - 24 matching hand retargeting `.yml` configurations (`configs/`).
- **Excluded**: Parallel/claw grippers (`panda_gripper`, `dclaw_gripper`).
- **Scope**: Host PC (`x86_64`) 3D visualization only. Excluded from `ventuno-q` target synchronization via `tools/target_sync.sh`.
