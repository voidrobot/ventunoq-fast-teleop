"""Asset resolution and joint mapping for self-contained robot hand URDFs."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import yaml


@dataclass(frozen=True)
class HandAssetPaths:
    config_path: Path
    urdf_path: Path


def get_assets_root() -> Path:
    """Return the package-local visualize/assets directory."""
    # .../visualize/src/teleop_visualize/assets.py -> .../visualize/assets
    return Path(__file__).resolve().parents[2] / "assets"


def list_available_configs() -> list[str]:
    configs_dir = get_assets_root() / "configs"
    if not configs_dir.is_dir():
        return []
    return sorted(p.name for p in configs_dir.glob("*.yml"))


def resolve_hand_assets(hand_config: str, prefer_glb: bool = True) -> HandAssetPaths:
    """Resolve a hand config name or path to its YAML config and URDF path."""
    assets_root = get_assets_root()
    cfg_candidate = Path(hand_config)
    if cfg_candidate.is_absolute() and cfg_candidate.is_file():
        config_path = cfg_candidate
    else:
        in_assets = assets_root / "configs" / cfg_candidate.name
        if in_assets.is_file():
            config_path = in_assets
        elif cfg_candidate.is_file():
            config_path = cfg_candidate.resolve()
        else:
            raise FileNotFoundError(
                f"Hand config '{hand_config}' not found in {assets_root / 'configs'}"
            )

    data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "retargeting" not in data:
        raise ValueError(f"Invalid hand config YAML (missing 'retargeting'): {config_path}")

    rel_urdf = str(data["retargeting"]["urdf_path"]).lstrip("/")
    hands_root = assets_root / "robots" / "hands"
    urdf_path = hands_root / rel_urdf
    if not urdf_path.is_file():
        # Handle configs that already prefix 'hands/'
        alt_path = assets_root / "robots" / rel_urdf
        if alt_path.is_file():
            urdf_path = alt_path
        else:
            raise FileNotFoundError(f"URDF not found: {urdf_path}")

    if prefer_glb and urdf_path.suffix == ".urdf" and not urdf_path.stem.endswith("_glb"):
        glb_urdf = urdf_path.with_name(f"{urdf_path.stem}_glb.urdf")
        if glb_urdf.is_file():
            urdf_path = glb_urdf

    return HandAssetPaths(config_path=config_path, urdf_path=urdf_path)


def build_joint_index_map(
    sapien_joint_names: Sequence[str],
    incoming_joint_names: Sequence[str],
) -> list[tuple[int, int]]:
    """Return (incoming_idx, sapien_idx) pairs matching joints by name."""
    sapien_lookup = {name: idx for idx, name in enumerate(sapien_joint_names)}
    mapping: list[tuple[int, int]] = []
    for inc_idx, name in enumerate(incoming_joint_names):
        sap_idx = sapien_lookup.get(name)
        if sap_idx is not None:
            mapping.append((inc_idx, sap_idx))
    return mapping
