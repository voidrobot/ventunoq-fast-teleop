#!/usr/bin/env python3
"""Event-driven ROS 2 test bridge: /joint_targets (JointState) -> Allegro Hand V6 (ah_v6_core).

Safety invariants:
  - Defaults to read-only --dry-run mode (no torque, no write_commands).
  - Synchronizes initial command position from read_states() before enabling torque.
  - Enforces dt-bounded slew-rate limit (--max-vel) and torque limit (--torque-limit).
  - Monitors firmware joint errors, motor temperature, comm failures, and sustained
    tracking error at --diag-rate Hz; triggers set_estop(True) + set_torque_enabled(False)
    immediately on any fault.
  - Always disables torque in finally on exit or interrupt.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Canonical 20-DOF order matching ah_v6_core::JointIndex (0..19)
CANONICAL_JOINT_NAMES: Tuple[str, ...] = (
    "joint00", "joint01", "joint02", "joint03",  # Thumb  (0..3)
    "joint10", "joint11", "joint12", "joint13",  # Index  (4..7)
    "joint20", "joint21", "joint22", "joint23",  # Middle (8..11)
    "joint30", "joint31", "joint32", "joint33",  # Ring   (12..15)
    "joint40", "joint41", "joint42", "joint43",  # Pinky  (16..19)
)
FINGER_SLICES: Tuple[Tuple[str, slice], ...] = (
    ("Thumb ", slice(0, 4)),
    ("Index ", slice(4, 8)),
    ("Middle", slice(8, 12)),
    ("Ring  ", slice(12, 16)),
    ("Pinky ", slice(16, 20)),
)
NUM_JOINTS = len(CANONICAL_JOINT_NAMES)


@dataclass(frozen=True)
class JointTransform:
    sign: float = 1.0
    offset: float = 0.0


def load_joint_transforms(json_path: str) -> Dict[int, JointTransform]:
    """Load optional per-joint sign/offset overrides keyed by canonical joint name."""
    if not json_path:
        return {}
    raw = json.loads(Path(json_path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("joint-sign-json must be a JSON object mapping joint names to {sign, offset}")
    name_to_idx = {name: i for i, name in enumerate(CANONICAL_JOINT_NAMES)}
    out: Dict[int, JointTransform] = {}
    for name, spec in raw.items():
        if name not in name_to_idx:
            raise ValueError(f"Unknown joint name in joint-sign-json: '{name}'")
        if not isinstance(spec, dict):
            raise ValueError(f"Transform for '{name}' must be an object")
        sign = float(spec.get("sign", 1.0))
        offset = float(spec.get("offset", 0.0))
        if not (math.isfinite(sign) and math.isfinite(offset)):
            raise ValueError(f"Non-finite sign/offset for '{name}'")
        out[name_to_idx[name]] = JointTransform(sign=sign, offset=offset)
    return out


def build_name_index_map(incoming_names: Sequence[str]) -> List[Tuple[int, int]]:
    """Map incoming JointState.name indices to canonical ah_v6_core indices (0..19)."""
    canon = {name: i for i, name in enumerate(CANONICAL_JOINT_NAMES)}
    pairs: List[Tuple[int, int]] = []
    for inc_idx, name in enumerate(incoming_names):
        dst_idx = canon.get(name)
        if dst_idx is not None:
            pairs.append((inc_idx, dst_idx))
    return pairs


def apply_joint_state_positions(
    base_pos: np.ndarray,
    positions: Sequence[float],
    index_map: Sequence[Tuple[int, int]],
    transforms: Dict[int, JointTransform],
) -> Optional[np.ndarray]:
    """Build a finite 20-DOF target array from incoming JointState positions; return None on NaN/Inf."""
    out = np.array(base_pos, dtype=np.float64, copy=True)
    for inc_idx, dst_idx in index_map:
        if inc_idx >= len(positions):
            return None
        val = float(positions[inc_idx])
        if not math.isfinite(val):
            return None
        tf = transforms.get(dst_idx)
        if tf is not None:
            val = val * tf.sign + tf.offset
        out[dst_idx] = val
    return out


def apply_slew_rate_limit(
    cmd_pos: np.ndarray,
    target_pos: np.ndarray,
    dt_s: float,
    max_vel_rad_s: float,
    max_dt_s: float = 0.1,
) -> np.ndarray:
    """Advance cmd_pos toward target_pos bounded by max_vel_rad_s * clamped_dt."""
    if max_vel_rad_s <= 0.0:
        return np.array(target_pos, dtype=np.float64, copy=True)
    clamped_dt = min(max(float(dt_s), 1e-3), max_dt_s)
    max_step = max_vel_rad_s * clamped_dt
    delta = np.clip(target_pos - cmd_pos, -max_step, max_step)
    return cmd_pos + delta


@dataclass
class SafetyConfig:
    max_temp_c: float = 60.0
    max_track_err_rad: float = 0.8
    track_err_hold_s: float = 1.0
    max_comm_errors: int = 5


@dataclass
class SafetyWatchdog:
    """Deterministic active fault monitor that decides when to trigger E-Stop."""

    cfg: SafetyConfig = field(default_factory=SafetyConfig)
    consecutive_comm_errors: int = 0
    _over_err_since: Optional[float] = None

    def record_comm_ok(self) -> None:
        self.consecutive_comm_errors = 0

    def record_comm_error(self, exc: Exception) -> Optional[str]:
        self.consecutive_comm_errors += 1
        if self.consecutive_comm_errors >= self.cfg.max_comm_errors:
            return (
                f"communication failure ({self.consecutive_comm_errors} consecutive errors, "
                f"last={type(exc).__name__}: {exc})"
            )
        return None

    def check_diagnostics(self, diag: Any) -> Optional[str]:
        if diag is None:
            return None
        joint_status = getattr(diag, "joint_status", None)
        if joint_status is not None:
            def _inspect_status(st: Any, label: str) -> Optional[str]:
                has_err = st.has_error() if callable(getattr(st, "has_error", None)) else bool(st)
                if not has_err:
                    return None
                flags = []
                for flag_name in ("overload", "overheat", "input_voltage", "electrical_shock"):
                    fn = getattr(st, flag_name, None)
                    if callable(fn) and fn():
                        flags.append(flag_name)
                raw = getattr(st, "raw_value", None)
                raw_val = raw() if callable(raw) else raw
                raw_suffix = f" raw=0x{int(raw_val):X}" if isinstance(raw_val, int) else ""
                return f"{label}({','.join(flags) or 'error'}{raw_suffix})"

            if callable(getattr(joint_status, "has_error", None)):
                msg = _inspect_status(joint_status, "hand")
                if msg is not None:
                    return f"firmware joint error: {msg}"
            else:
                faults: List[str] = []
                for idx, st in enumerate(joint_status):
                    label = CANONICAL_JOINT_NAMES[idx] if idx < NUM_JOINTS else f"j{idx}"
                    msg = _inspect_status(st, label)
                    if msg is not None:
                        faults.append(msg)
                if faults:
                    return f"firmware joint error: {', '.join(faults)}"

        temps = getattr(diag, "motor_temperatures", None)
        if temps is not None and len(temps) > 0:
            max_idx = int(np.argmax(temps))
            max_t = float(temps[max_idx])
            if math.isfinite(max_t) and max_t >= self.cfg.max_temp_c:
                label = CANONICAL_JOINT_NAMES[max_idx] if max_idx < NUM_JOINTS else f"j{max_idx}"
                return f"motor overheat: {label}={max_t:.1f}C >= {self.cfg.max_temp_c:.1f}C"
        return None

    def check_tracking_error(
        self,
        cmd_pos: np.ndarray,
        cur_pos: np.ndarray,
        now_s: float,
    ) -> Tuple[float, int, Optional[str]]:
        diffs = np.abs(cmd_pos - cur_pos)
        max_idx = int(np.argmax(diffs))
        max_err = float(diffs[max_idx])
        if max_err > self.cfg.max_track_err_rad:
            if self._over_err_since is None:
                self._over_err_since = now_s
            elif (now_s - self._over_err_since) >= self.cfg.track_err_hold_s:
                label = CANONICAL_JOINT_NAMES[max_idx] if max_idx < NUM_JOINTS else f"j{max_idx}"
                return (
                    max_err,
                    max_idx,
                    f"sustained tracking error: {label} err={max_err:.3f} rad "
                    f"(cmd={cmd_pos[max_idx]:.3f}, cur={cur_pos[max_idx]:.3f}) "
                    f"for >= {self.cfg.track_err_hold_s:.1f}s",
                )
        else:
            self._over_err_since = None
        return max_err, max_idx, None


def format_finger_comparison(cur_pos: np.ndarray, tgt_pos: Optional[np.ndarray]) -> str:
    lines: List[str] = []
    for name, sl in FINGER_SLICES:
        cur_s = " ".join(f"{v:+6.3f}" for v in cur_pos[sl])
        if tgt_pos is not None:
            tgt_s = " ".join(f"{v:+6.3f}" for v in tgt_pos[sl])
            err_s = " ".join(f"{(t - c):+6.3f}" for c, t in zip(cur_pos[sl], tgt_pos[sl]))
            lines.append(f"  {name} | cur=[{cur_s}] | tgt=[{tgt_s}] | diff=[{err_s}]")
        else:
            lines.append(f"  {name} | cur=[{cur_s}] | tgt=(waiting)")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ah_v6_teleop_bridge.py",
        description="Event-driven ROS 2 bridge (/joint_targets -> Allegro Hand V6 via ah_v6_core).",
    )
    parser.add_argument("--ip", default="192.168.40.41", help="Allegro Hand V6 IP address.")
    parser.add_argument("--port", type=int, default=502, help="FastMotion UDP port (default: 502).")
    parser.add_argument("--mgmt-port", type=int, default=5000, help="HandMgmt TCP port (default: 5000).")
    parser.add_argument("--topic", default="/joint_targets", help="Input JointState topic.")
    parser.add_argument(
        "--max-vel",
        type=float,
        default=0.0,
        help="Max joint slew rate in rad/s after soft-start (0 = direct pass-through, default: 0.0).",
    )
    parser.add_argument(
        "--soft-start-s",
        type=float,
        default=1.0,
        help="Initial soft-start ramp duration in seconds at 2.0 rad/s (default: 1.0).",
    )
    parser.add_argument(
        "--torque-limit",
        type=float,
        default=0.5,
        help="Per-joint torque limit in N*m passed to ah_v6_core Options (default: 0.5).",
    )
    parser.add_argument(
        "--diag-rate",
        type=float,
        default=10.0,
        help="Diagnostics & E-Stop monitor timer frequency in Hz (default: 10.0).",
    )
    parser.add_argument(
        "--max-temp",
        type=float,
        default=60.0,
        help="Motor temperature threshold in Celsius to trigger E-Stop (default: 60.0).",
    )
    parser.add_argument(
        "--max-track-err",
        type=float,
        default=1.2,
        help="Sustained tracking error threshold in rad to trigger E-Stop (default: 1.2).",
    )
    parser.add_argument(
        "--enable-torque",
        action="store_true",
        help="Enable motor torque and send write_commands (omit for read-only dry-run).",
    )
    parser.add_argument(
        "--telemetry",
        action="store_true",
        help="Enable 20 Hz UDP multicast telemetry for ahtools dashboard.",
    )
    parser.add_argument(
        "--joint-sign-json",
        default="",
        help="Optional JSON file mapping joint names to {sign, offset}.",
    )
    return parser


def run_bridge(args: argparse.Namespace) -> int:
    import ah_v6_core as ah
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    transforms = load_joint_transforms(args.joint_sign_json)
    watchdog = SafetyWatchdog(
        SafetyConfig(
            max_temp_c=args.max_temp,
            max_track_err_rad=args.max_track_err,
        )
    )

    # 1. Configure hand to bridge + fast_motion via HandMgmt TCP
    print(f"[ah_v6_bridge] Configuring {args.ip} (bridge + fast_motion)...", flush=True)
    mgmt = ah.MgmtClient(args.ip, args.mgmt_port, 2000)
    mgmt.set_system_mode("bridge")
    mgmt.set_motion_protocol("fast_motion")
    del mgmt
    time.sleep(0.2)

    # 2. Connect HandFastMotion with torque_limit_table
    opts = ah.Options(
        ip_address=args.ip,
        tcp_port=args.port,
        timeout_ms=500,
        enable_telemetry_broadcast=bool(args.telemetry),
    )
    opts.torque_limit_table = [float(args.torque_limit)] * NUM_JOINTS
    hand = ah.HandFastMotion(opts)
    info = hand.get_device_info()
    side = "RIGHT" if info.hand_type == 1 else "LEFT"
    print(
        f"[ah_v6_bridge] Connected: FW=0x{info.firmware_version:04X}, Type={side}, "
        f"SN={info.serial_number}, mode={'ACTUATED' if args.enable_torque else 'DRY-RUN'}, "
        f"torque_limit={args.torque_limit:.2f}Nm, max_vel={args.max_vel:.2f}rad/s",
        flush=True,
    )

    init_pos, _, _, _, _ = hand.read_states()
    init_pos = np.asarray(init_pos, dtype=np.float64)
    init_diag = hand.read_diagnostics()
    init_fault = watchdog.check_diagnostics(init_diag)
    if init_fault is not None:
        print(f"[ah_v6_bridge] ABORT: pre-existing hand fault: {init_fault}", file=sys.stderr, flush=True)
        hand.set_torque_enabled(False)
        return 2

    print("[ah_v6_bridge] Initial hand state:\n" + format_finger_comparison(init_pos, None), flush=True)

    exit_code = 0
    estop_triggered = False

    def trigger_estop(reason: str) -> None:
        nonlocal exit_code, estop_triggered
        if estop_triggered:
            return
        estop_triggered = True
        exit_code = 2
        print(f"[ah_v6_bridge] !!! EMERGENCY STOP TRIGGERED: {reason} !!!", file=sys.stderr, flush=True)
        try:
            hand.set_estop(True)
        except Exception as exc:
            print(f"[ah_v6_bridge] set_estop(True) failed: {exc}", file=sys.stderr, flush=True)
        try:
            hand.set_torque_enabled(False)
        except Exception as exc:
            print(f"[ah_v6_bridge] set_torque_enabled(False) failed: {exc}", file=sys.stderr, flush=True)

    class AhV6BridgeNode(Node):
        def __init__(self) -> None:
            super().__init__("ah_v6_teleop_bridge")
            self.cmd_pos = init_pos.copy()
            self.cur_pos = init_pos.copy()
            self.latest_tgt: Optional[np.ndarray] = None
            self.index_map: Optional[List[Tuple[int, int]]] = None
            self.last_names: Tuple[str, ...] = ()
            self.last_cmd_t: float = time.monotonic()
            self.first_rx_t: Optional[float] = None
            self.last_log_t: float = time.monotonic()
            self.rx_count: int = 0
            self.tx_count: int = 0
            self.nan_drops: int = 0
            self.last_max_err: float = 0.0
            self.last_max_temp: float = 0.0
            self.last_vdda_mv: int = 0
            self.last_mcu_temp_c: float = 0.0

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=4,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.sub = self.create_subscription(JointState, args.topic, self.on_joint_state, qos)
            diag_period = 1.0 / max(float(args.diag_rate), 1.0)
            self.diag_timer = self.create_timer(diag_period, self.diag_step)

        def on_joint_state(self, msg: JointState) -> None:
            if estop_triggered:
                return
            names_tuple = tuple(msg.name)
            if names_tuple != self.last_names:
                self.index_map = build_name_index_map(names_tuple)
                self.last_names = names_tuple
                self.get_logger().info(
                    f"Mapped {len(self.index_map)}/{NUM_JOINTS} joints from '{args.topic}'"
                )
            if not self.index_map:
                return

            tgt = apply_joint_state_positions(self.cmd_pos, msg.position, self.index_map, transforms)
            if tgt is None:
                self.nan_drops += 1
                return

            self.rx_count += 1
            self.latest_tgt = tgt
            if not args.enable_torque:
                return

            now = time.monotonic()
            if self.first_rx_t is None:
                self.first_rx_t = now
            dt = now - self.last_cmd_t
            self.last_cmd_t = now
            in_soft_start = (args.soft_start_s > 0.0) and ((now - self.first_rx_t) < args.soft_start_s)
            eff_max_vel = 2.0 if in_soft_start else args.max_vel
            self.cmd_pos = apply_slew_rate_limit(self.cmd_pos, tgt, dt, eff_max_vel)

            try:
                hand.write_commands(position=self.cmd_pos)
                watchdog.record_comm_ok()
                self.tx_count += 1
            except Exception as exc:
                fault = watchdog.record_comm_error(exc)
                if fault is not None:
                    trigger_estop(fault)

        def diag_step(self) -> None:
            if estop_triggered:
                return
            now = time.monotonic()
            try:
                pos, _, _, _, _ = hand.read_states()
                self.cur_pos = np.asarray(pos, dtype=np.float64)
                diag = hand.read_diagnostics()
                watchdog.record_comm_ok()
            except Exception as exc:
                fault = watchdog.record_comm_error(exc)
                if fault is not None:
                    trigger_estop(fault)
                return

            fault = watchdog.check_diagnostics(diag)
            if fault is not None:
                trigger_estop(fault)
                return

            temps = getattr(diag, "motor_temperatures", None)
            if temps is not None and len(temps) > 0:
                self.last_max_temp = float(np.max(temps))
            self.last_vdda_mv = int(getattr(diag, "core_vdda_mv", 0))
            self.last_mcu_temp_c = float(getattr(diag, "mcu_temp_c_x10", 0)) / 10.0

            if args.enable_torque:
                max_err, _, err_fault = watchdog.check_tracking_error(self.cmd_pos, self.cur_pos, now)
                self.last_max_err = max_err
                if err_fault is not None:
                    trigger_estop(err_fault)
                    return

            if (now - self.last_log_t) >= 1.0:
                self.last_log_t = now
                if not args.enable_torque:
                    print(
                        f"[ah_v6_bridge:DRY-RUN] rx={self.rx_count} nan_drops={self.nan_drops} "
                        f"max_temp={self.last_max_temp:.1f}C mcu={self.last_mcu_temp_c:.1f}C "
                        f"vdda={self.last_vdda_mv}mV errors=0\n"
                        + format_finger_comparison(self.cur_pos, self.latest_tgt),
                        flush=True,
                    )
                else:
                    stats = hand.get_rate_info("write_commands")
                    rate_str = (
                        f"rate={stats.frequency:.1f}Hz rtt={stats.rtt_mean*1000.0:.0f}us"
                        if stats is not None
                        else "rate=n/a"
                    )
                    print(
                        f"[ah_v6_bridge:ACTUATED] rx={self.rx_count} tx={self.tx_count} {rate_str} "
                        f"max_err={self.last_max_err:.3f}rad max_temp={self.last_max_temp:.1f}C "
                        f"mcu={self.last_mcu_temp_c:.1f}C vdda={self.last_vdda_mv}mV errors=0",
                        flush=True,
                    )

    rclpy.init()
    node = AhV6BridgeNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    stop_requested = False

    def _handle_sig(_signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        if args.enable_torque:
            hand.set_control_mode(True)
            hand.reset_rate_stats()
            hand.write_commands(position=node.cmd_pos)
            print("[ah_v6_bridge] Torque ENABLED (Position Control locked at initial pose).", flush=True)

        while rclpy.ok() and not stop_requested and not estop_triggered:
            executor.spin_once(timeout_sec=0.05)
    finally:
        if args.enable_torque:
            try:
                hand.set_torque_enabled(False)
                print("[ah_v6_bridge] Torque DISABLED cleanly.", flush=True)
            except Exception as exc:
                print(f"[ah_v6_bridge] WARNING: set_torque_enabled(False) failed: {exc}", file=sys.stderr, flush=True)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return run_bridge(args)


if __name__ == "__main__":
    sys.exit(main())
