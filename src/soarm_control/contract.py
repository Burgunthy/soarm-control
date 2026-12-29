"""Global SO-101 dual-arm contract and state/action representation helpers.

Shared across `soarm-control`, `illia-vla`, `rua-agent`, and `frontier-vlm`.
Depends only on the Python standard library and NumPy (for array conversions).
"""

from __future__ import annotations

from typing import Any, Sequence

# ── robot & joint space ──────────────────────────────────────────────────────────────────────────────────────
ROBOT = "bi_so101_follower"
JOINT_NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
MOTOR_NAMES = tuple(f"{side}_{joint}" for side in ("left", "right") for joint in JOINT_NAMES)
STATE_DIM = 12  # joint angles [rad]: left arm (6), right arm (6)
ACTION_DIM = 12  # joint position targets [rad], same order
GRIPPER_DIMS = (5, 11)
ARM_DIMS = tuple(d for d in range(ACTION_DIM) if d not in GRIPPER_DIMS)

# Action representation modes (matching illia-vla's `use_delta_joint_actions` option).
ACTION_MODE_ABSOLUTE = "absolute_joint"
ACTION_MODE_DELTA = "delta_joint"
ACTION_MODES = (ACTION_MODE_ABSOLUTE, ACTION_MODE_DELTA)
DEFAULT_ACTION_MODE = ACTION_MODE_DELTA

# ── cameras & timing ─────────────────────────────────────────────────────────────────────────────────────────
CAMERAS = ("left_top", "left_wrist", "right_wrist")
IMAGE_SIZE = (480, 640)  # (H, W)
FPS = 30  # dataset and policy control rate
SIM_FPS = 60  # Newton sim rate (one policy step holds for SIM_FPS // FPS sim steps)

# ── default FoldTowel task contract ──────────────────────────────────────────────────────────────────────────
FAMILY = "FoldTowel"
TASK = "Fold the towel in half"
VARIATIONS = ("jitter_small", "jitter_range", "yaw_centered", "combined")
BUDGET_SECONDS = 10.0
BUDGET_STEPS = int(BUDGET_SECONDS * FPS)
STAGES = ("grasp", "lift", "flip", "release", "rest")


def _action_mask(dims: Sequence[int] | None):
    import numpy as np

    mask = np.zeros(ACTION_DIM, dtype=bool)
    if dims is None:
        mask[:] = True
    else:
        mask[list(dims)] = True
    return mask


def to_delta_actions(
    actions: Any,
    state: Any,
    *,
    dims: Sequence[int] | None = None,
):
    """Convert absolute joint actions (`[12]` or `[..., 12]`) to delta actions (`action - state`)."""
    import numpy as np

    act = np.asarray(actions, dtype=np.float32).copy()
    st = np.asarray(state, dtype=np.float32)
    if act.shape[-1] != ACTION_DIM or st.shape != (ACTION_DIM,):
        raise ValueError(f"expected actions[..., {ACTION_DIM}] and state({ACTION_DIM},), got {act.shape} / {st.shape}")
    mask = _action_mask(dims)
    act[..., mask] = act[..., mask] - st[mask]
    return act


def to_absolute_actions(
    delta_actions: Any,
    state: Any,
    *,
    dims: Sequence[int] | None = None,
):
    """Convert delta joint actions (`[12]` or `[..., 12]`) back to absolute targets (`state + delta`)."""
    import numpy as np

    act = np.asarray(delta_actions, dtype=np.float32).copy()
    st = np.asarray(state, dtype=np.float32)
    if act.shape[-1] != ACTION_DIM or st.shape != (ACTION_DIM,):
        raise ValueError(f"expected actions[..., {ACTION_DIM}] and state({ACTION_DIM},), got {act.shape} / {st.shape}")
    mask = _action_mask(dims)
    act[..., mask] = act[..., mask] + st[mask]
    return act
