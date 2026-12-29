"""Unit tests for the shared SO-101 dual-arm contract and delta/absolute action helpers."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from soarm_control import contract as C

ROOT = Path(__file__).resolve().parents[1]


def test_contract_json_matches_module():
    cfg = json.loads((ROOT / "configs" / "so101_dual_towel_contract.json").read_text(encoding="utf-8"))
    assert cfg["robot"] == C.ROBOT
    assert cfg["task_family"] == C.FAMILY
    assert cfg["task_prompt"] == C.TASK
    assert cfg["state_dim"] == C.STATE_DIM
    assert cfg["action_dim"] == C.ACTION_DIM
    assert tuple(cfg["gripper_dims"]) == C.GRIPPER_DIMS
    assert cfg["default_action_mode"] == C.DEFAULT_ACTION_MODE == C.ACTION_MODE_DELTA
    assert tuple(cfg["supported_action_modes"]) == C.ACTION_MODES
    assert cfg["fps"] == C.FPS
    assert cfg["sim_fps"] == C.SIM_FPS
    assert cfg["budget_seconds"] == C.BUDGET_SECONDS
    assert tuple(cfg["cameras"]) == C.CAMERAS
    assert tuple(cfg["image_size_hw"]) == C.IMAGE_SIZE
    assert tuple(cfg["joint_names"]) == C.MOTOR_NAMES
    assert tuple(cfg["variations"]) == C.VARIATIONS
    assert tuple(cfg["stages"]) == C.STAGES


def test_delta_absolute_roundtrip_1d_and_2d():
    rng = np.random.default_rng(0)
    state = rng.normal(size=(C.STATE_DIM,)).astype(np.float32)

    abs_1d = rng.normal(size=(C.ACTION_DIM,)).astype(np.float32)
    delta_1d = C.to_delta_actions(abs_1d, state)
    assert np.allclose(delta_1d, abs_1d - state)
    assert np.allclose(C.to_absolute_actions(delta_1d, state), abs_1d)

    abs_2d = rng.normal(size=(30, C.ACTION_DIM)).astype(np.float32)
    delta_2d = C.to_delta_actions(abs_2d, state)
    assert np.allclose(C.to_absolute_actions(delta_2d, state), abs_2d)

    # Partial dims (arm joints only, leaving grippers absolute)
    delta_arm = C.to_delta_actions(abs_1d, state, dims=C.ARM_DIMS)
    assert np.allclose(delta_arm[list(C.GRIPPER_DIMS)], abs_1d[list(C.GRIPPER_DIMS)])
    assert np.allclose(delta_arm[list(C.ARM_DIMS)], abs_1d[list(C.ARM_DIMS)] - state[list(C.ARM_DIMS)])
    assert np.allclose(C.to_absolute_actions(delta_arm, state, dims=C.ARM_DIMS), abs_1d)


def test_delta_validation_errors():
    with pytest.raises(ValueError):
        C.to_delta_actions(np.zeros(5, dtype=np.float32), np.zeros(C.STATE_DIM, dtype=np.float32))
    with pytest.raises(ValueError):
        C.to_absolute_actions(np.zeros(C.ACTION_DIM, dtype=np.float32), np.zeros(3, dtype=np.float32))
