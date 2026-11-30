#!/usr/bin/env python
"""SO-ARM 101 모터 ID 부여 스크립트 (한 대씩 연결해서 사용).

버스에 모터가 하나만 연결된 상태에서 해당 모터에 최종 ID를 부여하고
통신속도를 LeRobot 기본값으로 맞춘 뒤 검증까지 수행한다.

관절별 ID (리더/팔로워 공통):
  shoulder_pan=1  shoulder_lift=2  elbow_flex=3
  wrist_flex=4    wrist_roll=5     gripper=6

사용 예:
  uv run python scripts/set_motor_id.py --port /dev/tty.usbmodemXXXX --joint gripper
"""

import argparse
import sys

from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

JOINT_IDS = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="시리얼 포트")
    parser.add_argument("--joint", required=True, choices=JOINT_IDS, help="이 모터를 쓸 관절")
    args = parser.parse_args()

    joint, target_id = args.joint, JOINT_IDS[args.joint]
    norm_mode = MotorNormMode.RANGE_0_100 if joint == "gripper" else MotorNormMode.DEGREES

    bus = SerialMotorsBus(port=args.port, motors={joint: Motor(target_id, "sts3215", norm_mode)})
    bus.connect(handshake=False)
    try:
        bus.setup_motor(joint)
        pos = bus.read("Present_Position", joint, normalize=False)
        print(f"완료: '{joint}' → ID {target_id} (position={pos})")
    except Exception as e:
        print(f"실패: {e}", file=sys.stderr)
        sys.exit(1)
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
