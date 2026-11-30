#!/usr/bin/env python
"""SO-ARM 101 (STS3215) 모터 테스트 스크립트.

조립/세팅 단계에서 쓰는 간단한 진단 도구:
  1. 버스의 모터 ID를 스캔 (ping) 하고 모델 번호를 출력
  2. 응답한 모터의 현재 위치(Present_Position)와 토크 상태를 반복 출력
  3. --wiggle <ID> 로 특정 모터에 짧은 왕복 동작 테스트 (토크 켜짐 주의)

사용 예:
  uv run python scripts/test_motors.py                     # 포트 자동 탐지, 읽기 전용
  uv run python scripts/test_motors.py --port /dev/tty.usbmodemXXXX
  uv run python scripts/test_motors.py --wiggle 6          # 그리퍼 모터 왕복 테스트
"""

import argparse
import glob
import sys
import time

from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

# 스캔 대상 ID 범위. SO-101은 1~6을 사용.
SCAN_IDS = range(1, 11)
STS3215_MODEL = 777  # rustypot가 반환하는 STS3215 모델 번호


def autodetect_port() -> str:
    candidates = sorted(glob.glob("/dev/tty.usb*"))
    if not candidates:
        sys.exit(
            "USB 시리얼 디바이스를 찾지 못했습니다. 컨트롤 보드(Feetech Bus Adapter)를 연결했는지 확인하세요.\n"
            "macOS에서 처음 연결 시 시스템 설정 > 개인정보 보호 및 보안에서 허용이 필요할 수 있습니다."
        )
    if len(candidates) == 1:
        return candidates[0]
    print("여러 포트가 발견되었습니다:")
    for i, p in enumerate(candidates):
        print(f"  [{i}] {p}")
    choice = input("사용할 포트 번호: ")
    return candidates[int(choice)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="시리얼 포트 (기본: 자동 탐지)")
    parser.add_argument("--wiggle", type=int, metavar="ID", help="해당 ID 모터를 왕복 동작시켜 테스트")
    args = parser.parse_args()

    port = args.port or autodetect_port()
    print(f"포트: {port}")

    # ping 스캔용이라 모델은 sts3215로 가정하고 ID별 더미 이름을 등록한다.
    bus = SerialMotorsBus(
        port=port,
        motors={f"id_{i}": Motor(i, "sts3215", MotorNormMode.DEGREES) for i in SCAN_IDS},
    )
    bus.connect(handshake=False)
    try:
        # --- 1. ID 스캔 ---
        found = {}
        print("\n[1] 모터 스캔 (ping)")
        for i in SCAN_IDS:
            model = bus.ping(f"id_{i}")
            status = "OK (STS3215)" if model == STS3215_MODEL else (f"응답함 (model={model})" if model else "응답 없음")
            print(f"  ID {i:2d}: {status}")
            if model:
                found[i] = f"id_{i}"

        if not found:
            print("\n응답하는 모터가 없습니다. 전원/케이블/통신 배선을 확인하세요.")
            print("힌트: 새 모터는 ID가 모두 1이라 한 대만 달아야 보입니다 (lerobot-setup-motors 참고).")
            return

        # --- 2. 현재 위치 읽기 ---
        print(f"\n[2] 현재 위치 읽기 ({len(found)}개 모터)")
        for i, name in found.items():
            pos = bus.read("Present_Position", name, normalize=False)
            torque = bus.read("Torque_Enable", name, normalize=False)
            print(f"  ID {i:2d}: position={pos:4d}  torque={'ON' if torque else 'off'}")

        # --- 3. 모니터링 (10초간, Ctrl+C로 중단 가능) ---
        print("\n[3] 위치 모니터링 10초 — 모터를 손으로 움직여 값이 변하는지 확인 (Ctrl+C로 스킵)")
        try:
            t0 = time.time()
            while time.time() - t0 < 10:
                readings = {i: bus.read("Present_Position", n, normalize=False) for i, n in found.items()}
                line = "  " + "  ".join(f"{i}:{v:4d}" for i, v in sorted(readings.items()))
                print(line, end="\r", flush=True)
                time.sleep(0.1)
            print()
        except KeyboardInterrupt:
            print("\n  모니터링 중단")

        # --- 4. 왕복 동작 테스트 (선택) ---
        if args.wiggle:
            i = args.wiggle
            if i not in found:
                print(f"\nID {i} 모터가 응답하지 않아 왕복 테스트를 건너뜁니다.")
                return
            name = found[i]
            pos = bus.read("Present_Position", name, normalize=False)
            amp, steps = 100, 50  # ±100 유닛 (~±10도), 천천히
            print(f"\n[4] ID {i} 왕복 테스트 (±{amp} 카운트). 팔이 부딪힐 여지가 없는지 먼저 확인하세요.")
            if input("계속하려면 Enter, 중단하려면 Ctrl+C: ").strip() == "q":
                return
            bus.write("Torque_Enable", name, 1, normalize=False)
            try:
                for _ in range(2):  # 2회 왕복
                    for step in range(1, steps + 1):
                        bus.write("Goal_Position", name, pos + amp * step // steps, normalize=False)
                        time.sleep(0.02)
                    for step in range(1, steps + 1):
                        bus.write("Goal_Position", name, pos + amp * (steps - step) // steps, normalize=False)
                        time.sleep(0.02)
                    for step in range(1, steps + 1):
                        bus.write("Goal_Position", name, pos - amp * step // steps, normalize=False)
                        time.sleep(0.02)
                    for step in range(1, steps + 1):
                        bus.write("Goal_Position", name, pos - amp * (steps - step) // steps, normalize=False)
                        time.sleep(0.02)
            finally:
                bus.write("Torque_Enable", name, 0, normalize=False)
                print("  완료, 토크 해제")
    finally:
        # 등록만 된 미응답 모터까지 토크 해제를 시도하며 에러가 나지 않도록 끊기만 한다.
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
