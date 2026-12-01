# SO-101 양팔 수건 개기 실물 워크플로우 (LeRobot v3)

`soarm-control`에서 실제 SO-101 양팔(`bi_so_follower` / `bi_so_leader`)을 연결해 수건 개기 데이터를 수집하고 정책(ACT / Diffusion / SmolVLA 등)을 실행하기 위한 표준 절차입니다.

## 참고 데이터셋 스키마 (`CoRL2026-CSI/SO101-DualArm-teleop_fold_towel_100epi`)
- `robot_type`: `bi_so_follower` (12-DoF: 왼팔 6 + 오른팔 6)
- `fps`: `30`
- 카메라 3대 (우리 리그 구성과 동일):
  - `observation.images.left_top` (오버헤드 탑 카메라)
  - `observation.images.left_wrist` (왼손 손목 카메라)
  - `observation.images.right_wrist` (오른손 손목 카메라)
- `action` / `observation.state`: 각 12차원 관절 목표·현재 각도

## 1. 장비 연결 후 사전 점검 (모터 무구동)

```bash
cd /Users/taehyeon/Work/projects/robot-gymnasium/soarm-control

# 1) 포트·보정 파일·패키지 읽기 전용 확인
uv run python scripts/preflight.py

# 2) USB 시리얼 포트 식별 (리더/팔로워 좌·우 4개)
uv run lerobot-find-port

# 3) 카메라 인덱스 및 해상도 확인
uv run lerobot-find-cameras opencv
```

## 2. 모터 ID 확인 및 관절 캘리브레이션

```bash
# 모터 응답 스캔 (읽기 전용)
uv run python scripts/test_motors.py --port /dev/tty.usbmodemXXXX

# 팔로워/리더 캘리브레이션 (기존 보정이 현재 장비와 다를 때만 실행)
uv run lerobot-calibrate --robot.type=bi_so101_follower \
  --robot.left_arm_port=/dev/tty.usbmodemL_FOLLOWER \
  --robot.right_arm_port=/dev/tty.usbmodemR_FOLLOWER
```

## 3. 양팔 텔레옵 검증 & 에피소드 녹화 (예: 10 에피소드 테스트)

```bash
# 텔레옵 동작 먼저 검증 (사용자 입회 + 전원 차단 수단 확보 필수)
uv run lerobot-teleoperate \
  --robot.type=bi_so101_follower \
  --robot.left_arm_port=/dev/tty.usbmodemL_FOLLOWER \
  --robot.right_arm_port=/dev/tty.usbmodemR_FOLLOWER \
  --teleop.type=bi_so101_leader \
  --teleop.left_arm_port=/dev/tty.usbmodemL_LEADER \
  --teleop.right_arm_port=/dev/tty.usbmodemR_LEADER

# 10 에피소드 테스트 수집 (로컬 저장, 푸시 비활성화)
uv run lerobot-record \
  --robot.type=bi_so101_follower \
  --robot.left_arm_port=/dev/tty.usbmodemL_FOLLOWER \
  --robot.right_arm_port=/dev/tty.usbmodemR_FOLLOWER \
  --teleop.type=bi_so101_leader \
  --teleop.left_arm_port=/dev/tty.usbmodemL_LEADER \
  --teleop.right_arm_port=/dev/tty.usbmodemR_LEADER \
  --dataset.repo_id=local/so101_fold_towel_test \
  --dataset.num_episodes=10 \
  --dataset.single_task="Fold the towel in half" \
  --dataset.push_to_hub=false
```

## 4. 샘플 데이터셋 확인

```bash
uv run python scripts/inspect_dataset.py --root ../data/so101_fold_towel_10epi --episodes 10
```
