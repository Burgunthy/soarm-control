# soarm-control

SO-ARM (SO-101) **실물 하드웨어 브링업·캘리브레이션·안전 제어** 전용 저장소입니다 (`robot-gymnasium` 루트 서브모듈, PUBLIC).  
시뮬레이션·데이터셋(`antigravity-robotics`), Isaac/LeIsaac(`lightwheel-robotics`), 정책 학습·이식(`illa-control`, `rua-robotics`)과 역할을 분리해 가벼운 독립 `.venv`를 유지합니다.

## 구조

```text
soarm-control/
├── src/soarm_control/     # 공용 SO-101 계약(contract.py) + 실물 제어·안전 래퍼
│   └── contract.py        # 관절/카메라/태스크 상수, absolute↔delta 액션 변환 헬퍼
├── scripts/
│   ├── preflight.py       # 직렬 포트·보정 파일·패키지 읽기 전용 사전 점검 (모터 무구동)
│   ├── set_motor_id.py    # STS3215 모터 1대씩 ID(1~6) 부여 및 baudrate 검증
│   └── test_motors.py     # 버스 스캔(ping), 위치/토크 모니터링, --wiggle 테스트
├── configs/               # 공용 SO-101 계약 JSON, 포트 매핑, 카메라 보정, z_table
│   └── so101_dual_towel_contract.json
├── tests/
│   └── test_contract.py   # 공용 계약·delta/absolute 변환 단위 테스트
└── docs/
    └── soarm101_setup.md  # 실물 조립·세팅 가이드
```

## 환경 설치

```bash
uv sync
```

## 기본 실행 순서 (장비 연결 후)

```bash
# 1. 읽기 전용 사전 점검 (포트·보정 파일·패키지 확인, 모터 구동 없음)
uv run python scripts/preflight.py

# 2. 모터 통신 스캔 (읽기 전용)
uv run python scripts/test_motors.py

# 3. 필요 시 모터 ID 개별 설정 (모터 1대만 연결한 상태에서)
uv run python scripts/set_motor_id.py --port /dev/tty.usbmodemXXXX --joint gripper
```

> **안전 원칙**: USB 통신 케이블 분리가 모터 전원 차단을 보장하지 않습니다. 모터를 구동하기 전 반드시 전원 차단 수단과 작업 공간을 확인하고 사용자 입회 하에 실행합니다.
