#!/usr/bin/env python
"""RAW Feetech ID 부여 스크립트 — FT-SCS 프로토콜 (STS3215).

ping에 모델번호를 실어 응답하는 모터(rustypot 호환)는 scripts/set_motor_id.py 를 쓸 수 있다.
이 스크립트는 raw 프로토콜로 직접 동작하므로 ping이 ACK(6바이트)만 응답하는 펌웨어에서도 쓸 수 있다.

공식 STS 메모리 테이블 기준 (FEETECH Wiki "STS memory table"):
  - 0~4  : 버전 정보 (펌웨어 major/minor, END, 서보 major/minor). 읽기 전용
  - 5    : ID (기본 1)
  - 6    : Baud (기본 0 = 1Mbps)
  - 5~39 : EEPROM 영역 — Lock flag 가 0일 때만 전원 오프 후에도 유지
  - 55   : Lock flag (RAM, 부팅 시 1). 1이면 EEPROM 영역 쓰기가 즉시만 반영되고 전원 오프에 사라짐

프로토콜 주의:
  - READ(addr, n) 응답 프레임: FF FF ID LEN ERR data[n] CK → 데이터는 f[5:-1], LEN = n + 2
  - 쓰기는 지정한 주소에 그대로 착지한다 (주소 오프셋 없음)
  - 응답 상태 레벨이 1이면 WRITE 에 응답이 없다 → 쓴 뒤 반드시 읽어서 검증한다
  - Lock flag 는 RAM 이라 부팅 때마다 1로 돌아온다 → 매번 ID 쓰기 전에 0으로 내린다

전제: 버스에 모터가 정확히 한 대만 연결되어 있어야 한다 (공장 출하 ID=1 가정).

사용 예:
  uv run python scripts/set_motor_id_raw.py --port /dev/tty.usbmodemXXXX --new-id 2
"""

import argparse
import sys
import time
from collections import Counter

import serial

BAUD = 1_000_000
ADDR_VERSION = 0x00  # 0~4
ADDR_ID = 0x05
ADDR_LOCK = 0x37  # 55, SRAM
LOCKED, UNLOCKED = 1, 0


def cksum(*bs: int) -> int:
    return (~(sum(bs))) & 0xFF


def pkt(mid: int, instr: int, params: tuple[int, ...]) -> bytes:
    body = [mid, 2 + len(params), instr, *params]
    return bytes([0xFF, 0xFF, *body, cksum(*body)])


def ping(mid: int) -> bytes:
    return pkt(mid, 0x01, ())


def parse_frames(buf: bytes) -> list[bytes]:
    """체크섬이 유효한 FF FF id len ... ck 프레임만 추출."""
    frames, i = [], 0
    while i < len(buf) - 3:
        if buf[i] == 0xFF and buf[i + 1] == 0xFF:
            ln = buf[i + 3]
            end = i + 4 + ln
            if end <= len(buf) and cksum(*buf[i + 2 : end]) == 0:
                frames.append(buf[i:end])
                i = end
                continue
        i += 1
    return frames


def is_ack(f: bytes) -> bool:
    return len(f) == 6 and f[4] == 0


def is_model_reply(f: bytes) -> bool:
    return len(f) == 7 and f[4] == 0


class RawBus:
    def __init__(self, port: str, timeout: float = 0.1):
        # READ 응답이 30ms 안에 안 오는 호스트(macOS)가 있어 여유 있게 잡는다.
        self.ser = serial.Serial(port, baudrate=BAUD, timeout=timeout)

    def close(self) -> None:
        self.ser.close()

    def transact(self, p: bytes, window: float = 0.05) -> list[bytes]:
        self.ser.reset_input_buffer()
        self.ser.write(p)
        time.sleep(window)
        return parse_frames(self.ser.read(256))

    def ping_hits(self, mid: int, tries: int = 15) -> Counter:
        h: Counter = Counter()
        for _ in range(tries):
            for f in self.transact(ping(mid), window=0.02):
                if f[2] == mid:
                    h[len(f)] += 1
        return h

    def alive(self, mid: int, tries: int = 15) -> bytes | None:
        """ACK 또는 모델 응답 프레임 하나를 반환."""
        for _ in range(tries):
            for f in self.transact(ping(mid), window=0.02):
                if f[2] == mid and (is_ack(f) or is_model_reply(f)):
                    return f
        return None

    def silent(self, mid: int, tries: int = 6) -> bool:
        return all(self.alive(mid, tries=1) is None for _ in range(tries))

    def read_regs(self, mid: int, addr: int, n: int, tries: int = 10) -> bytes | None:
        """mid 모터의 addr 부터 n 바이트. 데이터만 반환 (실패 시 None)."""
        for _ in range(tries):
            for f in self.transact(pkt(mid, 0x02, (addr, n))):
                if len(f) == 6 + n and f[2] == mid and f[4] == 0:
                    return f[5:-1]
        return None

    def write_regs(self, mid: int, addr: int, data: bytes, tries: int = 3) -> None:
        for _ in range(tries):
            self.transact(pkt(mid, 0x03, (addr, *data)), window=0.02)

    def write_verified(self, mid: int, addr: int, data: bytes) -> bool:
        """쓰고 읽어서 확인 (응답 상태 레벨 1에서는 WRITE 에 응답이 없다)."""
        self.write_regs(mid, addr, data)
        time.sleep(0.05)
        got = self.read_regs(mid, addr, len(data))
        return got == data


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="시리얼 포트")
    parser.add_argument("--new-id", type=int, required=True, choices=range(1, 253), help="부여할 새 ID")
    args = parser.parse_args()
    new_id = args.new_id

    bus = RawBus(args.port)
    try:
        # 1. 현재 모터 확인
        f = bus.alive(1)
        if not f:
            sys.exit("ID 1에서 응답 없음. 모터가 한 대 연결돼 있는지, 전원이 켜져 있는지 확인하세요.")
        if is_model_reply(f):
            sys.exit("모델번호를 응답하는 펌웨어입니다. scripts/set_motor_id.py 를 사용하세요.")
        ver = bus.read_regs(1, ADDR_VERSION, 5)
        cur_id = bus.read_regs(1, ADDR_ID, 1)
        print(f"[1] ID 1 모터 확인: 버전 0x00~0x04={ver.hex(' ') if ver else '?'} ID={cur_id.hex() if cur_id else '?'}")

        # 2. 목표 ID가 비었는지 확인
        if new_id != 1 and not bus.silent(new_id):
            sys.exit(f"ID {new_id}에 이미 다른 모터가 응답합니다. 중단.")

        if new_id != (cur_id[0] if cur_id else None):
            # 3. EEPROM 잠금 해제 (Lock flag 55 = 0) — 생략하면 전원 오프에 ID가 1로 되돌아온다
            if not bus.write_verified(1, ADDR_LOCK, bytes([UNLOCKED])):
                sys.exit("Lock flag 를 0으로 쓰지 못했습니다. 케이블/전원 확인 후 재실행.")
            print(f"[2] Lock flag({ADDR_LOCK}) = 0 (EEPROM 쓰기 허용)")

            # 4. ID 쓰기 + 읽어서 검증
            # ID가 바뀌면 그 순간부터 새 ID로만 응답하므로 새 ID에서 읽어 검증한다.
            bus.write_regs(1, ADDR_ID, bytes([new_id]))
            time.sleep(0.05)
            if bus.read_regs(new_id, ADDR_ID, 1) != bytes([new_id]):
                bus.write_regs(new_id, ADDR_LOCK, bytes([LOCKED]))
                sys.exit(f"ID {new_id} 쓰기 검증 실패. 케이블/전원 확인 후 재실행.")
            print(f"[3] ID {new_id} 쓰기 완료 (주소 {ADDR_ID}에서 {new_id} 읽음)")

            # 5. 다시 잠그기 (이후 실수로 EEPROM 을 덮어쓰지 않도록)
            if not bus.write_verified(new_id, ADDR_LOCK, bytes([LOCKED])):
                sys.exit(f"경고: Lock flag 를 1로 되돌리지 못했습니다. 전원을 재연결하면 1로 복구됩니다.")
            print(f"[4] Lock flag = 1 (복원)")
        else:
            print(f"[2] 이미 ID {new_id} 입니다. 쓰기 없이 종료.")

        ok = bus.alive(new_id) is not None and (new_id == 1 or bus.silent(1))
        if not ok:
            sys.exit("검증 실패: 새 ID 응답 또는 기존 ID 침묵이 확인되지 않았습니다.")
        print(f"[5] 완료: ID {new_id}. 전원을 뽑았다 꽂아도 유지되는지 한 번 확인하세요.")
    finally:
        bus.close()


if __name__ == "__main__":
    main()
