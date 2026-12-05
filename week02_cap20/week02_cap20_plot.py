import argparse
import random
import time
import zlib
import numpy as np
import matplotlib.pyplot as plt
import serial
from serial.tools import list_ports

PORT = "COM5"               # 기본 COM 포트 (미탐지 시 ESP 포트 자동 탐색)
BAUD = 2_000_000            # ESP-SDR 기본 속도: 2 Mbaud
FREQ_MHZ = 2442             # 2.4 GHz 중심 주파수 (MHz)
NUM_SAMPLES = 1024          # 캡처할 샘플 수 (짝수 권장)
RATE_CODE = 1               # 0=80, 1=40, 2=20, 6=16 MSa/s
GAIN_CMD = "GAIN HARDWARE"  # 수동 테스트 시 "GAIN MANUAL 30" 등으로 변경


def find_esp_port(preferred: str = PORT) -> str:
    ports = list(list_ports.comports())
    if not ports:
        return preferred
    names = [p.device for p in ports]
    if preferred in names:
        return preferred
    for p in ports:
        info = f"{p.description} {p.hwid}".upper()
        if any(k in info for k in ("303A", "10C4", "1A86", "CP210", "CH340", "CH343", "USB JTAG")):
            print(f"[자동 탐색] {preferred} 없음 -> {p.device} ({p.description}) 사용")
            return p.device
    print(f"[자동 탐색] {preferred} 없음 -> {ports[0].device} ({ports[0].description}) 사용")
    return ports[0].device


def send_cmd(ser: serial.Serial, cmd: str) -> str:
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    for _ in range(10):
        reply = ser.readline().decode("utf-8", errors="replace").strip()
        if not reply:
            continue
        if reply.startswith("ERR"):
            raise RuntimeError(f"명령 오류 ({cmd}): {reply}")
        return reply
    raise RuntimeError(f"응답 시간 초과 ({cmd})")


def sync_board(ser: serial.Serial) -> None:
    old_timeout = ser.timeout
    ser.timeout = 0.35
    try:
        time.sleep(0.25)
        ser.reset_input_buffer()
        for attempt in range(1, 9):
            nonce = str(random.randint(1000, 9999))
            target = f"SYNC {nonce}"
            ser.write((target + "\n").encode("ascii"))
            ser.flush()
            for _ in range(12):
                line = ser.readline().decode("utf-8", errors="replace").strip()
                if line == target:
                    return
                if not line:
                    break
            time.sleep(0.1)
    finally:
        ser.timeout = old_timeout
    avail = ", ".join(f"{p.device}({p.description})" for p in list_ports.comports()) or "없음"
    raise RuntimeError(f"SYNC 실패 ({ser.port}): 감지된 포트=[{avail}]. 포트 점유/케이블/ESP-SDR 펌웨어를 확인하세요.")


def unpack_cap20(payload: bytes, n: int):
    b = np.frombuffer(payload[: (n // 2) * 5], dtype=np.uint8)
    g = b.reshape(-1, 5).astype(np.uint64)
    w40 = g[:, 0] | (g[:, 1] << 8) | (g[:, 2] << 16) | (g[:, 3] << 24) | (g[:, 4] << 32)
    s0 = w40 & 0xFFFFF
    s1 = (w40 >> 20) & 0xFFFFF

    i_raw = np.empty(n, dtype=np.int16)
    nq_raw = np.empty(n, dtype=np.int16)
    i_raw[0::2] = (s0 & 0x3FF).astype(np.int16)
    nq_raw[0::2] = ((s0 >> 10) & 0x3FF).astype(np.int16)
    i_raw[1::2] = (s1 & 0x3FF).astype(np.int16)
    nq_raw[1::2] = ((s1 >> 10) & 0x3FF).astype(np.int16)

    i_val = np.where(i_raw >= 512, i_raw - 1024, i_raw)
    q_val = -np.where(nq_raw >= 512, nq_raw - 1024, nq_raw)
    return i_val, q_val


def main() -> None:
    parser = argparse.ArgumentParser(description="2주차 ESP-SDR CAP20 Raw I/Q 파형 수신기")
    parser.add_argument("--port", default=None, help="COM 포트 지정 (예: COM5)")
    parser.add_argument("--freq", type=int, default=FREQ_MHZ, help="중심 주파수 MHz")
    parser.add_argument("--gain", default=GAIN_CMD, help='이득 명령 (예: "GAIN HARDWARE" 또는 "GAIN MANUAL 30")')
    args = parser.parse_args()

    port = args.port or find_esp_port(PORT)
    print(f"[연결 시도] {port} @ {BAUD} bps ...")

    with serial.Serial(port, BAUD, timeout=2.0, write_timeout=2.0) as ser:
        sync_board(ser)
        print("보드 정보:", send_cmd(ser, "INFO"))
        print("주파수   :", send_cmd(ser, f"FREQ {args.freq}"))
        print("이득     :", send_cmd(ser, args.gain))

        ser.write(f"CAP20 {NUM_SAMPLES} {RATE_CODE}\n".encode("ascii"))
        ser.flush()
        header = ""
        for _ in range(10):
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("DATA "):
                header = line
                break
        if not header:
            raise RuntimeError("CAP20 DATA 헤더 수신 실패")

        _, got_n, crc_hex, cap_us = header.split()[:4]
        got_n = int(got_n)
        nbytes = (got_n * 20 + 7) // 8
        payload = ser.read(nbytes)
        send_cmd(ser, "RELEASE")

        actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
        assert len(payload) == nbytes, f"길이 불일치: {len(payload)} != {nbytes}"
        assert actual_crc == int(crc_hex, 16), "CRC32 불일치! 케이블/보드레이트 확인"
        print(f"수신 성공: {got_n} 샘플 ({nbytes} bytes, {cap_us} us, CRC OK)")

    i_samples, q_samples = unpack_cap20(payload, got_n)
    np.save("my_iq.npy", i_samples + 1j * q_samples)

    plt.figure(figsize=(10, 4))
    plt.plot(i_samples[:200], label="I (In-Phase)")
    plt.plot(q_samples[:200], label="Q (Quadrature)", alpha=0.8)
    plt.axhline(511, color="red", linestyle="--", linewidth=0.8, label="10-bit Clip (+511/-512)")
    plt.axhline(-512, color="red", linestyle="--", linewidth=0.8)
    plt.title(f"ESP32-S31 Raw 10-bit I/Q Time Waveform @ {args.freq} MHz")
    plt.xlabel("Sample Index (n)")
    plt.ylabel("10-bit Signed Value")
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
