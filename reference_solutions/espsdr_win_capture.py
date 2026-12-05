#!/usr/bin/env python3
"""
espsdr_win_capture.py

WSL2/Linux 없이 Windows 기본 Python(pyserial + numpy + matplotlib)만으로
ESP-SDR 펌웨어의 시리얼 프로토콜(CAP20 / CAP16)을 통해 Raw I/Q 샘플을 직접 수신·검증·시각화하는 스크립트.

프로토콜 기준: https://github.com/ESPARGOS/esp-sdr/blob/main/docs/protocol.md
  - 직렬 포트: Native USB 또는 2 Mbaud UART (8N1, 흐름 제어 없음)
  - 전송 순서: SYNC <nonce> -> INFO / LIMITS? -> FREQ / GAIN / BANDWIDTH -> CAP20(또는 CAP16) -> RELEASE
  - 응답 형식: DATA <samples> <crc32-hex> <capture-us>\n + 바이너리 페이로드
  - 주의사항: CAP16과 CAP20 모두 (I, -Q) 순서로 전송되므로 디코딩 시 Q 부호를 반전(-Q -> +Q)해야 함.

설치:
  pip install pyserial numpy matplotlib

실행 예시 (Windows PowerShell / CMD):
  python espsdr_win_capture.py --port COM5 --freq 2442 --rate-code 1 --samples 4096 --mode CAP20 --save capture.cf32
  python espsdr_win_capture.py --self-test
"""

from __future__ import annotations

import argparse
import secrets
import sys
import time
import zlib
from typing import Tuple

import numpy as np

RATE_CODE_TO_MSPS = {
    0: 80.0,
    1: 40.0,
    2: 20.0,
    3: 10.0,
    4: 8.0,
    5: 4.0,
    6: 16.0,
    7: 32.0,
    8: 10.667,
    9: 6.4,
}


def decode_cap16(payload: bytes, num_samples: int) -> np.ndarray:
    """CAP16 페이로드(int8 I, int8 -Q)를 표준 복소수 (I + jQ) complex64 배열로 디코딩."""
    expected = num_samples * 2
    if len(payload) != expected:
        raise ValueError(f"CAP16 payload length mismatch: got {len(payload)}, expected {expected}")
    raw = np.frombuffer(payload, dtype=np.int8).reshape(-1, 2)
    i_vals = raw[:, 0].astype(np.float32)
    q_vals = -raw[:, 1].astype(np.float32)  # protocol.md: Q is negated in transmitted samples
    return (i_vals + 1j * q_vals).astype(np.complex64)


def decode_cap20(payload: bytes, num_samples: int) -> np.ndarray:
    """CAP20 페이로드(LSB-first, 샘플당 20비트: bits 0..9 = s10 I, bits 10..19 = s10 -Q) 디코딩."""
    expected_bytes = (num_samples * 20 + 7) // 8
    if len(payload) != expected_bytes:
        raise ValueError(f"CAP20 payload length mismatch: got {len(payload)}, expected {expected_bytes}")

    # 2샘플(40비트) = 정확히 5바이트 단위로 고속 언패킹 (홀수 샘플 끝처리 포함)
    b = np.frombuffer(payload, dtype=np.uint8)
    n_pairs = num_samples // 2
    i_out = np.empty(num_samples, dtype=np.int16)
    neg_q_out = np.empty(num_samples, dtype=np.int16)

    if n_pairs > 0:
        g = b[: n_pairs * 5].reshape(n_pairs, 5).astype(np.uint64)
        word40 = g[:, 0] | (g[:, 1] << 8) | (g[:, 2] << 16) | (g[:, 3] << 24) | (g[:, 4] << 32)
        s0 = word40 & 0xFFFFF
        s1 = (word40 >> 20) & 0xFFFFF

        even_end = n_pairs * 2
        i_out[0:even_end:2] = (s0 & 0x3FF).astype(np.int16)
        neg_q_out[0:even_end:2] = ((s0 >> 10) & 0x3FF).astype(np.int16)
        i_out[1:even_end:2] = (s1 & 0x3FF).astype(np.int16)
        neg_q_out[1:even_end:2] = ((s1 >> 10) & 0x3FF).astype(np.int16)

    if num_samples % 2 == 1:
        tail = b[n_pairs * 5 :]
        w20 = int(tail[0]) | (int(tail[1]) << 8) | ((int(tail[2]) & 0x0F) << 16)
        i_out[-1] = w20 & 0x3FF
        neg_q_out[-1] = (w20 >> 10) & 0x3FF

    # 10비트 2의 보수 부호 확장 (512..1023 -> -512..-1)
    i_out = np.where(i_out >= 512, i_out - 1024, i_out)
    neg_q_out = np.where(neg_q_out >= 512, neg_q_out - 1024, neg_q_out)

    # protocol.md: Q is negated in transmitted samples -> negate back to standard +Q
    q_out = -neg_q_out
    return (i_out.astype(np.float32) + 1j * q_out.astype(np.float32)).astype(np.complex64)


class EspSdrSerialClient:
    def __init__(self, port: str, baudrate: int = 2_000_000, timeout: float = 2.0):
        import serial  # pyserial

        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            rtscts=False,
            dsrdtr=False,
        )

    def close(self) -> None:
        try:
            self.command("RELEASE")
        except Exception:
            pass
        self.ser.close()

    def _readline_ascii(self) -> str:
        line = self.ser.readline()
        if not line:
            raise TimeoutError("ESP-SDR 응답 타임아웃 (포트/보드레이트/케이블을 확인하세요)")
        return line.decode("ascii", errors="replace").strip()

    def sync(self, retries: int = 5) -> None:
        """포트 오픈 직후 리셋 로그나 잔여 버퍼를 비우고 SYNC <nonce>로 동기화."""
        time.sleep(0.25)
        self.ser.reset_input_buffer()
        for _ in range(retries):
            nonce = secrets.token_hex(4)
            target = f"SYNC {nonce}"
            self.ser.write((target + "\n").encode("ascii"))
            self.ser.flush()
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                line = self.ser.readline().decode("ascii", errors="replace").strip()
                if line == target:
                    return
        raise RuntimeError("ESP-SDR SYNC 핸드셰이크 실패 (시리얼 모니터가 열려 있지 않은지 확인하세요)")

    def command(self, cmd: str) -> str:
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()
        reply = self._readline_ascii()
        if reply.startswith("ERR"):
            raise RuntimeError(f"ESP-SDR 명령 오류 ({cmd}): {reply}")
        return reply

    def read_exact(self, nbytes: int) -> bytes:
        chunks = bytearray()
        while len(chunks) < nbytes:
            chunk = self.ser.read(nbytes - len(chunks))
            if not chunk:
                raise TimeoutError(f"바이너리 페이로드 수신 중단: {len(chunks)}/{nbytes} bytes")
            chunks.extend(chunk)
        return bytes(chunks)

    def capture(self, mode: str, num_samples: int, rate_code: int) -> Tuple[np.ndarray, int]:
        mode_u = mode.upper()
        if mode_u not in ("CAP16", "CAP20"):
            raise ValueError("mode는 CAP16 또는 CAP20만 지원합니다.")

        header = self.command(f"{mode_u} {num_samples} {rate_code}")
        parts = header.split()
        if len(parts) < 4 or parts[0] != "DATA":
            raise RuntimeError(f"예상치 못한 DATA 헤더: {header}")

        got_samples = int(parts[1])
        expected_crc = int(parts[2], 16)
        capture_us = int(parts[3])

        nbytes = got_samples * 2 if mode_u == "CAP16" else (got_samples * 20 + 7) // 8
        payload = self.read_exact(nbytes)

        actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
        if actual_crc != expected_crc:
            raise ValueError(
                f"CRC32 불일치: actual=0x{actual_crc:08x}, expected=0x{expected_crc:08x} "
                f"(UART 어댑터 2 Mbaud 안정성 확인 필요)"
            )

        iq = decode_cap16(payload, got_samples) if mode_u == "CAP16" else decode_cap20(payload, got_samples)
        return iq, capture_us


def plot_spectrum(iq: np.ndarray, center_mhz: float, fs_msps: float, title: str) -> None:
    import matplotlib.pyplot as plt

    # DC 오프셋 제거 + Hann 윈도우 FFT
    iq_ac = iq - np.mean(iq)
    win = np.hanning(len(iq_ac))
    spec = np.fft.fftshift(np.fft.fft(iq_ac * win))
    psd_db = 20.0 * np.log10(np.abs(spec) / (np.sum(win) / 2.0) + 1e-12)
    freqs_mhz = center_mhz + np.fft.fftshift(np.fft.fftfreq(len(iq_ac), d=1.0 / fs_msps))

    plt.figure(figsize=(10, 4.5))
    plt.plot(freqs_mhz, psd_db, linewidth=1.0)
    plt.title(title)
    plt.xlabel("Frequency (MHz)")
    plt.ylabel("Relative Amplitude (dB)")
    plt.grid(True, alpha=0.35)
    plt.tight_layout()
    plt.show()


def run_self_test() -> None:
    """실제 보드 없이 CAP20 비트 패킹/언패킹, 10비트 부호 확장, Q 반전, CRC32 검증."""
    rng = np.random.default_rng(42)
    n = 1025  # 홀수 길이까지 검증
    i_true = rng.integers(-512, 512, size=n, dtype=np.int16)
    q_true = rng.integers(-511, 512, size=n, dtype=np.int16)  # -q가 -511..511 범위 유지
    neg_q = -q_true

    # protocol.md 규칙대로 LSB-first 20-bit 연속 패킹
    bitstream = 0
    for idx in range(n - 1, -1, -1):
        w20 = (int(i_true[idx]) & 0x3FF) | ((int(neg_q[idx]) & 0x3FF) << 10)
        bitstream = (bitstream << 20) | w20
    nbytes = (n * 20 + 7) // 8
    payload = bitstream.to_bytes(nbytes, byteorder="little")

    decoded = decode_cap20(payload, n)
    expected = (i_true.astype(np.float32) + 1j * q_true.astype(np.float32)).astype(np.complex64)
    assert np.array_equal(decoded, expected), "CAP20 디코딩 불일치!"

    crc = zlib.crc32(payload) & 0xFFFFFFFF
    print(f"[SELF-TEST OK] CAP20 {n} samples ({nbytes} bytes), CRC32=0x{crc:08x}, max_err=0.0")


def main() -> int:
    parser = argparse.ArgumentParser(description="Windows Python ESP-SDR Serial Raw I/Q Capture")
    parser.add_argument("--port", help="Windows COM 포트 (예: COM5)")
    parser.add_argument("--baud", type=int, default=2_000_000, help="보드레이트 (기본: 2000000)")
    parser.add_argument("--freq", type=int, default=2442, help="중심 주파수 MHz (기본: 2442)")
    parser.add_argument("--rate-code", type=int, default=1, help="샘플레이트 코드 (0=80, 1=40, 2=20, 6=16 MS/s)")
    parser.add_argument("--samples", type=int, default=4096, help="캡처 샘플 수 (최대 16380)")
    parser.add_argument("--mode", choices=["CAP16", "CAP20"], default="CAP20", help="캡처 포맷 (기본: CAP20)")
    parser.add_argument("--gain", default="HARDWARE", help="HARDWARE 또는 수동 인덱스 숫자 (예: 30)")
    parser.add_argument("--bw", type=int, default=None, help="아날로그 대역폭 MHz (0=최대, 미지정 시 기본값)")
    parser.add_argument("--save", help="complex64 Raw I/Q 저장 경로 (예: capture.cf32)")
    parser.add_argument("--no-plot", action="store_true", help="스펙트럼 그래프 표시 생략")
    parser.add_argument("--self-test", action="store_true", help="보드 없이 CAP20 디코더 자가 검증 실행")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return 0

    if not args.port:
        parser.error("--port COMx 인자가 필요합니다 (또는 --self-test 사용).")

    fs_msps = RATE_CODE_TO_MSPS.get(args.rate_code, 40.0)
    client = EspSdrSerialClient(args.port, baudrate=args.baud)
    try:
        client.sync()
        print("INFO  :", client.command("INFO"))
        print("LIMITS:", client.command("LIMITS?"))
        print("FREQ  :", client.command(f"FREQ {args.freq}"))
        if args.gain.upper() == "HARDWARE":
            print("GAIN  :", client.command("GAIN HARDWARE"))
        else:
            print("GAIN  :", client.command(f"GAIN MANUAL {int(args.gain)}"))
        if args.bw is not None:
            print("BW    :", client.command(f"BANDWIDTH {args.bw}"))

        iq, cap_us = client.capture(args.mode, args.samples, args.rate_code)
        print(
            f"캡처 성공: {len(iq)} samples ({args.mode}, {fs_msps} MS/s, {cap_us} us) | "
            f"mean_I={iq.real.mean():+.2f}, mean_Q={iq.imag.mean():+.2f}"
        )

        if args.save:
            iq.tofile(args.save)
            print(f"Raw complex64 I/Q 저장 완료: {args.save}")

        if not args.no_plot:
            plot_spectrum(
                iq,
                center_mhz=float(args.freq),
                fs_msps=fs_msps,
                title=f"ESP-SDR {args.mode} Spectrum @ {args.freq} MHz ({fs_msps} MS/s)",
            )
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
