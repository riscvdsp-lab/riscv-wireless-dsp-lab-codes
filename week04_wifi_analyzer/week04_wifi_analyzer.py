import argparse
import platform
import random
import sys
import time
import zlib
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

PORT = "COM5"
BAUD = 2_000_000
SAMPLES = 4096
RATE_CODE = 2           # 2 = 20 MSa/s (Wi-Fi 1개 채널 폭 20 MHz)
FS_MSPS = 20.0
CHANNELS = {1: 2412, 6: 2437, 11: 2462}


def find_esp_port(preferred: str = PORT) -> str:
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    if not ports:
        return preferred
    names = [p.device for p in ports]
    if preferred in names:
        return preferred
    for p in ports:
        info = f"{p.description} {p.hwid}".upper()
        if any(k in info for k in ("303A", "10C4", "1A86", "CP210", "CH340", "CH343", "USB JTAG")):
            print(f"[자동 탐색] {preferred} 없음 -> {p.device} ({p.description}) 사용", flush=True)
            return p.device
    return ports[0].device


def send_cmd(ser, cmd: str) -> str:
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    reply = ser.readline().decode("utf-8", errors="replace").strip()
    if reply.startswith("ERR"):
        raise RuntimeError(f"명령 오류 ({cmd}): {reply}")
    return reply


def sync_board(ser) -> None:
    old_timeout = ser.timeout
    ser.timeout = 0.35
    try:
        time.sleep(0.25)
        ser.reset_input_buffer()
        for _ in range(8):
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
    raise RuntimeError(f"SYNC 실패 ({ser.port}): 포트 점유·케이블·ESP-SDR 펌웨어를 확인하세요.")


def capture_channel_real(ser, freq_mhz: int, retries: int = 2) -> np.ndarray:
    last_err = None
    for attempt in range(retries + 1):
        try:
            if attempt > 0:
                ser.reset_input_buffer()
            ser.write(f"CAP20 {SAMPLES} {RATE_CODE}\n".encode("ascii"))
            ser.flush()
            hdr = ""
            for _ in range(10):
                line = ser.readline().decode("utf-8", errors="replace").strip()
                if line.startswith("DATA "):
                    hdr = line
                    break
            if not hdr:
                raise RuntimeError(f"CAP20 DATA 헤더 미수신 ({freq_mhz} MHz)")
            parts = hdr.split()
            got_n, crc_hex = int(parts[1]), parts[2]
            nbytes = (got_n * 20 + 7) // 8
            payload = ser.read(nbytes)
            if len(payload) != nbytes:
                raise RuntimeError(f"바이너리 길이 불일치: {len(payload)} != {nbytes}")
            if (zlib.crc32(payload) & 0xFFFFFFFF) != int(crc_hex, 16):
                raise RuntimeError("CRC32 불일치")

            b = np.frombuffer(payload[: (got_n // 2) * 5], dtype=np.uint8).reshape(-1, 5).astype(np.uint64)
            w40 = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16) | (b[:, 3] << 24) | (b[:, 4] << 32)
            s0, s1 = w40 & 0xFFFFF, (w40 >> 20) & 0xFFFFF
            i_r = np.empty(got_n, dtype=np.int16)
            nq_r = np.empty(got_n, dtype=np.int16)
            i_r[0::2], nq_r[0::2] = (s0 & 0x3FF), ((s0 >> 10) & 0x3FF)
            i_r[1::2], nq_r[1::2] = (s1 & 0x3FF), ((s1 >> 10) & 0x3FF)
            i_v = np.where(i_r >= 512, i_r - 1024, i_r).astype(np.float32)
            q_v = -np.where(nq_r >= 512, nq_r - 1024, nq_r).astype(np.float32)
            return i_v + 1j * q_v
        except Exception as exc:
            last_err = exc
            time.sleep(0.03)
    raise last_err


def capture_channel_sim(ch_num: int) -> np.ndarray:
    rng = np.random.default_rng(ch_num * 100)
    noise = rng.normal(0, 8, SAMPLES) + 1j * rng.normal(0, 8, SAMPLES)
    boost = {1: 25.0, 6: 65.0, 11: 6.0}[ch_num]
    t = np.arange(SAMPLES) / FS_MSPS
    sig = boost * np.exp(1j * 2 * np.pi * 2.5 * t)
    return (noise + sig + (24 - 17j)).astype(np.complex64)


def analyze_channel(iq: np.ndarray):
    iq_clean = iq - np.mean(iq)
    win = np.hanning(len(iq_clean))
    spec = np.fft.fftshift(np.fft.fft(iq_clean * win))
    psd_db = 20.0 * np.log10(np.abs(spec) / (np.sum(win) * 0.5) + 1e-12)
    avg_power_db = float(10.0 * np.log10(np.mean(np.abs(iq_clean) ** 2) + 1e-12))
    return psd_db, avg_power_db


def main() -> None:
    parser = argparse.ArgumentParser(description="4주차: FFT 기반 2.4 GHz Wi-Fi 채널(1·6·11) 혼잡도 분석기")
    parser.add_argument("--port", default=None, help="COM 포트 지정 (예: COM5)")
    parser.add_argument("--gain", type=int, default=30, help="수동 Gain 인덱스 (기본: 30, 비교 실험을 위해 고정)")
    parser.add_argument("--frames", type=int, default=5, help="채널당 평균낼 캡처 횟수 (기본: 5)")
    parser.add_argument("--sim", action="store_true", help="보드 없이 시뮬레이션 모드로 실행")
    parser.add_argument("--save", default=None, help="화면 대신 PNG로 저장")
    args = parser.parse_args()

    channel_powers, spectra = {}, {}
    if args.sim:
        print("[시뮬레이션 모드] 가상 1·6·11번 채널 분석 중...", flush=True)
        for ch in CHANNELS:
            spectra[ch], channel_powers[ch] = analyze_channel(capture_channel_sim(ch))
    else:
        import serial
        port = args.port or find_esp_port(PORT)
        print(f"[실보드 스캔] {port} 연결 중 (고정 이득 GAIN MANUAL {args.gain})...", flush=True)
        with serial.Serial(port, BAUD, timeout=2.0, write_timeout=2.0) as ser:
            sync_board(ser)
            print("[SYNC 완료] 채널 스캔 시작...", flush=True)
            send_cmd(ser, f"GAIN MANUAL {args.gain}")
            try:
                for ch, freq in CHANNELS.items():
                    send_cmd(ser, f"FREQ {freq}")
                    pwrs, psds = [], []
                    for _ in range(args.frames):
                        psd, pwr = analyze_channel(capture_channel_real(ser, freq))
                        pwrs.append(pwr)
                        psds.append(psd)
                    spectra[ch] = np.mean(psds, axis=0)
                    channel_powers[ch] = float(np.mean(pwrs))
                    print(f"  - Ch {ch} ({freq} MHz): {channel_powers[ch]:.2f} dB", flush=True)
            finally:
                try:
                    send_cmd(ser, "RELEASE")
                except Exception:
                    pass

    best_ch = min(channel_powers, key=channel_powers.get)
    print("채널별 평균 전력 (dB):", {k: round(v, 2) for k, v in channel_powers.items()}, flush=True)
    print(f"--> 추천 Wi-Fi 채널: {best_ch}번 ({CHANNELS[best_ch]} MHz)", flush=True)

    freqs = np.fft.fftshift(np.fft.fftfreq(SAMPLES, d=1.0 / FS_MSPS))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.4))
    colors = {1: "#3B82F6", 6: "#F97316", 11: "#0F766E"}
    for ch, psd in spectra.items():
        ax1.plot(freqs, psd, label=f"Ch {ch} ({CHANNELS[ch]} MHz)", color=colors[ch], alpha=0.88, linewidth=1.1)
    ax1.set_title("Hann Windowed FFT Spectrum (DC Removed)")
    ax1.set_xlabel("Offset Frequency (MHz)")
    ax1.set_ylabel("Magnitude (dB)")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    vals = list(channel_powers.values())
    bars = ax2.bar(
        [f"Ch {c}\n({CHANNELS[c]} MHz)" for c in channel_powers],
        vals,
        color=["#0F766E" if c == best_ch else "#64748B" for c in channel_powers],
        width=0.52,
    )
    for bar, val in zip(bars, vals):
        ax2.text(bar.get_x() + bar.get_width() / 2, val + 0.4, f"{val:.1f} dB", ha="center", va="bottom", fontsize=9)
    ax2.set_ylim(0, max(vals) * 1.15 if max(vals) > 0 else 10)
    ax2.set_title(f"Wi-Fi Channel Power (추천: Ch {best_ch})")
    ax2.set_ylabel("Average Power (dB)")
    ax2.grid(True, axis="y", alpha=0.3)
    plt.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=120)
        print(f"[저장] {args.save}", flush=True)
    else:
        print("[그래프 창 표시 중...]", flush=True)
        plt.show(block=True)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[오류] {exc}", file=sys.stderr, flush=True)
        sys.exit(1)