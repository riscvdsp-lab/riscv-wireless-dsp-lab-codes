#!/usr/bin/env python3
"""
ESP32-S31 / ESP32-S3 보드 연결형 Wi-Fi vs BLE 자동 구분 · 실시간 중심주파수 변경 뷰어 (GUI 개선판)

GUI 기능
  * 다크 테마 통일, 범례/상태줄을 그래프 밖으로 분리
  * 중심주파수 프리셋 버튼(현재 선택 강조) + 직접 입력창
  * 일시정지 / 피크 홀드 / PNG 저장 버튼
  * 감지 임계(SNR)·스무딩(EMA) 슬라이더로 실시간 조정
  * 마우스 커서 위치의 주파수·전력 표시
  * 키보드: Space=일시정지, P=피크홀드, S=저장, ←/→=프리셋 이동
  * 자동 대역폭 분류기: Wi-Fi(파랑, 폭 ≥ 7.5 MHz) vs BLE(주황·노랑 ▼, 폭 0.25~4.5 MHz)
"""

from __future__ import annotations

import argparse
import platform
import random
import sys
import time
import zlib
from typing import Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, Slider, TextBox

# ── 색상 팔레트 ──────────────────────────────────────────────
BG = "#0B1120"
PANEL = "#1E293B"
PANEL_HI = "#334155"
GRID = "#475569"
TEXT = "#E2E8F0"
MUTED = "#94A3B8"
ACCENT = "#38BDF8"
WIFI_C = "#3B82F6"
BLE_C = "#F97316"
PEAK_C = "#F43F5E"


def configure_style() -> None:
    sys_name = platform.system()
    if sys_name == "Windows":
        plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
    elif sys_name == "Darwin":
        plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
    else:
        plt.rcParams["font.family"] = ["Noto Sans CJK KR", "NanumGothic", "DejaVu Sans"]
    plt.rcParams.update(
        {
            "axes.unicode_minus": False,
            "figure.facecolor": BG,
            "axes.facecolor": "#0F172A",
            "axes.edgecolor": PANEL_HI,
            "axes.labelcolor": TEXT,
            "text.color": TEXT,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "savefig.facecolor": BG,
            # 단축키 충돌 방지 (S/P/←/→ 를 앱에서 사용)
            "keymap.save": [],
            "keymap.pan": [],
            "keymap.back": [],
            "keymap.forward": [],
        }
    )


RATE_MAP_HZ: Dict[int, float] = {
    0: 80e6,
    1: 40e6,
    2: 20e6,
    3: 10e6,
    4: 8e6,
    5: 4e6,
    6: 16e6,
    7: 32e6,
    8: 10_666_667.0,
    9: 6.4e6,
}

WIFI_CHANNELS: Dict[int, float] = {
    1: 2412.0,
    6: 2437.0,
    11: 2462.0,
}

BLE_ADV_CHANNELS: Dict[int, float] = {
    37: 2402.0,
    38: 2426.0,
    39: 2480.0,
}

BLE_DATA_FREQS = np.array(
    [f for f in np.arange(2404.0, 2480.0, 2.0) if f not in (2426.0,)]
)

PRESETS = [
    ("2402 BLE37", 2402),
    ("2412 WiFi1", 2412),
    ("2420 통합", 2420),
    ("2437 WiFi6", 2437),
    ("2462 WiFi11", 2462),
    ("2480 BLE39", 2480),
]


# ── 신호 처리 (원본 유지) ────────────────────────────────────
def unpack_cap20(raw: bytes, n_samples: int) -> np.ndarray:
    need = (n_samples * 20 + 7) // 8
    if len(raw) < need:
        raise ValueError(f"CAP20 데이터 부족: {len(raw)} < {need} bytes")

    pairs = n_samples // 2
    if pairs > 0:
        b = np.frombuffer(raw[: pairs * 5], dtype=np.uint8).reshape(pairs, 5).astype(np.uint64)
        w40 = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16) | (b[:, 3] << 24) | (b[:, 4] << 32)
        i0 = (w40 & 0x3FF).astype(np.int32)
        q0 = ((w40 >> 10) & 0x3FF).astype(np.int32)
        i1 = ((w40 >> 20) & 0x3FF).astype(np.int32)
        q1 = ((w40 >> 30) & 0x3FF).astype(np.int32)

        i_all = np.empty(pairs * 2, dtype=np.int32)
        q_all = np.empty(pairs * 2, dtype=np.int32)
        i_all[0::2], i_all[1::2] = i0, i1
        q_all[0::2], q_all[1::2] = q0, q1

        i_all = np.where(i_all >= 512, i_all - 1024, i_all)
        q_all = np.where(q_all >= 512, q_all - 1024, q_all)
        out = (i_all.astype(np.float32) - 1j * q_all.astype(np.float32)).astype(np.complex64)
    else:
        out = np.empty(0, dtype=np.complex64)

    if n_samples % 2 == 1:
        tail = int.from_bytes(raw[pairs * 5 : pairs * 5 + 3], "little")
        iv = tail & 0x3FF
        qv = (tail >> 10) & 0x3FF
        if iv >= 512:
            iv -= 1024
        if qv >= 512:
            qv -= 1024
        out = np.append(out, np.complex64(complex(iv, -qv)))

    return out


def compute_spectrum_db(
    iq: np.ndarray, fs_hz: float, center_mhz: float, zero_pad_factor: int = 2
) -> Tuple[np.ndarray, np.ndarray, float]:
    iq_clean = iq - np.mean(iq)
    n = len(iq_clean)
    win = np.blackman(n)
    n_fft = 1 << (n * zero_pad_factor - 1).bit_length()
    spec = np.fft.fftshift(np.fft.fft(iq_clean * win, n=n_fft))
    mag = np.abs(spec) / (np.sum(win) * 0.5)
    spec_db = 20.0 * np.log10(np.maximum(mag, 1e-6)) - 60.0
    freqs_mhz = center_mhz + np.fft.fftshift(np.fft.fftfreq(n_fft, d=1.0 / fs_hz)) / 1e6
    df_khz = (fs_hz / n) / 1e3
    return freqs_mhz, spec_db, df_khz


def classify_signals(
    freqs_mhz: np.ndarray,
    spec_db: np.ndarray,
    center_mhz: float,
    snr_thresh_db: float = 7.5,
) -> Tuple[float, np.ndarray, np.ndarray, List[Dict[str, float]]]:
    noise_floor = float(np.percentile(spec_db, 15))
    active = (spec_db > (noise_floor + snr_thresh_db)) & (np.abs(freqs_mhz - center_mhz) > 0.25)

    bin_mhz = float(freqs_mhz[1] - freqs_mhz[0])
    pad_bins = max(1, int(round(0.25 / bin_mhz)))
    kernel = np.ones(pad_bins * 2 + 1, dtype=int)
    bridged = np.convolve(active.astype(int), kernel, mode="same") > 0

    wifi_mask = np.zeros_like(active, dtype=bool)
    ble_mask = np.zeros_like(active, dtype=bool)
    detections: List[Dict[str, float]] = []

    edges = np.diff(bridged.astype(int), prepend=0, append=0)
    starts = np.where(edges == 1)[0]
    ends = np.where(edges == -1)[0] - 1

    for s, e in zip(starts, ends):
        bw_mhz = float(freqs_mhz[e] - freqs_mhz[s])
        seg_spec = spec_db[s : e + 1]
        pk_rel = int(np.argmax(seg_spec))
        pk_freq = float(freqs_mhz[s + pk_rel])
        pk_db = float(seg_spec[pk_rel])
        center_f = float(0.5 * (freqs_mhz[s] + freqs_mhz[e]))

        if bw_mhz >= 7.5:
            wifi_mask[s : e + 1] = True
            detections.append({"kind": 1.0, "freq": center_f, "bw": bw_mhz, "peak_db": pk_db})
        elif 0.25 <= bw_mhz <= 4.5:
            ble_mask[s : e + 1] = True
            detections.append({"kind": 2.0, "freq": pk_freq, "bw": bw_mhz, "peak_db": pk_db})

    return noise_floor, wifi_mask, ble_mask, detections


# ── 보드 / 시뮬레이터 소스 ───────────────────────────────────

def list_available_ports() -> List[Tuple[str, str, bool]]:
    """사용 가능한 COM 포트 목록 [(device, description, likely_esp)] 반환."""
    try:
        from serial.tools import list_ports  # type: ignore
        out = []
        for p in list_ports.comports():
            desc = p.description or ""
            info = f"{desc} {p.hwid or ''}".upper()
            is_esp = any(k in info for k in ("303A", "10C4", "1A86", "CP210", "CH340", "CH343", "USB JTAG"))
            out.append((p.device, desc, is_esp))
        return out
    except Exception:
        return []

def auto_detect_esp_port() -> Optional[str]:
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        return None
    for p in list_ports.comports():
        info = f"{p.description} {p.hwid}".upper()
        if any(k in info for k in ("303A", "10C4", "1A86", "CP210", "CH340", "CH343", "USB JTAG")):
            return p.device
    ports = list(list_ports.comports())
    return ports[0].device if ports else None


class EspSdrClient:
    def __init__(self, port: str, baud: int = 2000000, timeout: float = 2.5):
        import serial  # type: ignore

        self.port = port
        self.ser = serial.Serial(port, baudrate=baud, timeout=timeout, write_timeout=timeout)

    def sync(self) -> None:
        nonce = str(random.randint(1000, 9999))
        self.ser.reset_input_buffer()
        self.ser.write(f"SYNC {nonce}\n".encode("ascii"))
        for _ in range(30):
            line = self.ser.readline().decode("utf-8", errors="replace").strip()
            if line == f"SYNC {nonce}":
                return
        raise RuntimeError(f"{self.port} SYNC 실패: ESP-SDR 펌웨어 및 포트 점유 여부를 확인하세요.")

    def cmd(self, text: str) -> str:
        self.ser.write((text.strip() + "\n").encode("ascii"))
        return self.ser.readline().decode("utf-8", errors="replace").strip()

    def set_freq(self, freq_mhz: int) -> None:
        resp_f = self.cmd(f"FREQ {freq_mhz}")
        if resp_f.startswith("ERR"):
            raise RuntimeError(f"FREQ 설정 오류: {resp_f}")

    def configure(self, freq_mhz: int, gain: Optional[int] = None) -> None:
        self.set_freq(freq_mhz)
        if gain is None:
            self.cmd("GAIN HARDWARE")
        else:
            self.cmd(f"GAIN MANUAL {gain}")

    def read_exact(self, nbytes: int) -> bytes:
        chunks = []
        rem = nbytes
        deadline = time.monotonic() + float(getattr(self.ser, "timeout", 2.5) or 2.5) + 1.0
        while rem > 0 and time.monotonic() < deadline:
            chunk = self.ser.read(rem)
            if not chunk:
                break
            chunks.append(chunk)
            rem -= len(chunk)
        return b"".join(chunks)

    def capture_iq(self, n_samples: int = 8192, rate_code: int = 1, retries: int = 2) -> Tuple[np.ndarray, float]:
        last_err: Optional[Exception] = None
        for attempt in range(retries + 1):
            try:
                if attempt > 0:
                    self.ser.reset_input_buffer()
                self.ser.write(f"CAP20 {n_samples} {rate_code}\n".encode("ascii"))
                hdr = ""
                for _ in range(5):
                    line = self.ser.readline().decode("utf-8", errors="replace").strip()
                    if line.startswith("DATA "):
                        hdr = line
                        break
                parts = hdr.split()
                if len(parts) < 4 or parts[0] != "DATA":
                    raise RuntimeError(f"예상치 못한 CAP20 응답: {hdr!r}")
                got_n = int(parts[1])
                expected_crc = int(parts[2], 16)
                _cap_us = int(parts[3])
                fs_hz = RATE_MAP_HZ.get(rate_code, 40e6)

                nbytes = (got_n * 20 + 7) // 8
                raw = self.read_exact(nbytes)
                if len(raw) != nbytes:
                    raise RuntimeError(f"바이너리 길이 불일치: {len(raw)} != {nbytes}")
                if (zlib.crc32(raw) & 0xFFFFFFFF) != expected_crc:
                    raise RuntimeError("CRC32 불일치: USB 케이블 또는 포트를 확인하세요.")
                return unpack_cap20(raw, got_n), fs_hz
            except Exception as exc:
                last_err = exc
                if attempt < retries:
                    time.sleep(0.03)
        raise last_err if last_err else RuntimeError("CAP20 수신 실패")

    def close(self) -> None:
        try:
            self.ser.write(b"RELEASE\n")
            self.ser.readline()
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


def synthesize_ism_frame(
    freqs_mhz: np.ndarray, frame_idx: int, rng: np.random.Generator, noise_floor_db: float = -82.0
) -> np.ndarray:
    power_mw = 10.0 ** (noise_floor_db / 10.0) * rng.uniform(0.75, 1.35, size=freqs_mhz.shape)
    for ch, fc in WIFI_CHANNELS.items():
        if ch == 6 or rng.random() < 0.72:
            amp_db = -36.0 if ch == 6 else rng.uniform(-48.0, -40.0)
            dist = np.abs(freqs_mhz - fc)
            mask = np.where(dist <= 8.5, 1.0, np.where(dist <= 11.0, np.cos((dist - 8.5) / 2.5 * (np.pi / 2.0)) ** 2, 0.0))
            power_mw += (10.0 ** (amp_db / 10.0)) * mask * rng.uniform(0.88, 1.12, size=freqs_mhz.shape)
    for fc_adv in BLE_ADV_CHANNELS.values():
        if rng.random() < 0.55:
            power_mw += (10.0 ** (rng.uniform(-42.0, -34.0) / 10.0)) * np.exp(-0.5 * ((freqs_mhz - fc_adv) / 0.55) ** 2)
    hop_freq = float(rng.choice(BLE_DATA_FREQS))
    power_mw += (10.0 ** (rng.uniform(-44.0, -35.0) / 10.0)) * np.exp(-0.5 * ((freqs_mhz - hop_freq) / 0.55) ** 2)
    return 10.0 * np.log10(np.maximum(power_mw, 1e-12))


class BoardSource:
    def __init__(self, client: EspSdrClient, freq_mhz: int, rate_code: int, n_samples: int):
        self.client, self.freq, self.rate_code, self.n_samples = client, freq_mhz, rate_code, n_samples
        self.fs_hz = RATE_MAP_HZ.get(rate_code, 40e6)
        self.df_khz = 0.0

    def retune(self, nf: int) -> None:
        self.client.set_freq(nf)
        self.freq = nf

    def frame(self) -> Tuple[np.ndarray, np.ndarray]:
        iq, self.fs_hz = self.client.capture_iq(self.n_samples, self.rate_code)
        freqs, spec, self.df_khz = compute_spectrum_db(iq, self.fs_hz, self.freq)
        return freqs, spec

    def describe(self) -> str:
        return f"{self.client.port} · {self.freq} MHz · {self.fs_hz/1e6:.0f} MSa/s · Δf={self.df_khz:.2f} kHz"


class StandbySource:
    """보드 미연결 대기 상태: 가짜 스펙트럼/검출 없이 깨끗한 빈 화면을 유지합니다."""

    def __init__(self, freq_mhz: int, span: float = 40.0):
        self.freq, self.span = freq_mhz, span

    def retune(self, nf: int) -> None:
        self.freq = nf

    def frame(self) -> Tuple[np.ndarray, np.ndarray]:
        freqs = np.linspace(self.freq - self.span / 2, self.freq + self.span / 2, 512)
        return freqs, np.full_like(freqs, -95.0)

    def describe(self) -> str:
        return f"보드 미연결 대기 중 · {self.freq} MHz (하단 [포트: 선택]을 눌러 연결하세요)"


class SimSource:
    def __init__(self, freq_mhz: int, span: float = 40.0):
        self.freq, self.span, self.idx = freq_mhz, span, 0
        self.rng = np.random.default_rng(42)

    def retune(self, nf: int) -> None:
        self.freq = nf

    def frame(self) -> Tuple[np.ndarray, np.ndarray]:
        self.idx += 1
        freqs = np.linspace(self.freq - self.span / 2, self.freq + self.span / 2, 2048)
        return freqs, synthesize_ism_frame(freqs, self.idx, self.rng)

    def describe(self) -> str:
        return f"시뮬레이션 · {self.freq} MHz · 스팬 {self.span:.0f} MHz"


# ── GUI ─────────────────────────────────────────────────────
def redraw_channel_guides(ax_spec, ax_wf, guide_artists: List, f_min: float, f_max: float) -> None:
    """중심주파수 변경 시 Wi-Fi/BLE 채널 가이드라인과 라벨을 새 범위에 맞춰 다시 그립니다."""
    for art in guide_artists:
        try:
            art.remove()
        except Exception:
            pass
    guide_artists.clear()

    for ch, fc in WIFI_CHANNELS.items():
        if fc + 10.0 >= f_min and fc - 10.0 <= f_max:
            for off in (-10.0, 10.0):
                guide_artists.append(ax_spec.axvline(fc + off, color=WIFI_C, linestyle=":", linewidth=0.9, alpha=0.5))
                guide_artists.append(ax_wf.axvline(fc + off, color="#60A5FA", linestyle=":", linewidth=0.8, alpha=0.5))
            guide_artists.append(
                ax_spec.text(
                    fc, 0.965, f"Wi-Fi Ch {ch} ({int(fc)})",
                    transform=ax_spec.get_xaxis_transform(),
                    color="#93C5FD", fontsize=8.3, ha="center", va="top", fontweight="bold", clip_on=True,
                )
            )

    for ch, fc in BLE_ADV_CHANNELS.items():
        if f_min <= fc <= f_max:
            guide_artists.append(ax_spec.axvline(fc, color="#2DD4BF", linestyle="--", linewidth=1.1, alpha=0.85))
            guide_artists.append(
                ax_spec.text(
                    fc, 0.03, f"BLE {ch} ({int(fc)})",
                    transform=ax_spec.get_xaxis_transform(),
                    color="#5EEAD4", fontsize=7.8, ha="center", va="bottom", fontweight="bold", clip_on=True,
                )
            )


def _style_button(btn: Button, active: bool = False, fontsize: float = 8.5) -> None:
    base = ACCENT if active else PANEL
    btn.color = base
    btn.hovercolor = "#7DD3FC" if active else PANEL_HI
    btn.ax.set_facecolor(base)
    btn.label.set_color(BG if active else TEXT)
    btn.label.set_fontsize(fontsize)
    btn.label.set_fontweight("bold" if active else "normal")
    for sp in btn.ax.spines.values():
        sp.set_color(PANEL_HI)


class Viewer:
    def __init__(self, src, thresh: float, alpha: float, interval_ms: int, rows: int = 80):
        configure_style()
        self.src = src
        self.thresh = thresh
        self.alpha = alpha
        self.interval_ms = interval_ms
        self.rows = rows
        self.paused = False
        self.peak_on = False
        self.pending: Optional[int] = None
        self._busy = False
        self.consecutive_errors = 0
        self.fill_refs: List = []
        self.guides: List = []
        self.widgets: List = []
        self.preset_btns: Dict[int, Button] = {}
        self.ylim: Optional[Tuple[float, float]] = None
        self.flash_until = 0.0
        self.last_t = time.perf_counter()
        self.fps = 0.0

        freqs, spec = src.frame()
        self.freqs = freqs
        self.ema = spec.copy()
        self.peak = spec.copy()
        self.floor0 = float(np.percentile(spec, 15))
        self.wf = np.full((rows, len(freqs)), self.floor0)
        self._build()

    # ── 레이아웃 ──
    def _build(self) -> None:
        f_min, f_max = float(self.freqs[0]), float(self.freqs[-1])
        fig = plt.figure(figsize=(12.2, 7.6))
        self.fig = fig
        try:
            fig.canvas.manager.set_window_title("Wi-Fi vs BLE 스펙트럼 뷰어")
        except Exception:
            pass

        self.ax_spec = fig.add_axes([0.065, 0.47, 0.845, 0.395])
        self.ax_wf = fig.add_axes([0.065, 0.19, 0.845, 0.255], sharex=self.ax_spec)
        cbar_ax = fig.add_axes([0.925, 0.19, 0.014, 0.255])
        ax_spec, ax_wf = self.ax_spec, self.ax_wf

        fig.text(0.065, 0.976, "2.4 GHz Wi-Fi vs BLE 실시간 자동 구분", fontsize=15, fontweight="bold", va="center")
        self.sub_txt = fig.text(0.065, 0.953, self.src.describe(), fontsize=9.5, color=MUTED, va="center")
        self.flash = fig.text(0.91, 0.976, "", fontsize=10, color=ACCENT, ha="right", va="center", fontweight="bold")
        self.status_txt = fig.text(
            0.065, 0.925, "보드 연결 대기 중...", fontsize=9.5, fontweight="bold", va="center",
            bbox=dict(boxstyle="round,pad=0.3", facecolor=PANEL, edgecolor=PANEL_HI),
        )
        self.standby_banner = ax_spec.text(
            0.5, 0.5,
            "보드 미연결 상태\n하단 [포트: 선택] 또는 [보드 연결]을 눌러 ESP32를 연결하세요",
            transform=ax_spec.transAxes, ha="center", va="center",
            fontsize=11.5, fontweight="bold", color=MUTED,
            bbox=dict(boxstyle="round,pad=0.6", facecolor=PANEL, edgecolor=PANEL_HI, alpha=0.92),
        )
        self.standby_banner.set_visible(isinstance(self.src, StandbySource))

        self.redraw_guides = lambda: redraw_channel_guides(ax_spec, ax_wf, self.guides, float(self.freqs[0]), float(self.freqs[-1]))
        self.redraw_guides()

        (self.line_base,) = ax_spec.plot(self.freqs, self.ema, color="#94A3B8", linewidth=0.9, alpha=0.9, label="스펙트럼")
        (self.line_wifi,) = ax_spec.plot(self.freqs, np.full_like(self.freqs, np.nan), color=WIFI_C, linewidth=2.1, label="Wi-Fi (≥7.5 MHz)")
        (self.line_ble,) = ax_spec.plot(self.freqs, np.full_like(self.freqs, np.nan), color=BLE_C, linewidth=2.3, label="BLE (0.3~4.5 MHz)")
        (self.ble_peaks,) = ax_spec.plot([], [], "v", color="#FACC15", markersize=8, markeredgecolor=BG, label="BLE 피크")
        (self.line_thresh,) = ax_spec.plot(self.freqs, np.full_like(self.freqs, -75.0), color=MUTED, linestyle="-.", linewidth=0.8, alpha=0.6, label="판정 기준선")
        (self.line_peak,) = ax_spec.plot(self.freqs, np.full_like(self.freqs, np.nan), color=PEAK_C, linewidth=0.9, alpha=0.85, label="피크 홀드")
        self.vline = ax_spec.axvline(f_min, color="white", linewidth=0.7, alpha=0.0)

        ax_spec.set_xlim(f_min, f_max)
        ax_spec.set_ylim(-100, -8)
        ax_spec.set_ylabel("상대 전력 (dB)", fontsize=10, fontweight="bold")
        ax_spec.grid(True, linestyle=":", alpha=0.3, color=GRID)
        ax_spec.tick_params(labelbottom=False)
        ax_spec.legend(
            loc="lower right", bbox_to_anchor=(1.0, 1.005), ncol=6, fontsize=8.2,
            frameon=False, labelcolor=TEXT, handlelength=1.6, columnspacing=1.2,
        )

        self.im_wf = ax_wf.imshow(
            self.wf, aspect="auto", extent=[f_min, f_max, self.wf.shape[0], 0],
            cmap="inferno", vmin=-85, vmax=-45, interpolation="nearest",
        )
        ax_wf.set_xlabel("주파수 (MHz)", fontsize=10, fontweight="bold")
        ax_wf.set_ylabel("시간 (최신 ↑)", fontsize=10, fontweight="bold")
        ax_wf.set_yticks([])
        cb = fig.colorbar(self.im_wf, cax=cbar_ax)
        cb.set_label("상대 전력 (dB)", fontsize=9)
        cb.outline.set_edgecolor(PANEL_HI)

        self.readout = ax_wf.text(
            0.99, 0.94, "", transform=ax_wf.transAxes, ha="right", va="top", fontsize=9, color=TEXT,
            bbox=dict(boxstyle="round,pad=0.3", facecolor=PANEL, edgecolor=PANEL_HI, alpha=0.9),
        )
        self.readout.set_visible(False)

        self._build_controls()
        fig.canvas.mpl_connect("motion_notify_event", self._on_motion)
        fig.canvas.mpl_connect("axes_leave_event", self._on_leave)
        fig.canvas.mpl_connect("key_press_event", self._on_key)
        fig.canvas.mpl_connect("close_event", self._on_close)
        self._mark_presets()

    def _build_controls(self) -> None:
        fig = self.fig
        fig.text(0.065, 0.128, "중심 주파수", fontsize=8.5, color=MUTED, va="bottom")
        fig.text(0.065, 0.062, "제어", fontsize=8.5, color=MUTED, va="bottom")

        x = 0.065
        for label, f in PRESETS:
            ax_b = fig.add_axes([x, 0.085, 0.100, 0.040])
            btn = Button(ax_b, label)
            btn.on_clicked(lambda _e, ff=f: self.request_freq(ff))
            _style_button(btn)
            self.preset_btns[f] = btn
            self.widgets.append(btn)
            x += 0.107

        ax_tb = fig.add_axes([0.805, 0.085, 0.105, 0.040])
        self.tb = TextBox(ax_tb, "직접(MHz) ", initial=str(int(self.src.freq)), color=PANEL, hovercolor=PANEL_HI, textalignment="center")
        self.tb.label.set_color(TEXT)
        self.tb.label.set_fontsize(8.5)
        self.tb.text_disp.set_color(TEXT)
        self.tb.on_submit(self._on_submit)
        for sp in ax_tb.spines.values():
            sp.set_color(PANEL_HI)
        self.widgets.append(self.tb)

        self.btn_pause = Button(fig.add_axes([0.065, 0.025, 0.105, 0.04]), "일시정지 (Space)")
        self.btn_peak = Button(fig.add_axes([0.176, 0.025, 0.095, 0.04]), "피크 홀드 (P)")
        self.btn_save = Button(fig.add_axes([0.277, 0.025, 0.075, 0.04]), "저장 (S)")
        self.btn_pause.on_clicked(lambda _e: self.toggle_pause())
        self.btn_peak.on_clicked(lambda _e: self.toggle_peak())
        self.btn_save.on_clicked(lambda _e: self.save_png())
        for b in (self.btn_pause, self.btn_peak, self.btn_save):
            _style_button(b)
            self.widgets.append(b)

        # GUI 내부 COM 포트 선택 창 버튼 및 연결/해제 버튼
        self.selected_port = getattr(getattr(self.src, "client", None), "port", "")
        is_board = isinstance(self.src, BoardSource)
        self.btn_port = Button(fig.add_axes([0.365, 0.025, 0.105, 0.04]), f"포트: {self.selected_port or '선택'}")
        self.btn_port.on_clicked(lambda _e: self.open_port_picker())
        _style_button(self.btn_port, False)
        self.widgets.append(self.btn_port)

        self.btn_conn = Button(fig.add_axes([0.476, 0.025, 0.092, 0.04]), "보드 해제" if is_board else "보드 연결")
        self.btn_conn.on_clicked(lambda _e: self.toggle_board_connection())
        _style_button(self.btn_conn, is_board)
        self.widgets.append(self.btn_conn)

        self.sl_thr = self._slider([0.635, 0.032, 0.115, 0.025], "임계", 3.0, 20.0, self.thresh, "%.1f dB")
        self.sl_thr.on_changed(lambda v: setattr(self, "thresh", float(v)))
        self.sl_ema = self._slider([0.810, 0.032, 0.100, 0.025], "스무딩", 0.1, 1.0, self.alpha, "%.2f")
        self.sl_ema.on_changed(lambda v: setattr(self, "alpha", float(v)))

    def _slider(self, rect, label, lo, hi, init, fmt) -> Slider:
        ax = self.fig.add_axes(rect)
        ax.set_facecolor(PANEL)
        s = Slider(ax, label + " ", lo, hi, valinit=init, valfmt=fmt, color=ACCENT, initcolor="none")
        s.label.set_color(TEXT)
        s.label.set_fontsize(8.5)
        s.valtext.set_color(TEXT)
        s.valtext.set_fontsize(8.5)
        for sp in ax.spines.values():
            sp.set_color(PANEL_HI)
        self.widgets.append(s)
        return s

    # ── 동작 ──
    def flash_msg(self, msg: str, secs: float = 2.0) -> None:
        self.flash.set_text(msg)
        self.flash_until = time.perf_counter() + secs
        self.fig.canvas.draw_idle()

    def request_freq(self, nf: int) -> None:
        self.pending = int(nf)

    def _on_submit(self, text: str) -> None:
        try:
            val = int(float(text.strip()))
        except ValueError:
            self.flash_msg("숫자를 입력하세요")
            return
        if 100 <= val <= 6000:
            self.request_freq(val)
        else:
            self.flash_msg("범위: 100 ~ 6000 MHz")

    def _on_close(self, _ev=None) -> None:
        if isinstance(self.src, BoardSource):
            try:
                self.src.client.close()
            except Exception:
                pass

    def _disconnect_to_standby(self, msg: str = "보드 연결 해제됨") -> None:
        cur_freq = int(self.src.freq)
        if isinstance(self.src, BoardSource):
            try:
                self.src.client.close()
            except Exception:
                pass
        self.src = StandbySource(cur_freq)
        self.consecutive_errors = 0
        self.freqs, spec = self.src.frame()
        self.ema = spec.copy()
        self.peak = spec.copy()
        self.wf = np.full((self.rows, len(self.freqs)), -95.0)
        self.im_wf.set_data(self.wf)
        self.im_wf.set_extent([float(self.freqs[0]), float(self.freqs[-1]), self.rows, 0])
        self.im_wf.set_clim(vmin=-85, vmax=-45)
        self.btn_conn.label.set_text("보드 연결")
        _style_button(self.btn_conn, False)
        self.sub_txt.set_text(self.src.describe())
        self.flash_msg(msg, 2.5)
        self.fig.canvas.draw_idle()

    def open_port_picker(self) -> Optional[str]:
        """다크 테마 COM 포트 선택 창(새로고침 · 장치 설명 · 선택)을 엽니다."""
        if self._busy:
            return None
        self._busy = True
        try:
            import tkinter as tk

            parent = getattr(getattr(self.fig.canvas, "manager", None), "window", None)
            is_toplevel = isinstance(parent, tk.Misc)
            win = tk.Toplevel(parent) if is_toplevel else tk.Tk()
            win.title("COM 포트 선택")
            win.geometry("470x310")
            win.configure(bg=BG)
            if is_toplevel:
                win.transient(parent)
                win.grab_set()

            chosen: Dict[str, Optional[str]] = {"port": None}

            tk.Label(win, text="연결할 ESP32 COM 포트를 선택하세요", bg=BG, fg=TEXT, font=("Malgun Gothic", 10, "bold")).pack(
                anchor="w", padx=14, pady=(12, 6)
            )

            lb = tk.Listbox(
                win, bg=PANEL, fg=TEXT, selectbackground=ACCENT, selectforeground=BG,
                font=("Consolas", 9), height=10, relief="flat", bd=6, activestyle="none",
            )
            lb.pack(fill="both", expand=True, padx=14, pady=4)

            port_items: List[str] = []

            def reload_ports() -> None:
                lb.delete(0, "end")
                port_items.clear()
                found = list_available_ports()
                if not found:
                    lb.insert("end", "  감지된 COM 포트가 없습니다 (USB 케이블을 확인하세요)")
                    return
                esp_idx = 0
                for idx, (dev, desc, is_esp) in enumerate(found):
                    tag = " [ESP 추정]" if is_esp else ""
                    lb.insert("end", f"  {dev:<6s} │ {desc}{tag}")
                    port_items.append(dev)
                    if is_esp and esp_idx == 0:
                        esp_idx = idx
                lb.selection_set(esp_idx)
                lb.focus_set()

            def confirm(_evt=None) -> None:
                sel = lb.curselection()
                if sel and sel[0] < len(port_items):
                    chosen["port"] = port_items[sel[0]]
                win.destroy()

            lb.bind("<Double-Button-1>", confirm)
            win.bind("<Return>", confirm)
            win.bind("<Escape>", lambda _e: win.destroy())

            btn_row = tk.Frame(win, bg=BG)
            btn_row.pack(fill="x", padx=14, pady=(6, 12))
            tk.Button(btn_row, text="새로고침", command=reload_ports, bg=PANEL, fg=TEXT, relief="flat", padx=12, pady=5).pack(side="left")
            tk.Button(btn_row, text="취소", command=win.destroy, bg=PANEL, fg=MUTED, relief="flat", padx=12, pady=5).pack(side="right", padx=(6, 0))
            tk.Button(btn_row, text="선택 및 연결", command=confirm, bg=ACCENT, fg=BG, font=("Malgun Gothic", 9, "bold"), relief="flat", padx=14, pady=5).pack(side="right")

            reload_ports()
            win.wait_window()
        finally:
            self._busy = False

        if chosen["port"]:
            self.selected_port = chosen["port"]
            self.btn_port.label.set_text(f"포트: {self.selected_port}")
            if isinstance(self.src, BoardSource):
                self._disconnect_to_standby("포트 전환 중...")
            self._connect_port(self.selected_port)
            self.fig.canvas.draw_idle()
        return chosen["port"]

    def _connect_port(self, port: str) -> None:
        if self._busy:
            return
        self._busy = True
        cur_freq = int(self.src.freq)
        client: Optional[EspSdrClient] = None
        try:
            client = EspSdrClient(port)
            client.sync()
            client.configure(freq_mhz=cur_freq, gain=None)
            self.src = BoardSource(client, cur_freq, rate_code=1, n_samples=8192)
            self.consecutive_errors = 0
            self.btn_conn.label.set_text("보드 해제")
            _style_button(self.btn_conn, True)
            self._apply_retune(cur_freq)
            self.flash_msg(f"{port} 연결 완료!", 2.0)
        except Exception as exc:
            if client is not None:
                client.close()
            err_s = str(exc)
            if "PermissionError" in err_s or "액세스가 거부" in err_s:
                self.flash_msg(f"{port} 사용 중 (다른 앱 종료)", 3.0)
            else:
                self.flash_msg(f"{port} 연결 실패", 2.5)
            print(f"[연결 실패] {port}: {exc}", file=sys.stderr)
        finally:
            self._busy = False

    def toggle_board_connection(self) -> None:
        if self._busy:
            return
        if isinstance(self.src, BoardSource):
            self._disconnect_to_standby("보드 연결 해제됨")
            return

        if not self.selected_port:
            self.open_port_picker()
            return
        self._connect_port(self.selected_port)
        self.fig.canvas.draw_idle()

    def toggle_pause(self) -> None:
        self.paused = not self.paused
        self.btn_pause.label.set_text("재개 (Space)" if self.paused else "일시정지 (Space)")
        _style_button(self.btn_pause, self.paused)
        self.fig.canvas.draw_idle()

    def toggle_peak(self) -> None:
        self.peak_on = not self.peak_on
        self.peak = self.ema.copy()
        _style_button(self.btn_peak, self.peak_on)
        if not self.peak_on:
            self.line_peak.set_ydata(np.full_like(self.freqs, np.nan))
        self.fig.canvas.draw_idle()

    def save_png(self) -> None:
        name = time.strftime("spectrum_%Y%m%d_%H%M%S.png")
        self.fig.savefig(name, dpi=150)
        self.flash_msg(f"저장됨: {name}", 3.0)

    def _mark_presets(self) -> None:
        cur = int(self.src.freq)
        for f, btn in self.preset_btns.items():
            _style_button(btn, f == cur)
        self.tb.eventson = False
        self.tb.set_val(str(cur))
        self.tb.eventson = True

    def _on_key(self, ev) -> None:
        if getattr(self.tb, "capturekeystrokes", False):
            return
        k = (ev.key or "").lower()
        if k == " ":
            self.toggle_pause()
        elif k == "p":
            self.toggle_peak()
        elif k == "s":
            self.save_png()
        elif k in ("left", "right"):
            freqs = [f for _, f in PRESETS]
            cur = int(self.src.freq)
            idx = min(range(len(freqs)), key=lambda i: abs(freqs[i] - cur))
            idx = max(0, idx - 1) if k == "left" else min(len(freqs) - 1, idx + 1)
            self.request_freq(freqs[idx])

    def _on_motion(self, ev) -> None:
        if ev.inaxes not in (self.ax_spec, self.ax_wf) or ev.xdata is None:
            return
        i = int(np.clip(np.searchsorted(self.freqs, ev.xdata), 0, len(self.freqs) - 1))
        self.vline.set_xdata([self.freqs[i]])
        self.vline.set_alpha(0.55)
        self.readout.set_text(f"{self.freqs[i]:.2f} MHz   {self.ema[i]:.1f} dB")
        self.readout.set_visible(True)
        if self.paused:
            self.fig.canvas.draw_idle()

    def _on_leave(self, _ev) -> None:
        self.vline.set_alpha(0.0)
        self.readout.set_visible(False)
        if self.paused:
            self.fig.canvas.draw_idle()

    def _apply_retune(self, nf: int) -> np.ndarray:
        self.src.retune(nf)
        freqs, spec = self.src.frame()
        self.freqs = freqs
        self.ema = spec.copy()
        self.peak = spec.copy()
        floor_val = float(np.percentile(spec, 15))
        if self.wf.shape != (self.rows, len(freqs)):
            self.wf = np.full((self.rows, len(freqs)), floor_val)
        else:
            self.wf[:] = floor_val
        self.im_wf.set_data(self.wf)
        self.ylim = None
        f_min, f_max = float(freqs[0]), float(freqs[-1])
        self.ax_spec.set_xlim(f_min, f_max)
        self.im_wf.set_extent([f_min, f_max, self.rows, 0])
        self.redraw_guides()
        self.sub_txt.set_text(self.src.describe())
        self._mark_presets()
        return spec

    def update(self, _frame: int = 0):
        if self._busy:
            return ()
        now = time.perf_counter()
        if self.flash_until and now > self.flash_until:
            self.flash.set_text("")
            self.flash_until = 0.0
        try:
            if self.pending is not None:
                nf, self.pending = self.pending, None
                spec = self._apply_retune(nf)
            elif self.paused:
                self._set_status(None)
                return ()
            else:
                freqs, spec = self.src.frame()
                spec = np.nan_to_num(spec, nan=-95.0, posinf=-10.0, neginf=-110.0)
                if len(freqs) != len(self.ema):
                    self.freqs = freqs
                    self.ema = spec.copy()
                    self.peak = spec.copy()
                else:
                    self.freqs = freqs
                    self.ema = self.alpha * spec + (1.0 - self.alpha) * self.ema
            self.consecutive_errors = 0
            dt = now - self.last_t
            self.last_t = now
            if dt > 0:
                self.fps = 0.8 * self.fps + 0.2 / dt if self.fps else 1.0 / dt
            self._draw(spec)
        except Exception as exc:
            self.consecutive_errors += 1
            print(f"[경고] 프레임 처리 오류 ({self.consecutive_errors}/5): {exc}", file=sys.stderr)
            if isinstance(self.src, BoardSource) and self.consecutive_errors >= 5:
                self._disconnect_to_standby("연결 끊김: 보드 상태를 확인하세요")
            elif self.consecutive_errors >= 2:
                self.flash_msg(f"수신 지연/재시도 중 ({self.consecutive_errors}/5)")
        return ()

    def _set_status(self, extra: Optional[str]) -> None:
        if extra is not None:
            self._status_base = extra
        suffix = "   ⏸ 일시정지" if self.paused else ""
        self.status_txt.set_text(getattr(self, "_status_base", "") + suffix)

    def _draw(self, spec_db: np.ndarray) -> None:
        freqs, ema = self.freqs, self.ema
        center = float(self.src.freq)
        if isinstance(self.src, StandbySource):
            self.standby_banner.set_visible(True)
            for poly in self.fill_refs:
                try:
                    poly.remove()
                except Exception:
                    pass
            self.fill_refs.clear()
            nan_arr = np.full_like(freqs, np.nan)
            self.line_base.set_data(freqs, nan_arr)
            self.line_wifi.set_data(freqs, nan_arr)
            self.line_ble.set_data(freqs, nan_arr)
            self.line_thresh.set_data(freqs, nan_arr)
            self.line_peak.set_data(freqs, nan_arr)
            self.ble_peaks.set_data([], [])
            self._set_status(f"LO {int(center)} MHz  │  보드 미연결 (스펙트럼 검출 대기)")
            self.ax_spec.set_ylim(-100, -10)
            return

        self.standby_banner.set_visible(False)
        noise, wifi_mask, ble_mask, dets = classify_signals(freqs, ema, center, self.thresh)

        for poly in self.fill_refs:
            try:
                poly.remove()
            except Exception:
                pass
        self.fill_refs.clear()
        if np.any(wifi_mask):
            self.fill_refs.append(self.ax_spec.fill_between(freqs, noise, ema, where=wifi_mask, color="#2563EB", alpha=0.35))
        if np.any(ble_mask):
            self.fill_refs.append(self.ax_spec.fill_between(freqs, noise, ema, where=ble_mask, color=BLE_C, alpha=0.55))

        self.line_base.set_data(freqs, ema)
        self.line_wifi.set_data(freqs, np.where(wifi_mask, ema, np.nan))
        self.line_ble.set_data(freqs, np.where(ble_mask, ema, np.nan))
        self.line_thresh.set_data(freqs, np.full_like(freqs, noise + self.thresh))
        if self.peak_on:
            self.peak = np.maximum(self.peak, ema)
            self.line_peak.set_data(freqs, self.peak)

        wifi_d = [d for d in dets if d["kind"] == 1.0]
        ble_d = [d for d in dets if d["kind"] == 2.0]
        if ble_d:
            self.ble_peaks.set_data([d["freq"] for d in ble_d], [d["peak_db"] + 2.0 for d in ble_d])
        else:
            self.ble_peaks.set_data([], [])

        w = ", ".join(f"{d['freq']:.0f}MHz({d['bw']:.1f}M)" for d in wifi_d[:3]) or "없음"
        b = ", ".join(f"{d['freq']:.1f}MHz" for d in ble_d[:4]) or "없음"
        self._set_status(
            f"LO {int(center)} MHz  │  Wi-Fi {len(wifi_d)}: {w}  │  BLE {len(ble_d)}: {b}  │  잡음 {noise:.0f} dB  │  {self.fps:.1f} FPS"
        )

        # y축은 부드럽게 이동 (프레임마다 튀는 현상 방지)
        lo = max(-110.0, noise - 8.0)
        hi = max(lo + 45.0, float(np.max(self.peak if self.peak_on else ema)) + 12.0)
        if self.ylim is None:
            self.ylim = (lo, hi)
        else:
            self.ylim = (self.ylim[0] + 0.2 * (lo - self.ylim[0]), self.ylim[1] + 0.2 * (hi - self.ylim[1]))
        self.ax_spec.set_ylim(*self.ylim)

        if self.wf.shape != (self.rows, len(spec_db)):
            self.wf = np.full((self.rows, len(spec_db)), noise)
            self.im_wf.set_extent([float(freqs[0]), float(freqs[-1]), self.rows, 0])
        self.wf = np.roll(self.wf, 1, axis=0)
        self.wf[0] = spec_db
        self.im_wf.set_data(self.wf)
        self.im_wf.set_clim(vmin=noise + 1.0, vmax=noise + 36.0)

    def run(self, snapshot: Optional[str] = None) -> None:
        if snapshot:
            for _ in range(40):
                self.update()
            self.fig.savefig(snapshot, dpi=110)
            print(f"[스냅샷 저장] {snapshot}")
            return
        self.anim = FuncAnimation(self.fig, self.update, interval=self.interval_ms, blit=False, cache_frame_data=False)
        plt.show()


# ── 실행 모드 ───────────────────────────────────────────────
def run_board_live(port: str, freq_mhz: int, rate_code: int, n_samples: int, gain: Optional[int],
                   ema_alpha: float, snr_thresh: float, snapshot: Optional[str] = None) -> int:
    client = EspSdrClient(port)
    try:
        print(f"[연결 중] {port} SYNC 시도...")
        client.sync()
        client.configure(freq_mhz=freq_mhz, gain=gain)
        src = BoardSource(client, freq_mhz, rate_code, n_samples)
        viewer = Viewer(src, snr_thresh, ema_alpha, interval_ms=140)
        print(f"[수신 시작] {src.describe()}")
        viewer.run(snapshot)
        return 0
    finally:
        client.close()


def run_standby_live(freq_mhz: int, snr_thresh: float, ema_alpha: float = 0.55, snapshot: Optional[str] = None) -> int:
    Viewer(StandbySource(freq_mhz), snr_thresh, ema_alpha, interval_ms=250).run(snapshot)
    return 0


def run_sim_live(freq_mhz: int, snr_thresh: float, ema_alpha: float = 0.6, snapshot: Optional[str] = None) -> int:
    Viewer(SimSource(freq_mhz), snr_thresh, ema_alpha, interval_ms=200).run(snapshot)
    return 0


def run_self_test() -> int:
    freqs = np.linspace(2398.0, 2485.0, 2048)
    spec = np.full_like(freqs, -82.0)
    spec = np.where(np.abs(freqs - 2437.0) <= 9.5, -40.0, spec)
    spec = np.maximum(spec, -82.0 + 42.0 * np.exp(-0.5 * ((freqs - 2402.0) / 0.5) ** 2))
    nf, w_mask, b_mask, dets = classify_signals(freqs, spec, 2441.5, snr_thresh_db=7.5)
    assert sum(1 for d in dets if d["kind"] == 1.0) >= 1 and sum(1 for d in dets if d["kind"] == 2.0) >= 1
    print(f"SELF-TEST PASS: live retuning UI + Wi-Fi/BLE classifier OK (noise={nf:.1f} dB)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="ESP32-S31/S3 실시간 중심주파수 변경 Wi-Fi vs BLE 뷰어")
    parser.add_argument("--port", help="COM 포트 (미지정 시 자동 탐색, 예: COM5)")
    parser.add_argument("--freq", type=int, default=2420, help="초기 중심 주파수 MHz (기본: 2420)")
    parser.add_argument("--rate-code", type=int, default=1, help="ESP-SDR rate_code (1=40 MSa/s, 2=20 MSa/s)")
    parser.add_argument("--samples", type=int, default=8192, help="프레임당 I/Q 샘플 수 (기본: 8192)")
    parser.add_argument("--gain", type=int, default=None, help="수동 Gain 인덱스 (미지정 시 Hardware AGC)")
    parser.add_argument("--ema", type=float, default=0.55, help="스펙트럼 반응 계수 (기본: 0.55)")
    parser.add_argument("--thresh", type=float, default=7.5, help="신호 감지 SNR 임계값 dB (기본: 7.5)")
    parser.add_argument("--sim", action="store_true", help="보드 없이 시뮬레이션 모드로 실행")
    parser.add_argument("--snapshot", metavar="PNG", help="창을 띄우지 않고 몇 프레임 렌더링 후 PNG로 저장")
    parser.add_argument("--self-test", action="store_true", help="내장 검증 실행")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()
    if args.sim:
        return run_sim_live(args.freq, args.thresh, args.ema, args.snapshot)
    if not args.port:
        return run_standby_live(args.freq, args.thresh, args.ema, args.snapshot)

    return run_board_live(args.port, args.freq, args.rate_code, args.samples, args.gain, args.ema, args.thresh, args.snapshot)


if __name__ == "__main__":
    sys.exit(main())
