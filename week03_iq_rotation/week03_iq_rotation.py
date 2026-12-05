import argparse
import platform
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

FS = 40.0
N = 512
F_SIG = +5.0


def get_spectrum_db(sig: np.ndarray) -> np.ndarray:
    win = np.hanning(len(sig))
    spec = np.fft.fftshift(np.fft.fft(sig * win))
    return 20.0 * np.log10(np.abs(spec) / (np.sum(win) * 0.5) + 1e-12)


def plot_three_modes(axes, iq: np.ndarray, fs: float, row_label: str) -> None:
    freqs = np.fft.fftshift(np.fft.fftfreq(len(iq), d=1.0 / fs))
    i_only = np.real(iq)
    iq_conj = np.conj(iq)

    axes[0].plot(freqs, get_spectrum_db(i_only), color="#64748B", linewidth=1.0)
    axes[0].set_title(f"{row_label} 1) I만 사용 (거울상)")
    axes[1].plot(freqs, get_spectrum_db(iq), color="#0F766E", linewidth=1.0)
    axes[1].set_title(f"{row_label} 2) 정상 I + jQ")
    axes[2].plot(freqs, get_spectrum_db(iq_conj), color="#DC2626", linewidth=1.0)
    axes[2].set_title(f"{row_label} 3) Q 부호 반전 (I - jQ)")
    for ax in axes:
        ax.axvline(0.0, color="#94A3B8", linestyle=":", linewidth=0.8)
        ax.set_xlabel("Offset Frequency (MHz)")
        ax.grid(True, alpha=0.3)
    axes[0].set_ylabel("Magnitude (dB)")


def resolve_npy_path(name: str) -> Path | None:
    p = Path(name)
    if p.exists():
        return p
    sibling = Path(__file__).resolve().parent / name
    if sibling.exists():
        return sibling
    return None


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="3주차: 실수(I) vs 복소수(I+jQ) vs Q반전(I-jQ) 스펙트럼 비교")
    parser.add_argument("--npy", default="my_iq.npy", help="2주차에 저장한 실측 I/Q 파일 (있으면 함께 표시)")
    parser.add_argument("--save", default=None, help="화면 대신 PNG로 저장할 경로")
    args = parser.parse_args()

    n = np.arange(N)
    t = n / FS
    iq_syn = np.cos(2 * np.pi * F_SIG * t) + 1j * np.sin(2 * np.pi * F_SIG * t)

    npy_path = resolve_npy_path(args.npy)
    if npy_path is not None:
        iq_raw = np.load(npy_path).astype(np.complex64)
        dc_mean = np.mean(iq_raw)
        iq_real = iq_raw - dc_mean
        print(f"[실측 연동] {npy_path} 로드 완료 (N={len(iq_raw)}, DC 평균={dc_mean.real:.1f}{dc_mean.imag:+.1f}j 제거)")
        fig, axes = plt.subplots(2, 3, figsize=(13, 6.8), sharey="row")
        plot_three_modes(axes[0], iq_syn, FS, "[이론 +5MHz]")
        plot_three_modes(axes[1], iq_real, FS, f"[실측 {npy_path.name}]")
    else:
        print(f"[안내] {args.npy} 없음 -> 이론(+5 MHz) 1행만 표시합니다.")
        fig, axes = plt.subplots(1, 3, figsize=(13, 3.8), sharey=True)
        plot_three_modes(axes, iq_syn, FS, "[이론 +5MHz]")

    plt.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=120)
        print(f"[저장] {args.save}")
    else:
        plt.show()
