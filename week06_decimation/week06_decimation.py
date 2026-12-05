import platform
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

FS_IN = 40.0
M = 4
FS_OUT = FS_IN / M
N_IN = 2048

t = np.arange(N_IN) / FS_IN
x = 1.0 * np.exp(1j * 2 * np.pi * 1.5 * t) + 0.9 * np.exp(1j * 2 * np.pi * 7.0 * t)
y_bad = x[::M]

NUM_TAPS, FC = 15, 3.5
m_idx = np.arange(NUM_TAPS) - (NUM_TAPS - 1) / 2.0
h = 2 * (FC / FS_IN) * np.sinc(2 * (FC / FS_IN) * m_idx) * np.hanning(NUM_TAPS)
h /= np.sum(h)
y_good = np.convolve(x, h, mode="same")[::M]


def spec_db(sig):
    w = np.hanning(len(sig))
    return 20 * np.log10(np.abs(np.fft.fftshift(np.fft.fft(sig * w))) / (np.sum(w) / 2) + 1e-12)


if __name__ == "__main__":
    f_out = np.fft.fftshift(np.fft.fftfreq(len(y_bad), d=1.0 / FS_OUT))
    s_bad = spec_db(y_bad)
    s_good = spec_db(y_good)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.3), sharey=True)
    ax1.plot(f_out, s_bad, color="#DC2626", linewidth=1.2)
    ax1.axvline(-3.0, color="#F59E0B", linestyle="--", linewidth=1.0, label="가짜 에일리어싱 (-3.0 MHz)")
    ax1.axvline(1.5, color="#3B82F6", linestyle=":", linewidth=1.0, label="원본 신호 (+1.5 MHz)")
    ax1.set_title("1) 필터 없이 4배 건너뛰기 (에일리어싱 발생)")
    ax1.legend(loc="lower right", fontsize=8.5)

    ax2.plot(f_out, s_good, color="#0F766E", linewidth=1.2)
    ax2.axvline(-3.0, color="#F59E0B", linestyle="--", linewidth=1.0, label="-3.0 MHz 억제 확인")
    ax2.axvline(1.5, color="#3B82F6", linestyle=":", linewidth=1.0, label="원본 신호 (+1.5 MHz)")
    ax2.set_title("2) 15-tap FIR 필터 후 4배 데시메이션")
    ax2.legend(loc="lower right", fontsize=8.5)

    for ax in (ax1, ax2):
        ax.set_xlabel("Frequency (MHz)")
        ax.grid(True, alpha=0.3)
    ax1.set_ylabel("Magnitude (dB)")
    plt.tight_layout()
    plt.show(block=True)