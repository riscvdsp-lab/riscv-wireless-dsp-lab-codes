import platform
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

FS = 40.0
FC = 3.5
NUM_TAPS = 15

m = np.arange(NUM_TAPS) - (NUM_TAPS - 1) / 2.0
h = 2 * (FC / FS) * np.sinc(2 * (FC / FS) * m) * np.hanning(NUM_TAPS)
h /= np.sum(h)

print("static const float FIR_COEFFS[15] = {")
print("    " + ", ".join(f"{c:.6f}f" for c in h))
print("};", flush=True)

if __name__ == "__main__":
    N = 512
    t = np.arange(N) / FS
    x = 1.0 * np.exp(1j * 2 * np.pi * 1.5 * t) + 0.8 * np.exp(1j * 2 * np.pi * 7.0 * t)
    y = np.convolve(x, h, mode="same")
    freqs = np.fft.fftshift(np.fft.fftfreq(N, d=1.0 / FS))

    def spec_db(s):
        w = np.hanning(len(s))
        return 20 * np.log10(np.abs(np.fft.fftshift(np.fft.fft(s * w))) / (np.sum(w) / 2) + 1e-12)

    plt.figure(figsize=(9.5, 4.2))
    plt.plot(freqs, spec_db(x), label="필터 전 (1.5 MHz + 7.0 MHz)", alpha=0.65)
    plt.plot(freqs, spec_db(y), label="15-tap FIR 통과 후 (7.0 MHz 억제)", linewidth=2.0)
    plt.axvline(FC, color="red", ls="--", linewidth=1.0, label=f"차단 주파수 (±{FC} MHz)")
    plt.axvline(-FC, color="red", ls="--", linewidth=1.0)
    plt.title("15-tap FIR Low-Pass Filter Spectrum Comparison")
    plt.xlabel("Frequency (MHz)")
    plt.ylabel("Magnitude (dB)")
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show(block=True)
