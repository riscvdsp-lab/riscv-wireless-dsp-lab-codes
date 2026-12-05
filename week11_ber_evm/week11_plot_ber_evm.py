import platform
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# ESP32-S31 실보드 시리얼 모니터 실측 결과 (2026-12-05)
snr_db = np.array([0, 2, 4, 6, 8, 10, 12, 14, 16], dtype=float)
ber    = np.array([0.250000, 0.207031, 0.201758, 0.066211, 0.090039, 0.016016, 0.0, 0.0, 0.0])
evm_db = np.array([0.06, -0.96, -0.87, -4.70, -4.62, -9.03, -12.02, -14.40, -14.51])

if __name__ == "__main__":
    ber_plot = np.maximum(ber, 1e-4)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.3))
    ax1.semilogy(snr_db, ber_plot, "o-", color="#3730A3", linewidth=2, label="ESP32-S31 실측 BER")
    ax1.set_title("QPSK 폭포수 곡선 (SNR vs BER)")
    ax1.set_xlabel("SNR (dB)")
    ax1.set_ylabel("Bit Error Rate (BER)")
    ax1.grid(True, which="both", alpha=0.3)
    ax1.legend()

    ax2.plot(snr_db, evm_db, "s-", color="#0F766E", linewidth=2, label="ESP32-S31 실측 EVM (dB)")
    ax2.axhline(-14.0, color="#DC2626", linestyle="--", linewidth=1.0, label="기준선 (-14 dB)")
    ax2.set_title("신호 품질 여유 (SNR vs EVM)")
    ax2.set_xlabel("SNR (dB)")
    ax2.set_ylabel("EVM (dB)")
    ax2.grid(True, alpha=0.3)
    ax2.legend()
    plt.tight_layout()
    plt.show(block=True)
