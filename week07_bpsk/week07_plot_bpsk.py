import platform
import numpy as np
import matplotlib.pyplot as plt

if platform.system() == "Windows":
    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
elif platform.system() == "Darwin":
    plt.rcParams["font.family"] = ["AppleGothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

msg, SPS, AMP = "HI", 8, 180
bits = [int(b) for ch in msg.encode("ascii") for b in f"{ch:08b}"]
i_wave = np.repeat([AMP if b else -AMP for b in bits], SPS)
q_wave = np.zeros_like(i_wave)

if __name__ == "__main__":
    print(f"[7주차 BPSK] 문자열 '{msg}' -> {len(bits)}비트: {''.join(map(str, bits))}")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.0), gridspec_kw={"width_ratios": [2.2, 1]})
    ax1.step(range(len(i_wave)), i_wave, where="post", color="#0F766E", linewidth=1.6)
    ax1.axhline(0, color="#94A3B8", linestyle=":", linewidth=0.8)
    ax1.set_title(f"BPSK 시간축 파형 ('{msg}', SPS={SPS}, 진폭=±{AMP})")
    ax1.set_xlabel("Sample Index (n)")
    ax1.set_ylabel("I Amplitude")
    ax1.grid(True, alpha=0.3)

    ax2.scatter(i_wave, q_wave, color="#3730A3", s=70, zorder=3)
    ax2.axhline(0, color="#94A3B8", linestyle=":", linewidth=0.8)
    ax2.axvline(0, color="#94A3B8", linestyle=":", linewidth=0.8)
    ax2.text(-AMP, 28, f"bit 0\n(-{AMP}, 0)", ha="center", fontsize=9, color="#3730A3")
    ax2.text(AMP, 28, f"bit 1\n(+{AMP}, 0)", ha="center", fontsize=9, color="#3730A3")
    ax2.set_title("BPSK 성상도 (2점)")
    ax2.set_xlabel("I (In-Phase)")
    ax2.set_ylabel("Q (Quadrature)")
    ax2.set_xlim(-250, 250)
    ax2.set_ylim(-250, 250)
    ax2.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show(block=True)
