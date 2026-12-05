import time
import numpy as np

THRESHOLD_DB = 24.0
LOG_FILE = "rf_monitor_log.csv"

if __name__ == "__main__":
    print("Track A RF Monitor Starter (Simulation Demo Mode)")
    rng = np.random.default_rng(1)
    with open(LOG_FILE, "w", encoding="utf-8") as f:
        f.write("step,freq_mhz,power_db,alert\n")
        for step in range(10):
            pwr_db = 18.0 + (9.0 if step in (3, 7) else 0.0) + float(rng.normal(0, 0.8))
            alert = "ACTIVE!" if pwr_db > THRESHOLD_DB else "quiet"
            print(f"[{step:02d}] 2437 MHz | Power = {pwr_db:5.2f} dB | {alert}")
            f.write(f"{step},2437,{pwr_db:.2f},{alert}\n")
