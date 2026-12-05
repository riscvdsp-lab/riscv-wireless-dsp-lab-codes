#!/usr/bin/env python3
"""
RISC-V 무선 보드(ESP32-S31 / ESP32-S3) 12주 DSP 실습용 통합 툴킷 (다크 테마 프로 에디션)

GUI 기능
  * 다크 슬레이트 테마(#0B1120 / #1E293B / #38BDF8) 및 상단 실시간 상태 배지
  * 백그라운드 스레드 처리로 COM 포트 스캔 · SYNC · 빌드 · 플래싱 중 응답 없음 방지
  * Tab 1: COM 포트 자동 탐지, ESP-SDR SYNC 점검, Wi-Fi/BLE 실시간 스펙트럼 뷰어 바로 실행
  * Tab 2: 5~12주차 C 실습 파라미터(#define / const) 수정, .bak 백업/복원, ESP-IDF 원클릭 빌드·플래싱
  * Tab 3: .bin 원클릭 플래싱 (0x10000 앱 단독 / 0x0 통합 이미지 선택 + 보드레이트 선택)
  * 단축키: F5=포트 새로고침, Ctrl+S=파라미터 저장
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import threading
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ── 색상 팔레트 (wifi_ble_simulator.py와 통일) ────────────────
BG = "#0B1120"
PANEL = "#1E293B"
PANEL_HI = "#334155"
TEXT = "#E2E8F0"
MUTED = "#94A3B8"
ACCENT = "#38BDF8"
OK_C = "#10B981"
WARN_C = "#F59E0B"

SUPPORTED_TARGETS = ("esp32s31", "esp32s3", "esp32", "esp32c6", "esp32c3")

PARAM_SPECS = {
    "SIM_SNR_DB": ("가상 채널 SNR (dB)", "float", "예: 12.0f 또는 4.0f"),
    "SIM_CFO_HZ": ("주파수 오차 CFO (Hz)", "float", "예: 3500.0f 또는 -12000.0f"),
    "SIM_DC_I": ("DC 오프셋 I 성분", "float", "예: 28.0f"),
    "SIM_DC_Q": ("DC 오프셋 Q 성분", "float", "예: -19.0f"),
    "TX_AMPLITUDE": ("송신 진폭 (10비트 한계 ±511)", "float", "예: 180.0f (클리핑: 600.0f)"),
    "SPS": ("심볼당 샘플 수 (Samples/Symbol)", "int", "예: 8 또는 16"),
    "NUM_TAPS": ("FIR 필터 탭 수", "int", "예: 15 또는 31"),
}


def detect_serial_ports() -> List[Dict[str, str]]:
    """연결된 시리얼/USB JTAG 포트 목록을 반환합니다."""
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        return []

    ports = []
    for p in list_ports.comports():
        desc = p.description or ""
        hwid = p.hwid or ""
        is_esp = any(
            k in (desc + " " + hwid).upper()
            for k in ("303A", "10C4", "1A86", "CP210", "CH340", "CH343", "FTDI", "USB JTAG", "SERIAL")
        )
        ports.append(
            {
                "device": p.device,
                "description": desc,
                "hwid": hwid,
                "likely_esp": "YES" if is_esp else "NO",
            }
        )
    return ports


def parse_c_parameters(c_path: Path) -> Dict[str, str]:
    """C 소스 파일에서 #define 또는 const float/int 파라미터 값을 추출합니다."""
    text = c_path.read_text(encoding="utf-8")
    found: Dict[str, str] = {}
    for key in PARAM_SPECS:
        m_def = re.search(rf"^\s*#define\s+{re.escape(key)}\s+([^\s/;]+)", text, re.MULTILINE)
        if m_def:
            found[key] = m_def.group(1)
            continue
        m_var = re.search(
            rf"^\s*(?:static\s+)?const\s+(?:float|int|uint32_t|int32_t)\s+{re.escape(key)}\s*=\s*([^;]+);",
            text,
            re.MULTILINE,
        )
        if m_var:
            found[key] = m_var.group(1).strip()
    return found


def patch_c_parameters(
    c_path: Path, updates: Dict[str, str], make_backup: bool = True
) -> Tuple[Path, List[str]]:
    """C 소스 파일의 파라미터를 수정하고 원본 .bak 백업을 생성합니다."""
    text = c_path.read_text(encoding="utf-8")
    backup_path = c_path.with_suffix(c_path.suffix + ".bak")
    if make_backup and not backup_path.exists():
        shutil.copy2(c_path, backup_path)

    changes: List[str] = []
    new_text = text
    for key, new_val in updates.items():
        val_clean = new_val.strip()
        pat_def = re.compile(rf"^(\s*#define\s+{re.escape(key)}\s+)([^\s/;]+)(.*)$", re.MULTILINE)
        m = pat_def.search(new_text)
        if m:
            old_val = m.group(2)
            if old_val != val_clean:
                new_text = pat_def.sub(rf"\g<1>{val_clean}\g<3>", new_text, count=1)
                changes.append(f"{key}: {old_val} -> {val_clean} (#define)")
            continue

        pat_var = re.compile(
            rf"^(\s*(?:static\s+)?const\s+(?:float|int|uint32_t|int32_t)\s+{re.escape(key)}\s*=\s*)([^;]+)(;.*)$",
            re.MULTILINE,
        )
        m2 = pat_var.search(new_text)
        if m2:
            old_val = m2.group(2).strip()
            if old_val != val_clean:
                new_text = pat_var.sub(rf"\g<1>{val_clean}\g<3>", new_text, count=1)
                changes.append(f"{key}: {old_val} -> {val_clean} (const)")

    if changes:
        c_path.write_text(new_text, encoding="utf-8")
    return backup_path, changes


def restore_c_backup(c_path: Path) -> bool:
    backup_path = c_path.with_suffix(c_path.suffix + ".bak")
    if backup_path.exists():
        shutil.copy2(backup_path, c_path)
        return True
    return False


def check_espsdr_sync(port: str, baud: int = 2000000, timeout: float = 1.8) -> Tuple[bool, str]:
    """ESP-SDR 펌웨어 탑재 보드에 SYNC/INFO 명령을 보내 응답을 확인합니다."""
    try:
        import serial  # type: ignore
    except ImportError:
        return False, "pyserial 미설치: 'python -m pip install pyserial'을 실행하세요."

    try:
        with serial.Serial(port, baudrate=baud, timeout=timeout, write_timeout=timeout) as ser:
            ser.reset_input_buffer()
            ser.write(b"SYNC 2026\n")
            resp = ""
            for _ in range(15):
                line = ser.readline().decode("utf-8", errors="replace").strip()
                if line == "SYNC 2026":
                    resp = line
                    break
            if not resp:
                return False, f"{port} SYNC 응답 없음 (ESP-IDF 루프백 펌웨어 상태이거나 포트 점유 중일 수 있음)"
            ser.write(b"INFO\n")
            info = ser.readline().decode("utf-8", errors="replace").strip()
            return True, f"연결 정상 ({resp}) | 펌웨어 정보: {info or '(없음)'}"
    except Exception as exc:
        return False, f"포트 연결 실패 ({port}): {exc}"


def build_idf_command(
    project_dir: Path,
    port: str,
    target: str = "esp32s31",
    set_target: bool = False,
    flash: bool = True,
) -> List[List[str]]:
    if target not in SUPPORTED_TARGETS:
        raise ValueError(f"지원하지 않는 타깃: {target}")
    cmds: List[List[str]] = []
    if set_target:
        if target == "esp32s31":
            cmds.append(["idf.py", "-C", str(project_dir), "--preview", "set-target", target])
        else:
            cmds.append(["idf.py", "-C", str(project_dir), "set-target", target])
    build_cmd = ["idf.py", "-C", str(project_dir)]
    if flash and port:
        build_cmd.extend(["-p", port, "build", "flash"])
    else:
        build_cmd.append("build")
    cmds.append(build_cmd)
    return cmds


def build_esptool_flash_command(
    bin_path: Path, port: str, offset: str = "0x10000", baud: int = 921600
) -> List[str]:
    return [
        sys.executable,
        "-m",
        "esptool",
        "--chip",
        "auto",
        "--port",
        port,
        "--baud",
        str(baud),
        "write_flash",
        "-z",
        offset,
        str(bin_path),
    ]


def run_command(cmd: List[str], cwd: Optional[Path] = None, dry_run: bool = False) -> Tuple[int, str]:
    cmd_str = " ".join(cmd)
    if dry_run:
        return 0, f"[DRY-RUN] {cmd_str}"
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd) if cwd else None,
            capture_output=True,
            text=True,
            timeout=240,
        )
        out = (proc.stdout or "") + ("\n" + proc.stderr if proc.stderr else "")
        return proc.returncode, out.strip()
    except FileNotFoundError as exc:
        return 127, f"실행 파일 없음: {exc} (ESP-IDF 터미널 또는 가상환경 활성화 여부를 확인하세요.)"
    except Exception as exc:
        return 1, f"실행 오류: {exc}"


# ── 다크 테마 GUI ─────────────────────────────────────────────
def launch_gui() -> int:
    import tkinter as tk
    from tkinter import filedialog, messagebox, scrolledtext, ttk

    root = tk.Tk()
    root.title("RISC-V 무선 보드 DSP 통합 툴킷 (ESP32-S31 / S3)")
    root.geometry("880x680")
    root.configure(bg=BG)

    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL, bordercolor=PANEL_HI)
    style.configure("TFrame", background=BG)
    style.configure("Card.TFrame", background=PANEL)
    style.configure("TLabelframe", background=BG, foreground=ACCENT, bordercolor=PANEL_HI)
    style.configure("TLabelframe.Label", background=BG, foreground=ACCENT, font=("Malgun Gothic", 9, "bold"))
    style.configure("TLabel", background=BG, foreground=TEXT, font=("Malgun Gothic", 9))
    style.configure("Muted.TLabel", background=BG, foreground=MUTED, font=("Malgun Gothic", 8))
    style.configure("Header.TLabel", background=BG, foreground=TEXT, font=("Malgun Gothic", 13, "bold"))
    style.configure("TButton", background=PANEL, foreground=TEXT, bordercolor=PANEL_HI, padding=(10, 5), font=("Malgun Gothic", 9))
    style.map("TButton", background=[("active", PANEL_HI), ("disabled", BG)], foreground=[("disabled", MUTED)])
    style.configure("Accent.TButton", background=ACCENT, foreground=BG, padding=(12, 6), font=("Malgun Gothic", 9, "bold"))
    style.map("Accent.TButton", background=[("active", "#7DD3FC"), ("disabled", PANEL_HI)])
    style.configure("TNotebook", background=BG, borderwidth=0)
    style.configure("TNotebook.Tab", background=PANEL, foreground=MUTED, padding=(14, 6), font=("Malgun Gothic", 9, "bold"))
    style.map("TNotebook.Tab", background=[("selected", PANEL_HI)], foreground=[("selected", ACCENT)])
    style.configure("TCombobox", fieldbackground=PANEL, background=PANEL, foreground=TEXT, arrowcolor=ACCENT)
    style.configure("TEntry", fieldbackground=PANEL, foreground=TEXT, insertcolor=ACCENT)

    # ── 상단 헤더 & 상태 배지 ──
    hdr = ttk.Frame(root, padding=(14, 12, 14, 6))
    hdr.pack(fill="x")
    ttk.Label(hdr, text="RISC-V 무선 보드 DSP 통합 툴킷", style="Header.TLabel").pack(side="left")

    status_var = tk.StringVar(value="대기 중 · 포트 스캔(F5)")
    status_lbl = tk.Label(
        hdr, textvariable=status_var, bg=PANEL, fg=ACCENT,
        font=("Malgun Gothic", 9, "bold"), padx=10, pady=4, bd=1, relief="solid",
    )
    status_lbl.pack(side="right")

    nb = ttk.Notebook(root)
    nb.pack(fill="both", expand=True, padx=14, pady=(4, 10))

    def append_log(widget: scrolledtext.ScrolledText, text: str) -> None:
        root.after(0, lambda: (widget.insert("end", text), widget.see("end")))

    def set_status(msg: str, color: str = ACCENT) -> None:
        root.after(0, lambda: (status_var.set(msg), status_lbl.config(fg=color)))

    # ── TAB 1: 보드 연결 · 포트 진단 · 뷰어 실행 ──
    tab1 = ttk.Frame(nb, padding=12)
    nb.add(tab1, text="1. 보드 연결 · 뷰어 실행")

    top1 = ttk.LabelFrame(tab1, text="시리얼 / USB JTAG 포트 제어", padding=10)
    top1.pack(fill="x", pady=(0, 10))

    port_var = tk.StringVar(value="COM5")
    ttk.Label(top1, text="COM 포트:").grid(row=0, column=0, sticky="w")
    port_combo = ttk.Combobox(top1, textvariable=port_var, width=18)
    port_combo.grid(row=0, column=1, padx=8)

    viewer_freq_var = tk.StringVar(value="2420")
    ttk.Label(top1, text="뷰어 중심(MHz):").grid(row=0, column=4, padx=(14, 4))
    ttk.Entry(top1, textvariable=viewer_freq_var, width=8).grid(row=0, column=5)

    log1 = scrolledtext.ScrolledText(
        tab1, height=20, bg="#0F172A", fg=TEXT, insertbackground=ACCENT,
        font=("Consolas", 9), relief="flat", bd=6,
    )
    log1.pack(fill="both", expand=True)

    def refresh_ports() -> None:
        btn_refresh.config(state="disabled")
        set_status("COM 포트 검색 중...", WARN_C)
        append_log(log1, "[포트 스캔] 장치 검색 중...\n")

        def worker() -> None:
            try:
                ports = detect_serial_ports()
                def update_ui() -> None:
                    port_combo["values"] = [p["device"] for p in ports]
                    if ports:
                        esp_ports = [p["device"] for p in ports if p["likely_esp"] == "YES"]
                        port_var.set(esp_ports[0] if esp_ports else ports[0]["device"])
                        set_status(f"감지됨: {port_var.get()}", OK_C)
                    else:
                        set_status("감지된 COM 포트 없음", WARN_C)
                    log1.insert("end", f"[포트 스캔] {len(ports)}개 포트 발견\n")
                    for p in ports:
                        log1.insert("end", f"  • {p['device']:6s} | {p['description']} (ESP 추정: {p['likely_esp']})\n")
                    log1.see("end")
                    btn_refresh.config(state="normal")
                root.after(0, update_ui)
            except Exception as exc:
                append_log(log1, f"[오류] 포트 검색 실패: {exc}\n")
                set_status("포트 검색 오류", WARN_C)
                root.after(0, lambda: btn_refresh.config(state="normal"))

        threading.Thread(target=worker, daemon=True).start()

    def test_sync() -> None:
        target_port = port_var.get().strip()
        if not target_port:
            append_log(log1, "[안내] 먼저 COM 포트를 선택하세요.\n")
            return
        btn_sync.config(state="disabled")
        set_status(f"{target_port} SYNC 점검 중...", WARN_C)
        append_log(log1, f"[SYNC 점검] {target_port} 연결 시도 중...\n")

        def worker() -> None:
            try:
                ok, msg = check_espsdr_sync(target_port)
                append_log(log1, f"[SYNC 점검] {msg}\n")
                set_status(f"{target_port} ESP-SDR 정상" if ok else f"{target_port} 응답 없음", OK_C if ok else WARN_C)
            finally:
                root.after(0, lambda: btn_sync.config(state="normal"))

        threading.Thread(target=worker, daemon=True).start()

    def launch_spectrum_viewer() -> None:
        viewer_py = Path(__file__).with_name("wifi_ble_simulator.py")
        if not viewer_py.exists():
            messagebox.showinfo("안내", "같은 폴더에 wifi_ble_simulator.py가 있어야 바로 실행할 수 있습니다.")
            return
        cmd = [sys.executable, str(viewer_py), "--port", port_var.get().strip(), "--freq", viewer_freq_var.get().strip() or "2420"]
        append_log(log1, f"[뷰어 실행] {' '.join(cmd)}\n")
        subprocess.Popen(cmd)

    btn_refresh = ttk.Button(top1, text="포트 새로고침 (F5)", command=refresh_ports)
    btn_refresh.grid(row=0, column=2, padx=4)
    btn_sync = ttk.Button(top1, text="ESP-SDR SYNC 확인", command=test_sync)
    btn_sync.grid(row=0, column=3, padx=4)
    ttk.Button(top1, text="Wi-Fi/BLE 뷰어 실행", style="Accent.TButton", command=launch_spectrum_viewer).grid(row=0, column=6, padx=(10, 0))

    # ── TAB 2: 5~12주차 C 파라미터 수정 & 빌드 ──
    tab2 = ttk.Frame(nb, padding=12)
    nb.add(tab2, text="2. C 파라미터 수정 · 빌드")

    file_row = ttk.Frame(tab2)
    file_row.pack(fill="x", pady=(0, 8))
    file_var = tk.StringVar()
    ttk.Label(file_row, text="대상 C 파일:").pack(side="left")
    ttk.Entry(file_row, textvariable=file_var, width=58).pack(side="left", padx=8, fill="x", expand=True)

    param_entries: Dict[str, tk.StringVar] = {}
    param_frame = ttk.LabelFrame(tab2, text="검출된 실습 파라미터 (저장 시 원본 .bak 자동 백업)", padding=10)
    param_frame.pack(fill="both", expand=True, pady=6)

    def load_c_file() -> None:
        p = filedialog.askopenfilename(filetypes=[("C Source", "*.c"), ("All files", "*.*")])
        if not p:
            return
        file_var.set(p)
        for w in param_frame.winfo_children():
            w.destroy()
        param_entries.clear()
        found = parse_c_parameters(Path(p))
        if not found:
            ttk.Label(param_frame, text="수정 가능한 교재 파라미터(#define / const)를 찾지 못했습니다.", style="Muted.TLabel").pack(pady=20)
            return
        for r_idx, (k, v) in enumerate(found.items()):
            desc, _, hint = PARAM_SPECS[k]
            ttk.Label(param_frame, text=f"{k}").grid(row=r_idx, column=0, sticky="w", pady=4, padx=(0, 8))
            ttk.Label(param_frame, text=desc, style="Muted.TLabel").grid(row=r_idx, column=1, sticky="w", padx=(0, 8))
            sv = tk.StringVar(value=v)
            param_entries[k] = sv
            ttk.Entry(param_frame, textvariable=sv, width=16).grid(row=r_idx, column=2, padx=6, pady=4)
            ttk.Label(param_frame, text=hint, style="Muted.TLabel").grid(row=r_idx, column=3, sticky="w")

    def save_c_patches() -> None:
        if not file_var.get():
            return
        updates = {k: sv.get() for k, sv in param_entries.items()}
        bak, changes = patch_c_parameters(Path(file_var.get()), updates, make_backup=True)
        set_status(f"C 파라미터 {len(changes)}건 저장됨", OK_C)
        messagebox.showinfo("저장 완료", f"변경 {len(changes)}건 적용\n백업 파일: {bak.name}")

    def do_restore() -> None:
        if file_var.get() and restore_c_backup(Path(file_var.get())):
            set_status("원본(.bak) 복원 완료", OK_C)
            messagebox.showinfo("복원 완료", "원본(.bak)으로 복원했습니다.")
        else:
            messagebox.showwarning("복원 실패", "백업 파일(.bak)이 없습니다.")

    ttk.Button(file_row, text="C 파일 열기", command=load_c_file).pack(side="left")

    act_row2 = ttk.Frame(tab2)
    act_row2.pack(fill="x", pady=(6, 0))
    ttk.Button(act_row2, text="수정 저장 (Ctrl+S)", style="Accent.TButton", command=save_c_patches).pack(side="right", padx=(6, 0))
    ttk.Button(act_row2, text="원본(.bak) 복원", command=do_restore).pack(side="right")

    # ── TAB 3: .bin 펌웨어 플래싱 ──
    tab3 = ttk.Frame(nb, padding=12)
    nb.add(tab3, text="3. .bin 원클릭 플래싱")

    cfg3 = ttk.LabelFrame(tab3, text="플래싱 설정 (esptool)", padding=10)
    cfg3.pack(fill="x", pady=(0, 8))

    target_var = tk.StringVar(value="esp32s31")
    offset_var = tk.StringVar(value="0x10000")
    baud_var = tk.StringVar(value="921600")
    bin_var = tk.StringVar()

    ttk.Label(cfg3, text="칩셋:").grid(row=0, column=0, sticky="w")
    ttk.Combobox(cfg3, textvariable=target_var, values=list(SUPPORTED_TARGETS), width=12).grid(row=0, column=1, padx=6, sticky="w")
    ttk.Label(cfg3, text="오프셋:").grid(row=0, column=2, sticky="w", padx=(10, 0))
    ttk.Combobox(cfg3, textvariable=offset_var, values=["0x10000", "0x0"], width=10).grid(row=0, column=3, padx=6, sticky="w")
    ttk.Label(cfg3, text="보드레이트:").grid(row=0, column=4, sticky="w", padx=(10, 0))
    ttk.Combobox(cfg3, textvariable=baud_var, values=["921600", "460800", "115200"], width=10).grid(row=0, column=5, padx=6, sticky="w")

    ttk.Label(cfg3, text=".bin 파일:").grid(row=1, column=0, sticky="w", pady=(8, 0))
    ttk.Entry(cfg3, textvariable=bin_var, width=56).grid(row=1, column=1, columnspan=4, padx=6, pady=(8, 0), sticky="ew")

    def browse_bin() -> None:
        p = filedialog.askopenfilename(filetypes=[("Firmware Binary", "*.bin"), ("All files", "*.*")])
        if p:
            bin_var.set(p)

    ttk.Button(cfg3, text="파일 선택", command=browse_bin).grid(row=1, column=5, pady=(8, 0), sticky="e")

    log3 = scrolledtext.ScrolledText(
        tab3, height=18, bg="#0F172A", fg=TEXT, insertbackground=ACCENT,
        font=("Consolas", 9), relief="flat", bd=6,
    )
    log3.pack(fill="both", expand=True, pady=(0, 8))

    def run_bin_flash() -> None:
        if not bin_var.get():
            append_log(log3, "[안내] 먼저 .bin 펌웨어 파일을 선택하세요.\n")
            return
        target_port = port_var.get().strip()
        if not target_port:
            append_log(log3, "[안내] 1번 탭에서 COM 포트를 먼저 선택하세요.\n")
            return
        btn_flash.config(state="disabled")
        set_status(f"{target_port} 플래싱 진행 중...", WARN_C)
        cmd = build_esptool_flash_command(Path(bin_var.get()), target_port, offset=offset_var.get().strip(), baud=int(baud_var.get()))
        append_log(log3, f"[플래싱 시작] {' '.join(cmd)}\n")

        def worker() -> None:
            try:
                rc, out = run_command(cmd)
                append_log(log3, f"[esptool 종료코드 {rc}]\n{out}\n")
                set_status("플래싱 완료!" if rc == 0 else f"플래싱 오류 ({rc})", OK_C if rc == 0 else WARN_C)
            finally:
                root.after(0, lambda: btn_flash.config(state="normal"))

        threading.Thread(target=worker, daemon=True).start()

    btn_flash = ttk.Button(tab3, text="원클릭 .bin 플래싱 실행", style="Accent.TButton", command=run_bin_flash)
    btn_flash.pack(anchor="e")

    # 단축키 바인딩
    root.bind("<F5>", lambda _e: refresh_ports())
    root.bind("<Control-s>", lambda _e: save_c_patches())

    root.after(200, refresh_ports)
    root.mainloop()
    return 0


def run_self_test() -> int:
    import tempfile

    sample_c = (
        "#include <stdio.h>\n"
        "#define SPS 8\n"
        "#define TX_AMPLITUDE 180.0f\n"
        "static const float SIM_CFO_HZ = 3500.0f;\n"
        "static const float SIM_SNR_DB = 12.0f;\n"
    )
    with tempfile.TemporaryDirectory() as tmp:
        c_file = Path(tmp) / "test_lab.c"
        c_file.write_text(sample_c, encoding="utf-8")

        parsed = parse_c_parameters(c_file)
        assert parsed["SPS"] == "8" and parsed["SIM_CFO_HZ"] == "3500.0f"

        bak, changes = patch_c_parameters(
            c_file, {"SPS": "16", "SIM_CFO_HZ": "-12000.0f", "TX_AMPLITUDE": "600.0f"}
        )
        assert bak.exists() and len(changes) == 3

        reparsed = parse_c_parameters(c_file)
        assert reparsed["SPS"] == "16" and reparsed["SIM_CFO_HZ"] == "-12000.0f"

        assert restore_c_backup(c_file)
        assert parse_c_parameters(c_file)["SPS"] == "8"

        cmds = build_idf_command(Path(tmp), "COM5", target="esp32s31", set_target=True, flash=True)
        assert cmds[0] == ["idf.py", "-C", tmp, "--preview", "set-target", "esp32s31"]
        assert cmds[1] == ["idf.py", "-C", tmp, "-p", "COM5", "build", "flash"]

        flash_cmd = build_esptool_flash_command(Path(tmp) / "merged.bin", "COM5", offset="0x0")
        assert "0x0" in flash_cmd and "write_flash" in flash_cmd

    print("SELF-TEST PASS: dark-theme DSP toolkit C-patch/restore, idf.py & esptool builders OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="ESP32-S31/S3 DSP 실습 펌웨어 수정 · 플래싱 통합 툴킷")
    parser.add_argument("--gui", action="store_true", help="다크 테마 GUI 실행")
    parser.add_argument("--list-ports", action="store_true", help="연결된 COM 포트 목록 출력")
    parser.add_argument("--sync", metavar="PORT", help="지정 포트에 ESP-SDR SYNC/INFO 점검")
    parser.add_argument("--patch", metavar="C_FILE", help="수정할 실습 C 파일 경로")
    parser.add_argument("--set", action="append", default=[], help="KEY=VALUE 형식으로 파라미터 수정")
    parser.add_argument("--restore", metavar="C_FILE", help=".bak 원본 파일로 복원")
    parser.add_argument("--flash-bin", nargs=2, metavar=("PORT", "BIN_FILE"), help="esptool로 .bin 플래싱")
    parser.add_argument("--offset", default="0x10000", help="플래싱 오프셋 (기본: 0x10000, 통합 이미지: 0x0)")
    parser.add_argument("--dry-run", action="store_true", help="실제 실행 대신 명령어만 출력")
    parser.add_argument("--self-test", action="store_true", help="내장 기능 자동 검증 실행")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()
    if args.list_ports:
        ports = detect_serial_ports()
        print(f"Found {len(ports)} serial port(s):")
        for p in ports:
            print(f"  {p['device']} | {p['description']} | ESP={p['likely_esp']}")
        return 0
    if args.sync:
        ok, msg = check_espsdr_sync(args.sync)
        print(msg)
        return 0 if ok else 1
    if args.restore:
        ok = restore_c_backup(Path(args.restore))
        print("복원 완료" if ok else "백업 파일(.bak) 없음")
        return 0 if ok else 1
    if args.patch:
        updates: Dict[str, str] = {}
        for item in args.set:
            if "=" not in item:
                raise ValueError(f"--set 형식 오류: {item} (KEY=VALUE 필요)")
            k, v = item.split("=", 1)
            updates[k.strip()] = v.strip()
        if not updates:
            print(parse_c_parameters(Path(args.patch)))
            return 0
        bak, changes = patch_c_parameters(Path(args.patch), updates)
        print(f"백업: {bak}\n변경: {changes}")
        return 0
    if args.flash_bin:
        port, bin_f = args.flash_bin
        cmd = build_esptool_flash_command(Path(bin_f), port, offset=args.offset)
        rc, out = run_command(cmd, dry_run=args.dry_run)
        print(out)
        return rc

    return launch_gui()


if __name__ == "__main__":
    sys.exit(main())