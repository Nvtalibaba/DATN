"""Tool Ghep Ky Tu & Xuat Quy Dao Excel (Da nguon thu muc: 0_full kí tự, 1_Excel_..., 2_Excel_...).

Ho tro nhap dup mo ngay giao dien (Mo_Tool_Ghep_Chu.cmd / Mo_Tool_Ghep_Chu.pyw)
va goi CLI (--text, --folder, --out) de tich hop vao DK_robot realtime.py.
"""

from __future__ import annotations

import argparse
import ctypes
import os
import sys
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Any, Dict, List, Optional

import numpy as np

sys.dont_write_bytecode = True

CODE_DIR = Path(__file__).resolve().parent
TOOL_PACKAGE_DIR = CODE_DIR.parent
TOOL_ROOT_DIR = TOOL_PACKAGE_DIR.parent
DEFAULT_OUT_DIR = TOOL_ROOT_DIR / "quỹ đạo sau khi ghép"

if str(CODE_DIR) not in sys.path:
    sys.path.insert(0, str(CODE_DIR))

import excel_glyph_stitcher as gs  # noqa: E402
import full_char_library as fcl  # noqa: E402


_CHAR_PALETTE = (
    "#1d4ed8",  # Blue
    "#0f766e",  # Teal
    "#b45309",  # Amber dark
    "#7c2d12",  # Rust
    "#047857",  # Emerald
    "#4338ca",  # Indigo
    "#be123c",  # Rose
    "#0369a1",  # Sky dark
)

_SIZE_MODE_LABELS = {
    "Chuẩn theo bề rộng chữ (mm)": "target_width",
    "Giữ tỷ lệ % gốc file nguồn": "scale_percent",
}

_ALIGN_LABELS = {
    "Căn đáy chữ thẳng hàng (Baseline)": "baseline",
    "Căn giữa theo trục X (Center)": "center",
}

_BUILTIN_Z_LABELS = {
    "Z thay đổi V4 (Viết: -3..0 mm | Nhấc: 15 mm)": fcl.MODE_VAR_Z_NEG3_0,
    "Z cố định (Viết: 0 mm | Nhấc: 16 mm)": fcl.MODE_FIXED_Z0,
    "Tùy chỉnh Z viết / Z nhấc tự do": fcl.MODE_CUSTOM,
}


def _enable_dpi_awareness() -> None:
    if sys.platform != "win32":
        return
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def _resolve_folder_arg(folder_arg: Optional[str], sources: List[gs.FontSourceInfo]) -> gs.FontSourceInfo:
    if not folder_arg:
        return sources[0]
    norm = folder_arg.strip()
    low = norm.lower()
    if low in ("29", "29_chu", "builtin_29", "json", "0_full", "0_full kí tự", "0_full ki tu"):
        for s in sources:
            if s.kind == "json_library":
                return s
    p_cand = Path(norm)
    if not p_cand.is_dir():
        rel_cand = gs.TOOL_ROOT_DIR / norm
        if rel_cand.is_dir():
            p_cand = rel_cand
    if p_cand.is_dir():
        resolved = str(p_cand.resolve()).lower()
        for s in sources:
            if str(s.path.resolve()).lower() == resolved:
                return s
        return gs.scan_folder_glyphs(p_cand)
    for s in sources:
        if low in s.label.lower() or low in s.path.name.lower():
            return s
    raise FileNotFoundError(f"Không tìm thấy thư mục nguồn chữ: {folder_arg}")


def _suggest_output_filename(text: str, source: gs.FontSourceInfo, builtin_mode: str) -> str:
    stem = gs.safe_excel_stem(text)
    if source.kind == "json_library":
        suffix = "_Z0" if builtin_mode == fcl.MODE_FIXED_Z0 else "_29chu"
    elif source.preserve_original:
        suffix = f"_{gs.safe_excel_stem(source.path.name.lower())}"
    else:
        name_low = source.path.name.lower()
        if "z_co_dinh" in name_low or "z0" in name_low or "0_nhac" in name_low:
            suffix = "_Z0"
        elif "video" in name_low or "-3" in name_low:
            suffix = "_Zvideo"
        else:
            suffix = "_ghep"
    return f"{stem}{suffix}.xlsx"


class GlyphStitcherApp:
    """Giao dien Tool Ghep Ky Tu & Xuat Quy Dao Excel cho Robot 6-DOF."""

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Tool Ghép Ký Tự & Xuất Quỹ Đạo Excel 6-DOF (0_full kí tự / Excel nguồn)")
        self.root.geometry("1280x840")
        self.root.minsize(1060, 700)
        self.root.configure(bg="#f8fafc")

        self._configure_styles()
        self.sources: List[gs.FontSourceInfo] = gs.discover_font_sources()
        self.source_map: Dict[str, gs.FontSourceInfo] = {s.label: s for s in self.sources}
        self.current_source: gs.FontSourceInfo = self.sources[0]
        self.last_stitched: Optional[Dict[str, Any]] = None
        self.last_exported_path: Optional[Path] = None
        self._custom_filename = False
        self._canvas = None
        self._fig = None
        self._ax_xy = None
        self._ax_z = None

        self._build_ui()
        self._apply_source(self.current_source, initial=True)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(40, self._init_plot_and_preview)

    def _configure_styles(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(".", font=("Segoe UI", 10), background="#f8fafc", foreground="#0f172a")
        style.configure("TLabelframe", background="#ffffff", bordercolor="#cbd5e1")
        style.configure("TLabelframe.Label", background="#ffffff", foreground="#0f172a", font=("Segoe UI", 10, "bold"))
        style.configure("TFrame", background="#ffffff")
        style.configure("TLabel", background="#ffffff", foreground="#0f172a")
        style.configure("TCheckbutton", background="#ffffff", foreground="#0f172a")
        style.configure("Glyph.TButton", font=("Segoe UI", 10, "bold"), padding=(6, 3))

    def _build_ui(self) -> None:
        outer = tk.Frame(self.root, bg="#f8fafc")
        outer.pack(fill="both", expand=True, padx=10, pady=8)

        # --- Card 1: Chon thu muc bo chu & danh sach ky tu ---
        src_card = ttk.LabelFrame(outer, text="1. Nguồn thư mục bộ chữ & Ký tự khả dụng", padding=8)
        src_card.pack(fill="x", pady=(0, 6))

        row_src = ttk.Frame(src_card)
        row_src.pack(fill="x")
        ttk.Label(row_src, text="Thư mục loại chữ:", font=("Segoe UI", 10, "bold")).pack(side="left")
        self.source_var = tk.StringVar(value=self.current_source.label)
        self.source_cb = ttk.Combobox(
            row_src,
            textvariable=self.source_var,
            values=[s.label for s in self.sources],
            state="readonly",
            width=72,
        )
        self.source_cb.pack(side="left", padx=(8, 6), fill="x", expand=True)
        self.source_cb.bind("<<ComboboxSelected>>", self._on_source_selected)

        ttk.Button(row_src, text="Chọn thư mục chữ bất kỳ...", command=self._browse_folder).pack(side="left", padx=4)
        ttk.Button(row_src, text="Quét lại", command=self._rescan_sources).pack(side="left", padx=(2, 0))

        self.src_detail_var = tk.StringVar(value="")
        ttk.Label(src_card, textvariable=self.src_detail_var, foreground="#0f6b4e", font=("Segoe UI", 9, "bold")).pack(
            fill="x", pady=(5, 4)
        )

        glyph_bar_wrap = ttk.Frame(src_card)
        glyph_bar_wrap.pack(fill="x")
        ttk.Label(glyph_bar_wrap, text="Bấm chữ để ghép nhanh:", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 6))
        self.glyph_btn_frame = ttk.Frame(glyph_bar_wrap)
        self.glyph_btn_frame.pack(side="left", fill="x", expand=True)

        edit_btns = ttk.Frame(glyph_bar_wrap)
        edit_btns.pack(side="right")
        ttk.Button(edit_btns, text="Cách", width=5, command=lambda: self._append_char(" ")).pack(side="left", padx=2)
        ttk.Button(edit_btns, text="Lùi 1", width=5, command=self._backspace_char).pack(side="left", padx=2)
        ttk.Button(edit_btns, text="Xóa hết", width=7, command=self._clear_text).pack(side="left", padx=2)

        # --- Card 2: Chuoi ghep, thong so & nut thao tac ---
        cfg_card = ttk.LabelFrame(outer, text="2. Chuỗi ký tự ghép, kích thước & Chế độ Z nhấc", padding=8)
        cfg_card.pack(fill="x", pady=(0, 6))

        r0 = ttk.Frame(cfg_card)
        r0.pack(fill="x", pady=(0, 6))
        ttk.Label(r0, text="Chuỗi ký tự cần ghép:", font=("Segoe UI", 10, "bold")).pack(side="left")
        default_text = "xin chào" if self.current_source.kind == "json_library" else (
            "xinh" if all(c in self.current_source.char_files for c in "xinh") else "".join(self.current_source.chars[:3])
        )
        self.text_var = tk.StringVar(value=default_text)
        self.text_ent = ttk.Entry(r0, textvariable=self.text_var, width=24, font=("Segoe UI", 11, "bold"))
        self.text_ent.pack(side="left", padx=(8, 12))
        self.text_ent.bind("<Return>", lambda _e: self.preview_stitch())
        self.text_var.trace_add("write", lambda *_: self._on_text_changed())

        ttk.Label(r0, text="Tên file xuất (.xlsx):").pack(side="left")
        self.out_name_var = tk.StringVar(value="")
        self.out_name_ent = ttk.Entry(r0, textvariable=self.out_name_var, width=26)
        self.out_name_ent.pack(side="left", padx=(6, 4))
        self.out_name_ent.bind("<KeyRelease>", lambda _e: setattr(self, "_custom_filename", True))
        ttk.Button(r0, text="Tự đặt tên", command=self._reset_auto_filename).pack(side="left", padx=(2, 10))

        self.btn_preview = tk.Button(
            r0,
            text="Ghép chữ & Xem trước",
            bg="#334155",
            fg="#ffffff",
            activebackground="#1e293b",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            relief="flat",
            padx=12,
            pady=4,
            cursor="hand2",
            command=self.preview_stitch,
        )
        self.btn_preview.pack(side="left", padx=4)

        self.btn_export = tk.Button(
            r0,
            text="Xuất lưu file Excel (.xlsx)",
            bg="#15803d",
            fg="#ffffff",
            activebackground="#166534",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            relief="flat",
            padx=12,
            pady=4,
            cursor="hand2",
            command=self.export_excel,
        )
        self.btn_export.pack(side="left", padx=4)

        self.btn_open_dir = tk.Button(
            r0,
            text="Mở thư mục kết quả",
            bg="#1e3a5f",
            fg="#ffffff",
            activebackground="#172554",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            relief="flat",
            padx=10,
            pady=4,
            cursor="hand2",
            command=self._open_output_dir,
        )
        self.btn_open_dir.pack(side="left", padx=4)

        r1 = ttk.Frame(cfg_card)
        r1.pack(fill="x", pady=(0, 4))

        ttk.Label(r1, text="Kiểu tỷ lệ:").pack(side="left")
        self.size_mode_var = tk.StringVar(value=list(_SIZE_MODE_LABELS.keys())[0])
        self.size_mode_cb = ttk.Combobox(
            r1, textvariable=self.size_mode_var, values=list(_SIZE_MODE_LABELS.keys()), state="readonly", width=26
        )
        self.size_mode_cb.pack(side="left", padx=(4, 10))
        self.size_mode_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_size_mode_changed())

        self.size_val_label = ttk.Label(r1, text="Bề rộng 1 chữ (mm):")
        self.size_val_label.pack(side="left")
        self.width_var = tk.StringVar(value="42")
        self.scale_var = tk.StringVar(value="100")
        self.size_val_ent = ttk.Entry(r1, textvariable=self.width_var, width=7)
        self.size_val_ent.pack(side="left", padx=(4, 10))
        self.size_val_ent.bind("<Return>", lambda _e: self.preview_stitch())

        ttk.Label(r1, text="Khoảng cách chữ (mm):").pack(side="left")
        self.spacing_var = tk.StringVar(value="8.0")
        self.spacing_ent = ttk.Entry(r1, textvariable=self.spacing_var, width=6)
        self.spacing_ent.pack(side="left", padx=(4, 10))
        self.spacing_ent.bind("<Return>", lambda _e: self.preview_stitch())

        ttk.Label(r1, text="Độ cao nhấc Z_lift (mm):").pack(side="left")
        self.z_lift_var = tk.StringVar(value=f"{self.current_source.default_z_lift:g}")
        self.z_lift_ent = ttk.Entry(r1, textvariable=self.z_lift_var, width=6)
        self.z_lift_ent.pack(side="left", padx=(4, 10))
        self.z_lift_ent.bind("<Return>", lambda _e: self.preview_stitch())

        ttk.Label(r1, text="Căn dòng:").pack(side="left")
        self.align_var = tk.StringVar(value=list(_ALIGN_LABELS.keys())[0])
        self.align_cb = ttk.Combobox(
            r1, textvariable=self.align_var, values=list(_ALIGN_LABELS.keys()), state="readonly", width=28
        )
        self.align_cb.pack(side="left", padx=(4, 0))

        # Row 2: Z mode controls for JSON+CSV folder (0_full kí tự)
        self.r2_builtin = ttk.Frame(cfg_card)
        ttk.Label(self.r2_builtin, text="Chế độ Z (29 chữ JSON+CSV):").pack(side="left")
        self.builtin_mode_var = tk.StringVar(value=list(_BUILTIN_Z_LABELS.keys())[0])
        self.builtin_mode_cb = ttk.Combobox(
            self.r2_builtin,
            textvariable=self.builtin_mode_var,
            values=list(_BUILTIN_Z_LABELS.keys()),
            state="readonly",
            width=40,
        )
        self.builtin_mode_cb.pack(side="left", padx=(6, 12))
        self.builtin_mode_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_builtin_mode_changed())

        ttk.Label(self.r2_builtin, text="Z viết min (mm):").pack(side="left")
        self.zw_min_var = tk.StringVar(value="-3.0")
        ttk.Entry(self.r2_builtin, textvariable=self.zw_min_var, width=6).pack(side="left", padx=(4, 10))
        ttk.Label(self.r2_builtin, text="Z viết max (mm):").pack(side="left")
        self.zw_max_var = tk.StringVar(value="0.0")
        ttk.Entry(self.r2_builtin, textvariable=self.zw_max_var, width=6).pack(side="left", padx=(4, 10))

        # --- Status & Output bar ---
        self.status_var = tk.StringVar(value="Đang khởi tạo đồ thị xem trước...")
        tk.Label(
            outer,
            textvariable=self.status_var,
            bg="#eef2ff",
            fg="#0f172a",
            font=("Segoe UI", 10, "bold"),
            anchor="w",
            padx=10,
            pady=5,
        ).pack(fill="x", pady=(0, 4))

        self.out_path_var = tk.StringVar(value=f"Thư mục lưu file ghép: {DEFAULT_OUT_DIR}")
        tk.Label(
            outer,
            textvariable=self.out_path_var,
            bg="#f8fafc",
            fg="#334155",
            font=("Segoe UI", 9),
            anchor="w",
            padx=4,
        ).pack(fill="x", pady=(0, 4))

        # --- Plot Frame ---
        self.plot_frame = tk.Frame(outer, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1)
        self.plot_frame.pack(fill="both", expand=True)

    def _init_plot_and_preview(self) -> None:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        self._fig = Figure(figsize=(12.0, 4.9), dpi=100, layout="constrained")
        self._ax_xy = self._fig.add_subplot(1, 2, 1)
        self._ax_z = self._fig.add_subplot(1, 2, 2)
        self._canvas = FigureCanvasTkAgg(self._fig, master=self.plot_frame)
        self._canvas.get_tk_widget().pack(fill="both", expand=True)
        self.preview_stitch()

    def _rebuild_glyph_buttons(self, chars: List[str]) -> None:
        for child in self.glyph_btn_frame.winfo_children():
            child.destroy()
        tone_labels = {
            "dau_sac": "sắc",
            "dau_huyen": "huyền",
            "dau_hoi": "hỏi",
            "dau_nga": "ngã",
            "dau_nang": "nặng",
        }
        max_cols = 17
        for idx, ch in enumerate(chars[:40]):
            r_idx = idx // max_cols
            c_idx = idx % max_cols
            is_tone = ch in tone_labels
            lbl = tone_labels[ch] if is_tone else ch
            insert_val = f"[{ch}]" if is_tone else ch
            btn = ttk.Button(
                self.glyph_btn_frame,
                text=lbl,
                width=5 if is_tone else 3,
                style="Glyph.TButton",
                command=lambda v=insert_val: self._append_char(v),
            )
            btn.grid(row=r_idx, column=c_idx, padx=2, pady=2)

    def _apply_source(self, src: gs.FontSourceInfo, initial: bool = False) -> None:
        self.current_source = src
        self.source_var.set(src.label)
        if src.preserve_original:
            self.src_detail_var.set(
                f"Nguồn: {src.path} | [CHẾ ĐỘ GIỮ NGUYÊN GỐC] Chỉ chỉnh Độ cao nhấc Z_lift; "
                "giữ nguyên kích thước XY, tọa độ X, Z viết và góc Rx/Ry/Rz gốc!"
            )
        else:
            self.src_detail_var.set(
                f"Nguồn: {src.path} | {len(src.chars)} ký tự: {', '.join(src.chars)} | {src.z_summary}"
            )
        self.z_lift_var.set(f"{src.default_z_lift:g}")
        self._rebuild_glyph_buttons(src.chars)

        if src.preserve_original:
            # Chi cho phep chinh do cao nhac but Z_lift; khoa toan bo thong so khac
            self.size_mode_var.set("Giữ tỷ lệ % gốc file nguồn")
            self.scale_var.set("100")
            self._on_size_mode_changed()
            self.size_mode_cb.configure(state="disabled")
            self.size_val_ent.configure(state="disabled")
            self.spacing_ent.configure(state="disabled")
            self.align_cb.configure(state="disabled")
            self.z_lift_ent.configure(state="normal")
            if self.r2_builtin.winfo_manager():
                self.r2_builtin.pack_forget()
        else:
            self.size_mode_cb.configure(state="readonly")
            self.size_val_ent.configure(state="normal")
            self.spacing_ent.configure(state="normal")
            self.align_cb.configure(state="readonly")
            self.z_lift_ent.configure(state="normal")
            if src.kind == "json_library":
                if not self.r2_builtin.winfo_manager():
                    self.r2_builtin.pack(fill="x", pady=(4, 0))
                self._on_builtin_mode_changed()
            else:
                if self.r2_builtin.winfo_manager():
                    self.r2_builtin.pack_forget()

        if not initial:
            cur_txt = self.text_var.get().strip()
            if src.kind == "folder" and cur_txt:
                _, missing = gs._tokenize_folder_text(cur_txt, src.char_files)
                if missing:
                    if src.preserve_original and all(c in src.char_files for c in "tôi"):
                        fallback = "tôi"
                    elif all(c in src.char_files for c in "xinh"):
                        fallback = "xinh"
                    elif all(c in src.char_files for c in "anh"):
                        fallback = "anh"
                    else:
                        fallback = "".join(c for c in src.chars if not c.startswith("dau_"))[:3]
                    self.text_var.set(fallback)
            elif src.kind == "json_library" and cur_txt in ("xinh", "anh", "tôi"):
                self.text_var.set("xin chào")
            self._custom_filename = False
            self._refresh_filename_suggestion()
            self.preview_stitch()
        else:
            self._refresh_filename_suggestion()

    def _on_source_selected(self, _evt=None) -> None:
        lbl = self.source_var.get()
        src = self.source_map.get(lbl)
        if src is not None:
            self._apply_source(src)

    def _browse_folder(self) -> None:
        chosen = filedialog.askdirectory(
            title="Chọn thư mục chứa bộ chữ (.xlsx / .csv hoặc 0_full kí tự JSON+CSV)",
            initialdir=str(gs.TOOL_ROOT_DIR),
        )
        if not chosen:
            return
        try:
            src = gs.scan_folder_glyphs(Path(chosen))
        except Exception as exc:
            messagebox.showerror("Không đọc được thư mục chữ", str(exc))
            return
        self.source_map[src.label] = src
        vals = list(self.source_cb.cget("values"))
        if src.label not in vals:
            vals.append(src.label)
            self.source_cb.configure(values=vals)
        self._apply_source(src)

    def _rescan_sources(self) -> None:
        cur_key = self.current_source.key
        self.sources = gs.discover_font_sources()
        self.source_map = {s.label: s for s in self.sources}
        self.source_cb.configure(values=[s.label for s in self.sources])
        matched = next((s for s in self.sources if s.key == cur_key), self.sources[0])
        self._apply_source(matched)

    def _on_size_mode_changed(self) -> None:
        mode = _SIZE_MODE_LABELS[self.size_mode_var.get()]
        if mode == "scale_percent":
            self.size_val_label.configure(text="Tỷ lệ scale (%):")
            self.size_val_ent.configure(textvariable=self.scale_var)
        else:
            self.size_val_label.configure(text="Bề rộng 1 chữ (mm):")
            self.size_val_ent.configure(textvariable=self.width_var)

    def _on_builtin_mode_changed(self) -> None:
        m = _BUILTIN_Z_LABELS[self.builtin_mode_var.get()]
        if m == fcl.MODE_FIXED_Z0:
            self.zw_min_var.set("0.0")
            self.zw_max_var.set("0.0")
            self.z_lift_var.set("16.0")
        elif m == fcl.MODE_VAR_Z_NEG3_0:
            self.zw_min_var.set("-3.0")
            self.zw_max_var.set("0.0")
            self.z_lift_var.set("15.0")
        if not self._custom_filename:
            self._refresh_filename_suggestion()

    def _append_char(self, ch: str) -> None:
        self.text_var.set(self.text_var.get() + ch)
        self.text_ent.icursor(tk.END)

    def _backspace_char(self) -> None:
        cur = self.text_var.get()
        if cur:
            self.text_var.set(cur[:-1])

    def _clear_text(self) -> None:
        self.text_var.set("")

    def _on_text_changed(self) -> None:
        if not self._custom_filename:
            self._refresh_filename_suggestion()

    def _reset_auto_filename(self) -> None:
        self._custom_filename = False
        self._refresh_filename_suggestion()

    def _refresh_filename_suggestion(self) -> None:
        txt = self.text_var.get().strip() or "quy_dao_ghep"
        bmode = _BUILTIN_Z_LABELS.get(self.builtin_mode_var.get(), fcl.MODE_VAR_Z_NEG3_0)
        self.out_name_var.set(_suggest_output_filename(txt, self.current_source, bmode))

    def _gather_params(self) -> Dict[str, Any]:
        txt = self.text_var.get().strip()
        if not txt:
            raise ValueError("Hãy nhập ký tự hoặc chuỗi cần ghép.")
        z_lift = float(self.z_lift_var.get())
        if self.current_source.preserve_original:
            return {
                "text": txt,
                "size_mode": "scale_percent",
                "char_width_mm": 42.0,
                "scale_percent": 100.0,
                "spacing_mm": 8.0,
                "z_lift": z_lift,
                "align_mode": "baseline",
                "builtin_mode": fcl.MODE_VAR_Z_NEG3_0,
                "z_write_min": None,
                "z_write_max": None,
            }
        size_mode = _SIZE_MODE_LABELS[self.size_mode_var.get()]
        w_mm = float(self.width_var.get())
        sc_pct = float(self.scale_var.get())
        spacing = float(self.spacing_var.get())
        align_mode = _ALIGN_LABELS[self.align_var.get()]
        bmode = _BUILTIN_Z_LABELS[self.builtin_mode_var.get()]
        zw_min = float(self.zw_min_var.get())
        zw_max = float(self.zw_max_var.get())
        return {
            "text": txt,
            "size_mode": size_mode,
            "char_width_mm": w_mm,
            "scale_percent": sc_pct,
            "spacing_mm": spacing,
            "z_lift": z_lift,
            "align_mode": align_mode,
            "builtin_mode": bmode,
            "z_write_min": zw_min,
            "z_write_max": zw_max,
        }

    def preview_stitch(self) -> Optional[Dict[str, Any]]:
        try:
            p = self._gather_params()
            stitched = gs.stitch_text_from_source(
                p["text"],
                self.current_source,
                size_mode=p["size_mode"],
                char_width_mm=p["char_width_mm"],
                scale_percent=p["scale_percent"],
                spacing_mm=p["spacing_mm"],
                z_lift=p["z_lift"],
                align_mode=p["align_mode"],
                builtin_mode=p["builtin_mode"],
                z_write_min=p["z_write_min"],
                z_write_max=p["z_write_max"],
            )
        except Exception as exc:
            self.status_var.set(f"LỖI GHÉP CHỮ: {exc}")
            return None

        self.last_stitched = stitched
        a4_note = "Trong khổ A4" if stitched["a4_inside"] else "CẢNH BÁO: Rộng > khổ A4 (vẫn hợp lệ IK)"
        self.status_var.set(
            f"GHÉP XONG '{stitched['text']}' ({stitched['char_count']} chữ, {stitched['point_count']} điểm) | "
            f"Rộng Y={stitched['width_mm']:.1f} × Cao X={stitched['height_mm']:.1f} mm | "
            f"Tâm=(X={stitched['x_mid_mm']:.1f}, Y={stitched['y_mid_mm']:.1f}) | "
            f"Z viết=[{stitched['write_z_min']:.2f}, {stitched['write_z_max']:.2f}], Nhấc={stitched['z_lift']:.1f} mm | "
            f"IK 6-DOF (D6=258.6148): PASS (FK err={stitched['fk_max_err_mm']:.2e} mm) · {a4_note}"
        )
        self._redraw_plots(stitched)
        return stitched

    def export_excel(self) -> Optional[Path]:
        stitched = self.preview_stitch()
        if stitched is None:
            messagebox.showerror("Không thể xuất Excel", self.status_var.get())
            return None

        fname = self.out_name_var.get().strip() or _suggest_output_filename(
            stitched["text"],
            self.current_source,
            _BUILTIN_Z_LABELS[self.builtin_mode_var.get()],
        )
        if not fname.lower().endswith(".xlsx"):
            fname += ".xlsx"
        DEFAULT_OUT_DIR.mkdir(parents=True, exist_ok=True)
        out_path = DEFAULT_OUT_DIR / fname
        try:
            saved = gs.export_stitched_xlsx(stitched, out_path)
        except Exception as exc:
            messagebox.showerror("Lỗi xuất file Excel", str(exc))
            return None

        self.last_exported_path = saved
        self.out_path_var.set(f"ĐÃ XUẤT THÀNH CÔNG (Tương thích 100% realtime.py): {saved}")
        self.status_var.set(f"[ĐÃ LƯU {saved.name}] " + self.status_var.get())
        return saved

    def _open_output_dir(self) -> None:
        DEFAULT_OUT_DIR.mkdir(parents=True, exist_ok=True)
        try:
            os.startfile(str(DEFAULT_OUT_DIR))  # type: ignore[attr-defined]
        except Exception as exc:
            messagebox.showinfo("Thư mục kết quả", f"Đường dẫn: {DEFAULT_OUT_DIR}\n({exc})")

    def _redraw_plots(self, stitched: Dict[str, Any]) -> None:
        if self._ax_xy is None or self._ax_z is None or self._canvas is None:
            return
        rows = stitched["rows"]
        xs = np.array([r["X_mm"] for r in rows], dtype=float)
        ys = np.array([r["Y_mm"] for r in rows], dtype=float)
        zs = np.array([r["Z_mm"] for r in rows], dtype=float)
        cids = np.array([int(r["character_index"]) for r in rows], dtype=int)
        evs = [str(r["event"]) for r in rows]
        is_write = np.array([ev.startswith("WRITE") for ev in evs], dtype=bool)
        is_bridge = np.array(["BRIDGE" in ev or "TRANSIT" in ev or "TRAVEL" in ev for ev in evs], dtype=bool)

        ax_xy = self._ax_xy
        ax_xy.clear()

        ax_xy.plot([133.5, -133.5, -133.5, 133.5, 133.5], [310.0, 310.0, 490.0, 490.0, 310.0],
                   color="#cbd5e1", ls="--", lw=1.0, label="Khổ giấy A4 (267×180 mm)")
        ax_xy.axhline(400.0, color="#94a3b8", ls=":", lw=0.9)
        ax_xy.axvline(0.0, color="#94a3b8", ls=":", lw=0.9)

        if np.any(~is_write):
            ax_xy.plot(ys[~is_write], xs[~is_write], ".", color="#94a3b8", markersize=3, alpha=0.6, label="Nhấc / chuyển chữ")
        if np.any(is_bridge):
            b_idx = np.flatnonzero(is_bridge)
            splits = np.where(np.diff(b_idx) > 1)[0] + 1
            for grp in np.split(b_idx, splits):
                if len(grp) >= 2:
                    ax_xy.plot(ys[grp], xs[grp], "--", color="#dc2626", lw=1.1, alpha=0.65)

        unique_cids = sorted(set(cids[is_write].tolist()))
        for cid in unique_cids:
            mask_c = is_write & (cids == cid)
            col = _CHAR_PALETTE[(cid - 1) % len(_CHAR_PALETTE)]
            ch_lbl = rows[int(np.flatnonzero(mask_c)[0])]["character"]
            c_idx = np.flatnonzero(mask_c)
            splits = np.where(np.diff(c_idx) > 1)[0] + 1
            first_seg = True
            for grp in np.split(c_idx, splits):
                lbl = f"'{ch_lbl}'" if first_seg else None
                first_seg = False
                ax_xy.plot(ys[grp], xs[grp], "-o", color=col, markersize=2.2, lw=1.8, label=lbl)

        if np.any(is_write):
            w_idx = np.flatnonzero(is_write)
            ax_xy.plot(ys[w_idx[0]], xs[w_idx[0]], "go", markersize=7, zorder=6, label="Điểm đầu")
            ax_xy.plot(ys[w_idx[-1]], xs[w_idx[-1]], "rs", markersize=6, zorder=6, label="Điểm cuối")

        ax_xy.invert_xaxis()
        ax_xy.set_aspect("equal", adjustable="datalim")
        ax_xy.set_title(f"Mặt phẳng Robot (Y, X) — '{stitched['text']}' (Trái +Y → Phải -Y)")
        ax_xy.set_xlabel("Y_mm (mm)")
        ax_xy.set_ylabel("X_mm (mm)")
        ax_xy.grid(alpha=0.25)
        ax_xy.legend(loc="best", fontsize=8, ncol=2)

        ax_z = self._ax_z
        ax_z.clear()
        idx_pts = np.arange(1, len(zs) + 1)
        lo_w = stitched["write_z_min"]
        hi_w = stitched["write_z_max"]
        if hi_w > lo_w + 1e-4:
            ax_z.axhspan(lo_w, hi_w, color="#3b82f6", alpha=0.12, label=f"Miền viết [{lo_w:g}, {hi_w:g}] mm")
        ax_z.axhline(0.0, color="#0f172a", ls="-", lw=1.0, label="Mặt giấy (Z=0)")
        ax_z.axhline(stitched["z_lift"], color="#dc2626", ls="--", lw=1.0, label=f"Mức nhấc Z_lift ({stitched['z_lift']:g} mm)")
        ax_z.plot(idx_pts, zs, color="#1d4ed8", lw=1.5, label="Z(điểm)")
        ax_z.scatter(idx_pts[is_write], zs[is_write], color="#15803d", s=10, zorder=4, label="Điểm viết")
        ax_z.set_title("Biên dạng độ cao Z theo chuỗi điểm (Viết & Nhấc chuyển chữ)")
        ax_z.set_xlabel("Thứ tự điểm (point_index)")
        ax_z.set_ylabel("Z (mm)")
        ax_z.set_ylim(min(-3.5, lo_w - 0.8), max(stitched["z_lift"] + 2.5, 5.0))
        ax_z.grid(alpha=0.25)
        ax_z.legend(loc="best", fontsize=8)

        self._canvas.draw_idle()

    def close(self) -> None:
        self.root.destroy()


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Tool ghép ký tự & xuất quỹ đạo Excel 6-DOF")
    parser.add_argument("--text", type=str, default=None, help="Chuỗi ký tự cần ghép (CLI mode)")
    parser.add_argument("--folder", type=str, default=None, help="Thư mục nguồn chữ (0_full kí tự, 1_Excel_..., 2_Excel_...)")
    parser.add_argument("--out", type=str, default=None, help="Đường dẫn/tên file .xlsx xuất ra")
    parser.add_argument("--width", type=float, default=42.0, help="Bề rộng chuẩn 1 chữ (mm)")
    parser.add_argument("--scale", type=float, default=None, help="Tỷ lệ scale (%) theo kích thước gốc file")
    parser.add_argument("--spacing", type=float, default=8.0, help="Khoảng cách giữa các chữ (mm)")
    parser.add_argument("--z_lift", type=float, default=None, help="Độ cao nhấc bút Z_lift (mm)")
    parser.add_argument("--align", choices=("baseline", "center"), default="baseline")
    parser.add_argument("--mode", choices=(fcl.MODE_VAR_Z_NEG3_0, fcl.MODE_FIXED_Z0, fcl.MODE_CUSTOM), default=fcl.MODE_VAR_Z_NEG3_0)
    parser.add_argument("--z_write_min", type=float, default=None)
    parser.add_argument("--z_write_max", type=float, default=None)
    args = parser.parse_args(argv)

    if args.text is not None:
        sources = gs.discover_font_sources()
        src = _resolve_folder_arg(args.folder, sources)
        size_mode = "scale_percent" if args.scale is not None else "target_width"
        scale_pct = float(args.scale) if args.scale is not None else 100.0
        stitched = gs.stitch_text_from_source(
            args.text,
            src,
            size_mode=size_mode,
            char_width_mm=args.width,
            scale_percent=scale_pct,
            spacing_mm=args.spacing,
            z_lift=args.z_lift,
            align_mode=args.align,
            builtin_mode=args.mode,
            z_write_min=args.z_write_min,
            z_write_max=args.z_write_max,
        )
        if args.out:
            out_p = Path(args.out)
            if not out_p.is_absolute() and len(out_p.parts) == 1:
                out_p = DEFAULT_OUT_DIR / out_p
        else:
            out_p = DEFAULT_OUT_DIR / _suggest_output_filename(args.text, src, args.mode)
        saved = gs.export_stitched_xlsx(stitched, out_p)
        print(
            f"EXPORTED: {saved} | chars={stitched['char_count']} pts={stitched['point_count']} | "
            f"W={stitched['width_mm']}mm H={stitched['height_mm']}mm | "
            f"WRITE=[{stitched['write_z_min']}, {stitched['write_z_max']}] | LIFT={stitched['z_lift']}mm | "
            f"IK={stitched['ik_status']} FK_ERR={stitched['fk_max_err_mm']:.2e}mm"
        )
        return 0

    _enable_dpi_awareness()
    root = tk.Tk()
    GlyphStitcherApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
