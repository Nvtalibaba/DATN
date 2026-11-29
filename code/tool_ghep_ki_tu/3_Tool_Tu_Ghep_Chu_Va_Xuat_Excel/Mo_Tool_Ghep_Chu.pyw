"""Khoi chay nhanh Giao dien Tool Ghep Ky Tu bang nhap dup (.pyw - khong cua so console)."""

from __future__ import annotations

import sys
from pathlib import Path

sys.dont_write_bytecode = True

ROOT_DIR = Path(__file__).resolve().parent
CODE_DIR = ROOT_DIR / "code_py"
if str(CODE_DIR) not in sys.path:
    sys.path.insert(0, str(CODE_DIR))


def _launch() -> int:
    try:
        import tool_ghep_chu_xuat_excel as app

        return int(app.main([]))
    except Exception as exc:
        try:
            import tkinter as tk
            from tkinter import messagebox

            root = tk.Tk()
            root.withdraw()
            messagebox.showerror("Lỗi khởi động Tool Ghép Ký Tự", str(exc))
            root.destroy()
        except Exception:
            pass
        return 1


if __name__ == "__main__":
    raise SystemExit(_launch())
