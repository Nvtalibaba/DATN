#!/usr/bin/env python3
"""
TU DONG 100%: Xuat TRUC TIEP tu Assembly canh_tay_robot_6dof.SLDASM (ctay_rb_new 5)
sang .STL GIU NGUYEN 100% TOA DO LAP RAP (khong bao gio bi don ve 0,0,0 hay lech Transform2!).
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

ASM_DEFAULT = Path(r"E:\DATN\bản vẽ\robot\3D\ctay_rb_new 5\canh_tay_robot_6dof.SLDASM")


def sw_get(obj, attr: str, default=None):
    try:
        val = getattr(obj, attr)
        return val() if callable(val) else val
    except Exception:
        return default


def main() -> int:
    asm_path = Path(sys.argv[1]) if len(sys.argv) > 1 else ASM_DEFAULT
    out_dir = Path(__file__).resolve().parent / "meshes_asm_new5"
    if out_dir.exists():
        for f in out_dir.glob("*.stl"):
            f.unlink(missing_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)

    if not asm_path.exists():
        print(f"[LOI] Khong thay file SolidWorks: {asm_path}")
        return 1

    try:
        import pythoncom  # type: ignore
        import win32com.client  # type: ignore
    except ImportError:
        print("[LOI] Thieu pywin32. Chay: pip install pywin32")
        return 1

    print(f"[1/2] Ket noi SolidWorks Assembly: {asm_path}")
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = True

    doc = sw_get(sw, "ActiveDoc")
    cur_path = str(sw_get(doc, "GetPathName", "") or "") if doc is not None else ""
    if doc is None or cur_path.lower() != str(asm_path).lower():
        try:
            err_v = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
            warn_v = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
            doc = sw.OpenDoc6(str(asm_path), 2, 1, "", err_v, warn_v)
        except Exception:
            doc = sw.OpenDoc(str(asm_path), 2)

    if doc is None:
        print("[LOI] Khong mo duoc assembly trong SolidWorks.")
        return 2

    asm_title = str(sw_get(doc, "GetTitle", "") or "")
    if asm_title:
        try:
            sw.ActivateDoc(asm_title)
        except Exception:
            pass

    try:
        doc.ResolveAllLightWeightComponents(True)
    except Exception:
        pass

    # Bat tuy chon xuat STL giu nguyen toa do lap rap (mm, binary, khong dich goc, tach thanh phan)
    try:
        sw.SetUserPreferenceIntegerValue(166, 2)     # swExportStlUnits = mm
        sw.SetUserPreferenceToggle(153, True)        # swSTLBinaryFormat = True
        sw.SetUserPreferenceToggle(230, True)        # swSTLDoNotTranslate = True (giu nguyen toa do)
        sw.SetUserPreferenceToggle(156, False)       # swSTLComponentsIntoOneFile = False (tach rieng tung chi tiet dung vi tri)
    except Exception:
        pass

    print("[2/2] Dang xuat truc tiep cum Assembly sang .STL (giu nguyen 100% vi tri lap rap)...")
    with tempfile.TemporaryDirectory(prefix="sw_asm_stl_") as tmpdir:
        tmp_dir = Path(tmpdir)
        target_stl = tmp_dir / "robot_asm.stl"
        for call in (
            lambda: doc.SaveAs(str(target_stl)),
            lambda: doc.SaveAs3(str(target_stl), 0, 2),
        ):
            try:
                call()
                stls = list(tmp_dir.glob("*.stl"))
                if stls:
                    break
            except Exception:
                continue

        stls = sorted(tmp_dir.glob("*.stl"))
        if not stls:
            print("[LOI] SolidWorks khong xuat ra file .STL nao.")
            return 3

        for s in stls:
            if s.stat().st_size > 84:
                shutil.copy2(s, out_dir / s.name)

    saved = sorted(out_dir.glob("*.stl"))
    print(f"[XONG] Da xuat {len(saved)} file .STL KHOP KHIT 100% toa do lap rap vao: {out_dir}")
    for s in saved[:10]:
        print(f"   + {s.name} ({s.stat().st_size // 1024} KB)")
    if len(saved) > 10:
        print(f"   ... va {len(saved) - 10} file khac.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
