# -*- coding: utf-8 -*-
"""Gói lõi ghép chữ tiếng Việt theo chuẩn QĐ 31/2002/QĐ-BGDĐT (tự chứa 100% trong project).

Dữ liệu tối giản nằm tại `modules/ghep_chu_data/`.
Động học & IK/FK đấu nối trực tiếp với `modules/{dh_nghich, dh_thuan, thong_so_robot}.py`.
Lazy-import để giữ thời gian khởi động `robot_control.py` < 650 ms.
"""
from __future__ import annotations

from pathlib import Path

DATA_DIR = Path(__file__).resolve().parent.parent / "ghep_chu_data"

__all__ = ["DATA_DIR"]
