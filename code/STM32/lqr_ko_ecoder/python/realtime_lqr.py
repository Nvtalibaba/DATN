# -*- coding: utf-8 -*-
"""Điểm vào khởi chạy nhanh Giao diện Deep-LQR V6 Không Encoder (`03_KET_QUA_CHOT_V6`)."""

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

import realtime as _rt  # noqa: E402

App = _rt.App
Link = _rt.Link
main = _rt.main
CMD_LQR_CONFIG = _rt.CMD_LQR_CONFIG
CMD_LQR_DIAG = _rt.CMD_LQR_DIAG
RESP_LQR_DIAG = _rt.RESP_LQR_DIAG
LQR_COMP_ALL = _rt.LQR_COMP_ALL
LQR_MODE_CHOICES = _rt.LQR_MODE_CHOICES
LQR_GRAPH_EXTRA_MODES = _rt.LQR_GRAPH_EXTRA_MODES
ALL_GRAPH_MODES = _rt.ALL_GRAPH_MODES


def __getattr__(name):
    return getattr(_rt, name)


if __name__ == "__main__":
    main()
