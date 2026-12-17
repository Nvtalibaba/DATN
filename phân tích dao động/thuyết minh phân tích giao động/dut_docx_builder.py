# -*- coding: utf-8 -*-
"""Thư viện dựng tệp Word (.docx) chuẩn luận văn ĐHBK-ĐHĐN dùng chung cho 3 cuốn thuyết minh.

Chuẩn định dạng đồng nhất theo `00_chuan_thong_so_va_bo_cuc.json`:
- Khổ giấy A4 dọc (210 x 297 mm), lề Trái 3.5 cm, Trên/Dưới/Phải 2.0 cm.
- Phông chữ duy nhất: Times New Roman (#000000) + Cambria Math cho công thức OMML (<m:oMath>).
- Trang bìa chuẩn ĐHBK-ĐHĐN (viền khung chỉ trang 1 qua pgBorders display="firstPage", ẩn số trang bìa).
- Mục lục tự động (Word TOC field + cached clickable hyperlinks + updateFields=true) và Danh mục Hình/Bảng.
- Heading 1 (CHƯƠNG X: 14pt Bold UPPERCASE), Heading 2 (X.Y.: 13pt Bold), Heading 3 (X.Y.Z.: 13pt Bold Italic).
- Body 13pt Justify, thụt đầu dòng 0.8 cm, giãn dòng 1.2, space_after=3pt.
- Bảng Zebra Striping (theme "navy" #1E3A5F hoặc "light" #F1F5F9), caption "Bảng C.n:" phía trên 11pt Italic căn giữa.
- Hình ảnh 300 DPI tự động co khít chiều rộng 14.5 cm (giữ tỉ lệ & chống tràn chiều cao), caption "Hình C.n:" phía dưới 11pt Italic căn giữa.
- Hộp cảnh báo Alert Box (NOTE / IMPORTANT / WARNING / SUCCESS).
- Công thức đánh số (C.n) trong bảng 2 cột không viền (cột trái OMML <m:oMath> căn giữa, cột phải (C.n) căn phải).
- Chân trang "Trang X" căn giữa (11pt Times New Roman, different_first_page=True).
- Trình biên dịch Markdown -> DOCX trực tiếp (`compile_markdown_to_docx`).
"""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any, Iterable, Sequence

from docx import Document
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT, WD_TAB_LEADER
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.shared import Cm, Pt, RGBColor

try:
    from PIL import Image as _PILImage
except ImportError:  # pragma: no cover
    _PILImage = None

# =============================================================================
# Hằng số chuẩn ĐHBK-ĐHĐN
# =============================================================================
FONT_TEXT = "Times New Roman"
FONT_MATH = "Cambria Math"
COLOR_BLACK = RGBColor(0x00, 0x00, 0x00)
CONTENT_WIDTH_CM = 15.5  # 21.0 - 3.5 (left) - 2.0 (right)
DEFAULT_FIG_WIDTH_CM = 14.5
DEFAULT_FIG_MAX_HEIGHT_CM = 18.5

M_NS = "http://schemas.openxmlformats.org/officeDocument/2006/math"
W_NS = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"

TABLE_THEMES = {
    "light": {
        "header_fill": "F1F5F9",
        "header_text": RGBColor(0x00, 0x00, 0x00),
        "zebra_even": "FFFFFF",
        "zebra_odd": "F8FAFC",
        "border": "CBD5E1",
        "header_bottom_border": "64748B",
    },
    "navy": {
        "header_fill": "1E3A5F",
        "header_text": RGBColor(0xFF, 0xFF, 0xFF),
        "zebra_even": "FFFFFF",
        "zebra_odd": "F8FAFC",
        "border": "CBD5E1",
        "header_bottom_border": "1E3A5F",
    },
}

ALERT_STYLES = {
    "NOTE": {
        "label": "GHI CHÚ (NOTE)",
        "fill": "EFF6FF",
        "accent": "1D4ED8",
        "border": "BFDBFE",
        "title_rgb": RGBColor(0x1E, 0x3A, 0x8A),
    },
    "IMPORTANT": {
        "label": "QUAN TRỌNG (IMPORTANT)",
        "fill": "FFFBEB",
        "accent": "B45309",
        "border": "FDE68A",
        "title_rgb": RGBColor(0x92, 0x40, 0x0E),
    },
    "WARNING": {
        "label": "CẢNH BÁO KỸ THUẬT (WARNING)",
        "fill": "FEF2F2",
        "accent": "B91C1C",
        "border": "FECACA",
        "title_rgb": RGBColor(0x99, 0x1B, 0x1B),
    },
    "SUCCESS": {
        "label": "KẾT LUẬN ĐẠT CHUẨN (VERIFIED)",
        "fill": "F0FDF4",
        "accent": "15803D",
        "border": "BBF7D0",
        "title_rgb": RGBColor(0x16, 0x65, 0x34),
    },
}

# Bảng ánh xạ ký hiệu LaTeX -> Unicode toán học chuẩn
_LATEX_SYMBOLS = {
    "alpha": "α", "beta": "β", "gamma": "γ", "delta": "δ", "epsilon": "ε",
    "varepsilon": "ε", "zeta": "ζ", "eta": "η", "theta": "θ", "vartheta": "ϑ",
    "iota": "ι", "kappa": "κ", "lambda": "λ", "mu": "μ", "nu": "ν",
    "xi": "ξ", "pi": "π", "rho": "ρ", "sigma": "σ", "tau": "τ",
    "upsilon": "υ", "phi": "ϕ", "varphi": "φ", "chi": "χ", "psi": "ψ", "omega": "ω",
    "Gamma": "Γ", "Delta": "Δ", "Theta": "Θ", "Lambda": "Λ", "Xi": "Ξ",
    "Pi": "Π", "Sigma": "Σ", "Upsilon": "Υ", "Phi": "Φ", "Psi": "Ψ", "Omega": "Ω",
    "partial": "∂", "nabla": "∇", "infty": "∞", "pm": "±", "mp": "∓",
    "times": "×", "cdot": "·", "div": "÷", "circ": "°", "deg": "°",
    "le": "≤", "leq": "≤", "ge": "≥", "geq": "≥", "neq": "≠", "ne": "≠",
    "approx": "≈", "equiv": "≡", "sim": "∼", "simeq": "≃", "propto": "∝",
    "ll": "≪", "gg": "≫", "in": "∈", "notin": "∉", "subset": "⊂", "subseteq": "⊆",
    "forall": "∀", "exists": "∃", "to": "→", "rightarrow": "→", "leftarrow": "←",
    "leftrightarrow": "↔", "Rightarrow": "⇒", "Leftarrow": "⇐", "Leftrightarrow": "⇔",
    "mapsto": "↦", "dots": "…", "ldots": "…", "cdots": "⋯", "vdots": "⋮", "ddots": "⋱",
    "quad": "  ", "qquad": "    ", ",": " ", ";": " ", " ": " ", "!": "",
    "sum": "∑", "prod": "∏", "int": "∫", "oint": "∮",
    "Vert": "‖", "|": "‖", "mid": "|", "{": "{", "}": "}", "%": "%", "_": "_", "&": "&",
    "mathbb{R}": "ℝ", "mathbb{Z}": "ℤ", "mathbb{N}": "ℕ",
}

_MATH_FUNCS = {
    "sin", "cos", "tan", "cot", "sec", "csc", "arcsin", "arccos", "arctan", "atan2",
    "sinh", "cosh", "tanh", "exp", "ln", "log", "det", "dim", "ker", "min", "max",
    "arg", "sup", "inf", "lim", "diag", "sgn", "sign", "tr", "rank",
}

_ACCENT_CHARS = {
    "dot": "\u0307",
    "ddot": "\u0308",
    "dddot": "\u20DB",
    "hat": "\u0302",
    "bar": "\u0304",
    "overline": "\u0305",
    "tilde": "\u0303",
    "vec": "\u20D7",
}

_ACCENT_OMML = {
    "dot": "˙",
    "ddot": "¨",
    "hat": "^",
    "bar": "¯",
    "overline": "¯",
    "tilde": "~",
    "vec": "→",
}


# =============================================================================
# Tiện ích XML cơ bản cho python-docx
# =============================================================================
def _set_run_font(run, name: str = FONT_TEXT, size_pt: float | None = None,
                  bold: bool | None = None, italic: bool | None = None,
                  color: RGBColor | None = COLOR_BLACK) -> None:
    run.font.name = name
    rPr = run._r.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts")
        rPr.insert(0, rFonts)
    rFonts.set(qn("w:ascii"), name)
    rFonts.set(qn("w:hAnsi"), name)
    rFonts.set(qn("w:eastAsia"), name)
    rFonts.set(qn("w:cs"), name)
    if size_pt is not None:
        run.font.size = Pt(size_pt)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = color


def _set_style_font(style, name: str = FONT_TEXT, size_pt: float | None = None,
                    bold: bool | None = None, italic: bool | None = None,
                    color: RGBColor | None = COLOR_BLACK) -> None:
    style.font.name = name
    rPr = style._element.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts")
        rPr.insert(0, rFonts)
    rFonts.set(qn("w:ascii"), name)
    rFonts.set(qn("w:hAnsi"), name)
    rFonts.set(qn("w:eastAsia"), name)
    rFonts.set(qn("w:cs"), name)
    if size_pt is not None:
        style.font.size = Pt(size_pt)
    if bold is not None:
        style.font.bold = bold
    if italic is not None:
        style.font.italic = italic
    if color is not None:
        style.font.color.rgb = color


def _set_cell_shading(cell, fill_hex: str) -> None:
    tcPr = cell._tc.get_or_add_tcPr()
    for old in tcPr.findall(qn("w:shd")):
        tcPr.remove(old)
    shd = parse_xml(f'<w:shd {nsdecls("w")} w:val="clear" w:color="auto" w:fill="{fill_hex}"/>')
    tcPr.append(shd)


def _set_cell_margins(cell, top: int = 80, bottom: int = 80, left: int = 120, right: int = 120) -> None:
    tcPr = cell._tc.get_or_add_tcPr()
    for old in tcPr.findall(qn("w:tcMar")):
        tcPr.remove(old)
    tcMar = parse_xml(
        f'<w:tcMar {nsdecls("w")}>'
        f'<w:top w:w="{top}" w:type="dxa"/>'
        f'<w:bottom w:w="{bottom}" w:type="dxa"/>'
        f'<w:left w:w="{left}" w:type="dxa"/>'
        f'<w:right w:w="{right}" w:type="dxa"/>'
        f'</w:tcMar>'
    )
    tcPr.append(tcMar)


def _set_cell_width_cm(cell, width_cm: float) -> None:
    dxa = int(round(width_cm * 566.929))
    tcPr = cell._tc.get_or_add_tcPr()
    for old in tcPr.findall(qn("w:tcW")):
        tcPr.remove(old)
    tcW = parse_xml(f'<w:tcW {nsdecls("w")} w:w="{dxa}" w:type="dxa"/>')
    tcPr.append(tcW)


def _set_table_borders(table, color: str = "CBD5E1", sz: int = 4, none: bool = False) -> None:
    tblPr = table._tbl.tblPr
    for old in tblPr.findall(qn("w:tblBorders")):
        tblPr.remove(old)
    if none:
        xml = (
            f'<w:tblBorders {nsdecls("w")}>'
            '<w:top w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '<w:left w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '<w:bottom w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '<w:right w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '<w:insideH w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '<w:insideV w:val="none" w:sz="0" w:space="0" w:color="auto"/>'
            '</w:tblBorders>'
        )
    else:
        xml = (
            f'<w:tblBorders {nsdecls("w")}>'
            f'<w:top w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            f'<w:left w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            f'<w:bottom w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            f'<w:right w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            f'<w:insideH w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            f'<w:insideV w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
            '</w:tblBorders>'
        )
    tblPr.append(parse_xml(xml))


def _set_table_fixed_layout(table, widths_cm: Sequence[float]) -> None:
    tblPr = table._tbl.tblPr
    total_dxa = int(round(sum(widths_cm) * 566.929))
    for old in tblPr.findall(qn("w:tblW")):
        tblPr.remove(old)
    tblPr.append(parse_xml(f'<w:tblW {nsdecls("w")} w:w="{total_dxa}" w:type="dxa"/>'))
    for old in tblPr.findall(qn("w:tblLayout")):
        tblPr.remove(old)
    tblPr.append(parse_xml(f'<w:tblLayout {nsdecls("w")} w:type="fixed"/>'))
    tblGrid = table._tbl.tblGrid
    if tblGrid is not None:
        for old in list(tblGrid):
            tblGrid.remove(old)
        for w_cm in widths_cm:
            gc = OxmlElement("w:gridCol")
            gc.set(qn("w:w"), str(int(round(w_cm * 566.929))))
            tblGrid.append(gc)


def _set_row_cant_split(row) -> None:
    trPr = row._tr.get_or_add_trPr()
    if trPr.find(qn("w:cantSplit")) is None:
        trPr.append(OxmlElement("w:cantSplit"))


def _set_row_header(row) -> None:
    trPr = row._tr.get_or_add_trPr()
    if trPr.find(qn("w:tblHeader")) is None:
        trPr.append(OxmlElement("w:tblHeader"))


def _add_bookmark_to_paragraph(paragraph, bookmark_id: int, bookmark_name: str) -> None:
    p = paragraph._p
    bm_start = OxmlElement("w:bookmarkStart")
    bm_start.set(qn("w:id"), str(bookmark_id))
    bm_start.set(qn("w:name"), bookmark_name)
    bm_end = OxmlElement("w:bookmarkEnd")
    bm_end.set(qn("w:id"), str(bookmark_id))
    pPr = p.find(qn("w:pPr"))
    insert_idx = 1 if pPr is not None else 0
    p.insert(insert_idx, bm_start)
    p.append(bm_end)


def _enable_update_fields_on_open(doc: Document) -> None:
    settings = doc.settings.element
    if settings.find(qn("w:updateFields")) is None:
        uf = OxmlElement("w:updateFields")
        uf.set(qn("w:val"), "true")
        settings.append(uf)


# =============================================================================
# Bộ chuyển đổi LaTeX -> OMML (<m:oMath>) native của Microsoft Word
# =============================================================================
def _m_el(tag: str, **attrs):
    el = OxmlElement(f"m:{tag}")
    for k, v in attrs.items():
        el.set(qn(f"m:{k}"), str(v))
    return el


def _omml_run(text: str, italic: bool | None = None, bold: bool = False, size_pt: float = 12.0):
    r = _m_el("r")
    if italic is False or bold:
        mrPr = _m_el("rPr")
        if bold and italic:
            sty = _m_el("sty", val="bi")
        elif bold:
            sty = _m_el("sty", val="b")
        else:
            sty = _m_el("sty", val="p")
        mrPr.append(sty)
        r.append(mrPr)
    wrPr = OxmlElement("w:rPr")
    rFonts = OxmlElement("w:rFonts")
    for k in ("ascii", "hAnsi", "eastAsia", "cs"):
        rFonts.set(qn(f"w:{k}"), FONT_MATH)
    wrPr.append(rFonts)
    if bold:
        wrPr.append(OxmlElement("w:b"))
    if italic is True:
        wrPr.append(OxmlElement("w:i"))
    sz_val = str(int(round(size_pt * 2)))
    sz = OxmlElement("w:sz")
    sz.set(qn("w:val"), sz_val)
    szCs = OxmlElement("w:szCs")
    szCs.set(qn("w:val"), sz_val)
    wrPr.append(sz)
    wrPr.append(szCs)
    col = OxmlElement("w:color")
    col.set(qn("w:val"), "000000")
    wrPr.append(col)
    r.append(wrPr)
    mt = _m_el("t")
    mt.set("{http://www.w3.org/XML/1998/namespace}space", "preserve")
    mt.text = text
    r.append(mt)
    return r


class _LatexToOmmlParser:
    """Bộ phân tích đệ quy nhẹ chuyển công thức LaTeX sang Word OMML (<m:oMath>)."""

    def __init__(self, expr: str, size_pt: float = 12.0):
        self.s = expr.strip()
        self.n = len(self.s)
        self.i = 0
        self.size_pt = size_pt

    def _skip_ws(self) -> None:
        while self.i < self.n and self.s[self.i] in " \t\r\n":
            self.i += 1

    def _read_braced(self) -> str:
        self._skip_ws()
        if self.i >= self.n:
            return ""
        if self.s[self.i] != "{":
            # Đọc 1 token đơn (\cmd hoặc 1 ký tự)
            if self.s[self.i] == "\\":
                start = self.i
                self.i += 1
                while self.i < self.n and self.s[self.i].isalpha():
                    self.i += 1
                if self.i == start + 1 and self.i < self.n:
                    self.i += 1
                return self.s[start:self.i]
            ch = self.s[self.i]
            self.i += 1
            return ch
        depth = 0
        start = self.i + 1
        while self.i < self.n:
            c = self.s[self.i]
            if c == "\\" and self.i + 1 < self.n:
                self.i += 2
                continue
            if c == "{":
                depth += 1
            elif c == "}":
                depth -= 1
                if depth == 0:
                    res = self.s[start:self.i]
                    self.i += 1
                    return res
            self.i += 1
        return self.s[start:]

    def _read_optional_bracket(self) -> str | None:
        self._skip_ws()
        if self.i < self.n and self.s[self.i] == "[":
            start = self.i + 1
            depth = 0
            while self.i < self.n:
                c = self.s[self.i]
                if c == "[":
                    depth += 1
                elif c == "]":
                    depth -= 1
                    if depth == 0:
                        res = self.s[start:self.i]
                        self.i += 1
                        return res
                self.i += 1
        return None

    def _parse_subexpr_elements(self, sub: str) -> list:
        return _LatexToOmmlParser(sub, size_pt=self.size_pt).parse_sequence()

    def _read_delim_char(self) -> str:
        self._skip_ws()
        if self.i >= self.n:
            return ""
        if self.s[self.i] == "\\":
            self.i += 1
            start = self.i
            while self.i < self.n and self.s[self.i].isalpha():
                self.i += 1
            if self.i == start and self.i < self.n:
                ch = self.s[self.i]
                self.i += 1
                return "‖" if ch == "|" else ch
            cmd = self.s[start:self.i]
            return _LATEX_SYMBOLS.get(cmd, cmd)
        ch = self.s[self.i]
        self.i += 1
        return "" if ch == "." else ch

    def _parse_until_right(self) -> tuple[list, str]:
        elems: list = []
        depth = 0
        start = self.i
        while self.i < self.n:
            if self.s.startswith("\\left", self.i):
                depth += 1
                self.i += 5
                continue
            if self.s.startswith("\\right", self.i):
                if depth == 0:
                    inner = self.s[start:self.i]
                    self.i += 6
                    close_ch = self._read_delim_char()
                    elems = self._parse_subexpr_elements(inner)
                    return elems, close_ch
                depth -= 1
                self.i += 6
                continue
            self.i += 1
        return self._parse_subexpr_elements(self.s[start:]), ""

    def _parse_matrix(self, env_name: str):
        end_tag = f"\\end{{{env_name}}}"
        pos = self.s.find(end_tag, self.i)
        body = self.s[self.i:pos] if pos != -1 else self.s[self.i:]
        self.i = (pos + len(end_tag)) if pos != -1 else self.n
        raw_rows = [r.strip() for r in re.split(r"\\\\", body) if r.strip()]
        m_el = _m_el("m")
        for r_str in raw_rows:
            mr = _m_el("mr")
            cols = [c.strip() for c in r_str.split("&")]
            for c_str in cols:
                me = _m_el("e")
                for child in self._parse_subexpr_elements(c_str):
                    me.append(child)
                mr.append(me)
            m_el.append(mr)
        delims = {
            "bmatrix": ("[", "]"),
            "pmatrix": ("(", ")"),
            "vmatrix": ("|", "|"),
            "Vmatrix": ("‖", "‖"),
            "Bmatrix": ("{", "}"),
            "cases": ("{", ""),
        }
        if env_name in delims:
            beg, end = delims[env_name]
            d = _m_el("d")
            dPr = _m_el("dPr")
            dPr.append(_m_el("begChr", val=beg))
            dPr.append(_m_el("endChr", val=end))
            d.append(dPr)
            e = _m_el("e")
            e.append(m_el)
            d.append(e)
            return d
        return m_el

    def _parse_atom(self):
        self._skip_ws()
        if self.i >= self.n:
            return None
        ch = self.s[self.i]

        if ch == "{":
            inner = self._read_braced()
            children = self._parse_subexpr_elements(inner)
            if len(children) == 1:
                return children[0]
            return children

        if ch == "\\":
            self.i += 1
            if self.i >= self.n:
                return None
            if not self.s[self.i].isalpha():
                sym = self.s[self.i]
                self.i += 1
                mapped = _LATEX_SYMBOLS.get(sym, sym)
                return _omml_run(mapped, italic=False, size_pt=self.size_pt) if mapped else None
            start = self.i
            while self.i < self.n and self.s[self.i].isalpha():
                self.i += 1
            cmd = self.s[start:self.i]

            if cmd in ("frac", "dfrac", "tfrac"):
                num_s = self._read_braced()
                den_s = self._read_braced()
                f = _m_el("f")
                num = _m_el("num")
                for c in self._parse_subexpr_elements(num_s):
                    num.append(c)
                den = _m_el("den")
                for c in self._parse_subexpr_elements(den_s):
                    den.append(c)
                f.append(num)
                f.append(den)
                return f

            if cmd == "sqrt":
                deg_s = self._read_optional_bracket()
                rad_s = self._read_braced()
                rad = _m_el("rad")
                radPr = _m_el("radPr")
                if not deg_s:
                    radPr.append(_m_el("degHide", val="1"))
                rad.append(radPr)
                deg = _m_el("deg")
                if deg_s:
                    for c in self._parse_subexpr_elements(deg_s):
                        deg.append(c)
                rad.append(deg)
                e = _m_el("e")
                for c in self._parse_subexpr_elements(rad_s):
                    e.append(c)
                rad.append(e)
                return rad

            if cmd in _ACCENT_OMML:
                arg_s = self._read_braced()
                acc = _m_el("acc")
                accPr = _m_el("accPr")
                accPr.append(_m_el("chr", val=_ACCENT_OMML[cmd]))
                acc.append(accPr)
                e = _m_el("e")
                for c in self._parse_subexpr_elements(arg_s):
                    e.append(c)
                acc.append(e)
                return acc

            if cmd in ("text", "mathrm", "operatorname", "textrm", "texttt", "mathsf"):
                arg_s = self._read_braced()
                return _omml_run(arg_s, italic=False, size_pt=self.size_pt)

            if cmd in ("big", "Big", "bigg", "Bigg", "bigl", "bigr", "Bigl", "Bigr"):
                return None

            if cmd == "underbrace":
                arg_s = self._read_braced()
                return self._parse_subexpr_elements(arg_s)

            if cmd in ("mathbf", "boldsymbol", "bm"):
                arg_s = self._read_braced()
                sym_txt = _latex_plain_to_unicode(arg_s)
                return _omml_run(sym_txt, italic=(cmd != "mathbf"), bold=True, size_pt=self.size_pt)

            if cmd == "mathbb":
                arg_s = self._read_braced()
                mapped = _LATEX_SYMBOLS.get(f"mathbb{{{arg_s}}}", arg_s)
                return _omml_run(mapped, italic=False, size_pt=self.size_pt)

            if cmd == "left":
                open_ch = self._read_delim_char()
                inner_elems, close_ch = self._parse_until_right()
                d = _m_el("d")
                dPr = _m_el("dPr")
                dPr.append(_m_el("begChr", val=open_ch))
                dPr.append(_m_el("endChr", val=close_ch))
                d.append(dPr)
                e = _m_el("e")
                for c in inner_elems:
                    e.append(c)
                d.append(e)
                return d

            if cmd == "begin":
                env_name = self._read_braced()
                return self._parse_matrix(env_name)

            if cmd in ("sum", "prod", "int", "oint"):
                op_char = _LATEX_SYMBOLS[cmd]
                sub_s, sup_s = None, None
                while True:
                    self._skip_ws()
                    if self.i < self.n and self.s[self.i] == "_" and sub_s is None:
                        self.i += 1
                        sub_s = self._read_braced()
                    elif self.i < self.n and self.s[self.i] == "^" and sup_s is None:
                        self.i += 1
                        sup_s = self._read_braced()
                    else:
                        break
                nary = _m_el("nary")
                naryPr = _m_el("naryPr")
                naryPr.append(_m_el("chr", val=op_char))
                naryPr.append(_m_el("limLoc", val="undOvr" if cmd in ("sum", "prod") else "subSup"))
                if sub_s is None:
                    naryPr.append(_m_el("subHide", val="1"))
                if sup_s is None:
                    naryPr.append(_m_el("supHide", val="1"))
                nary.append(naryPr)
                sub_el = _m_el("sub")
                if sub_s:
                    for c in self._parse_subexpr_elements(sub_s):
                        sub_el.append(c)
                sup_el = _m_el("sup")
                if sup_s:
                    for c in self._parse_subexpr_elements(sup_s):
                        sup_el.append(c)
                nary.append(sub_el)
                nary.append(sup_el)
                e = _m_el("e")
                # Nạp 1 atom kế tiếp làm thân toán tử n-ary nếu còn
                nxt = self._parse_atom_with_scripts()
                if nxt is not None:
                    if isinstance(nxt, list):
                        for c in nxt:
                            e.append(c)
                    else:
                        e.append(nxt)
                nary.append(e)
                return nary

            if cmd in _MATH_FUNCS:
                return _omml_run(cmd, italic=False, size_pt=self.size_pt)

            if cmd in _LATEX_SYMBOLS:
                txt = _LATEX_SYMBOLS[cmd]
                if not txt:
                    return None
                is_greek_lower = len(txt) == 1 and ("\u03B1" <= txt <= "\u03C9" or txt in "ϑϕφ")
                return _omml_run(txt, italic=is_greek_lower, size_pt=self.size_pt)

            return _omml_run(cmd, italic=False, size_pt=self.size_pt)

        # Ký tự số / toán tử / biến chữ cái
        if ch.isdigit():
            start = self.i
            while self.i < self.n and (self.s[self.i].isdigit() or (self.s[self.i] == "." and self.i + 1 < self.n and self.s[self.i + 1].isdigit())):
                self.i += 1
            return _omml_run(self.s[start:self.i], italic=False, size_pt=self.size_pt)

        if ch in "+-=<>*/()[]|,;:!":
            self.i += 1
            op = "−" if ch == "-" else ch
            pad = f" {op} " if ch in "+-=<>*" else (f"{op} " if ch in ",;" else op)
            return _omml_run(pad, italic=False, size_pt=self.size_pt)

        if ch == "'":
            start = self.i
            while self.i < self.n and self.s[self.i] == "'":
                self.i += 1
            return _omml_run("′" * (self.i - start), italic=False, size_pt=self.size_pt)

        # Biến đơn lẻ chữ cái
        self.i += 1
        return _omml_run(ch, italic=True, size_pt=self.size_pt)

    def _parse_atom_with_scripts(self):
        base = self._parse_atom()
        if base is None:
            return None
        sub_s, sup_s = None, None
        while True:
            self._skip_ws()
            if self.i < self.n and self.s[self.i] == "_" and sub_s is None:
                self.i += 1
                sub_s = self._read_braced()
            elif self.i < self.n and self.s[self.i] == "^" and sup_s is None:
                self.i += 1
                sup_s = self._read_braced()
            else:
                break
        if sub_s is None and sup_s is None:
            return base
        base_list = base if isinstance(base, list) else [base]
        if sub_s is not None and sup_s is not None:
            node = _m_el("sSubSup")
            e = _m_el("e")
            for c in base_list:
                e.append(c)
            sub_el = _m_el("sub")
            for c in self._parse_subexpr_elements(sub_s):
                sub_el.append(c)
            sup_el = _m_el("sup")
            for c in self._parse_subexpr_elements(sup_s):
                sup_el.append(c)
            node.append(e)
            node.append(sub_el)
            node.append(sup_el)
            return node
        if sub_s is not None:
            node = _m_el("sSub")
            e = _m_el("e")
            for c in base_list:
                e.append(c)
            sub_el = _m_el("sub")
            for c in self._parse_subexpr_elements(sub_s):
                sub_el.append(c)
            node.append(e)
            node.append(sub_el)
            return node
        node = _m_el("sSup")
        e = _m_el("e")
        for c in base_list:
            e.append(c)
        sup_el = _m_el("sup")
        for c in self._parse_subexpr_elements(sup_s):
            sup_el.append(c)
        node.append(e)
        node.append(sup_el)
        return node

    def parse_sequence(self) -> list:
        out: list = []
        while self.i < self.n:
            self._skip_ws()
            if self.i >= self.n:
                break
            item = self._parse_atom_with_scripts()
            if item is None:
                break
            if isinstance(item, list):
                out.extend(item)
            else:
                out.append(item)
        return out


def latex_to_omml_para(expr: str, size_pt: float = 12.0):
    """Tạo phần tử XML <m:oMathPara><m:oMath>...</m:oMath></m:oMathPara> từ biểu thức LaTeX."""
    omath_para = _m_el("oMathPara")
    pr = _m_el("oMathParaPr")
    pr.append(_m_el("jc", val="center"))
    omath_para.append(pr)
    omath = _m_el("oMath")
    for el in _LatexToOmmlParser(expr, size_pt=size_pt).parse_sequence():
        omath.append(el)
    omath_para.append(omath)
    return omath_para


def _latex_plain_to_unicode(expr: str) -> str:
    """Chuyển chuỗi LaTeX đơn giản sang Unicode sạch cho văn bản inline."""
    s = expr.strip()
    # \left / \right
    s = re.sub(r"\\(left|right)\s*([()\[\]|.])", lambda m: "" if m.group(2) == "." else m.group(2), s)
    s = re.sub(r"\\(left|right)\\\|", "‖", s)
    # \frac{a}{b} -> (a)/(b) hoặc a/b
    for _ in range(4):
        s_new = re.sub(r"\\d?t?frac\{([^{}]+)\}\{([^{}]+)\}", r"(\1)/(\2)", s)
        if s_new == s:
            break
        s = s_new
    # \sqrt{x} -> √(x)
    s = re.sub(r"\\sqrt\{([^{}]+)\}", r"√(\1)", s)
    # Accents: \dot{q}, \ddot{q}, \hat{x}, \bar{x}, \tilde{x}, \vec{x}
    for cmd, comb in _ACCENT_CHARS.items():
        s = re.sub(rf"\\{cmd}\{{([^{{}}]+)\}}", lambda m, c=comb: m.group(1) + c, s)
        s = re.sub(rf"\\{cmd}\s+([A-Za-z])", lambda m, c=comb: m.group(1) + c, s)
    # \text{...}, \mathrm{...}, \mathbf{...}, \boldsymbol{...}
    for _ in range(3):
        s_new = re.sub(r"\\(?:text|mathrm|textrm|mathbf|boldsymbol|bm|operatorname)\{([^{}]*)\}", r"\1", s)
        if s_new == s:
            break
        s = s_new
    s = re.sub(r"\\mathbb\{([A-Z])\}", lambda m: _LATEX_SYMBOLS.get(f"mathbb{{{m.group(1)}}}", m.group(1)), s)
    # Functions
    for fn in sorted(_MATH_FUNCS, key=len, reverse=True):
        s = re.sub(rf"\\{fn}\b", fn, s)
    # Symbols
    def _repl_sym(m):
        cmd = m.group(1)
        return _LATEX_SYMBOLS.get(cmd, cmd)
    s = re.sub(r"\\([A-Za-z]+|[,;!|{}%_& ])", _repl_sym, s)
    s = s.replace("{", "").replace("}", "")
    return s


def _append_math_inline_runs(paragraph, math_expr: str, size_pt: float, base_bold: bool,
                             color: RGBColor = COLOR_BLACK) -> None:
    """Chèn công thức inline $...$ với chỉ số trên/dưới Word native (superscript/subscript)."""
    clean = _latex_plain_to_unicode(math_expr)
    # Tách theo _(...) hoặc ^(...) hoặc _x / ^x
    token_re = re.compile(r"([_^])(?:\(([^()]+)\)|([A-Za-z0-9α-ωΑ-Ω±−\-+]+))")
    pos = 0
    for m in token_re.finditer(clean):
        if m.start() > pos:
            r = paragraph.add_run(clean[pos:m.start()])
            _set_run_font(r, FONT_TEXT, size_pt=size_pt, bold=base_bold, italic=False, color=color)
        script_kind = m.group(1)
        script_txt = m.group(2) if m.group(2) is not None else m.group(3)
        r_sc = paragraph.add_run(script_txt)
        _set_run_font(r_sc, FONT_TEXT, size_pt=size_pt, bold=base_bold, italic=False, color=color)
        if script_kind == "^":
            r_sc.font.superscript = True
        else:
            r_sc.font.subscript = True
        pos = m.end()
    if pos < len(clean):
        r = paragraph.add_run(clean[pos:])
        _set_run_font(r, FONT_TEXT, size_pt=size_pt, bold=base_bold, italic=False, color=color)


def _inline_markdown_to_plain_unicode(text: str) -> str:
    """Chuyển tiêu đề/caption có $math$, **bold**, *italic*, `code` sang chuỗi Unicode sạch cho Mục lục/Danh mục."""
    def _repl_math(m):
        u = _latex_plain_to_unicode(m.group(1))
        # Chuyển chỉ số đơn giản sang Unicode subscript/superscript nếu có
        sub_map = str.maketrans("0123456789+-=()aeoxhklmnpstijr", "₀₁₂₃₄₅₆₇₈₉₊₋₌₍₎ₐₑₒₓₕₖₗₘₙₚₛₜᵢⱼᵣ")
        sup_map = str.maketrans("0123456789+-=()in", "⁰¹²³⁴⁵⁶⁷⁸⁹⁺⁻⁼⁽⁾ⁱⁿ")
        u = re.sub(r"_([0-9a-zA-Z])", lambda sm: sm.group(1).translate(sub_map) if sm.group(1) in "0123456789aeoxhklmnpstijr" else "_" + sm.group(1), u)
        u = re.sub(r"\^([0-9in+-])", lambda sm: sm.group(1).translate(sup_map), u)
        return u
    s = re.sub(r"\$(?!\$)(.+?)(?<!\$)\$", _repl_math, text)
    s = re.sub(r"\*\*(.+?)\*\*", r"\1", s)
    s = re.sub(r"`([^`]+)`", r"\1", s)
    s = re.sub(r"\*(?!\s)(.+?)(?<!\s)\*", r"\1", s)
    return s


def _append_rich_text(paragraph, text: str, size_pt: float = 13.0,
                      base_bold: bool = False, base_italic: bool = False,
                      color: RGBColor = COLOR_BLACK) -> None:
    """Phân tích inline markdown (**bold**, *italic*, `code`, $math$, <br>) thành runs chuẩn Times New Roman."""
    text = re.sub(r"<br\s*/?>", "\n", text, flags=re.I)
    # Pattern ưu tiên: $math$, **bold**, `code`, *italic*
    pat = re.compile(r"(\$(?!\$)(.+?)(?<!\$)\$|\*\*(.+?)\*\*|`([^`]+)`|\*(?!\s)(.+?)(?<!\s)\*)")
    pos = 0
    for m in pat.finditer(text):
        if m.start() > pos:
            r = paragraph.add_run(text[pos:m.start()])
            _set_run_font(r, FONT_TEXT, size_pt=size_pt, bold=base_bold, italic=base_italic, color=color)
        if m.group(2) is not None:  # $math$
            _append_math_inline_runs(paragraph, m.group(2), size_pt=size_pt, base_bold=base_bold, color=color)
        elif m.group(3) is not None:  # **bold**
            _append_rich_text(paragraph, m.group(3), size_pt=size_pt, base_bold=True, base_italic=base_italic, color=color)
        elif m.group(4) is not None:  # `code`
            r = paragraph.add_run(m.group(4))
            _set_run_font(r, FONT_TEXT, size_pt=max(size_pt - 0.5, 9.5), bold=base_bold, italic=False, color=color)
        elif m.group(5) is not None:  # *italic*
            _append_rich_text(paragraph, m.group(5), size_pt=size_pt, base_bold=base_bold, base_italic=True, color=color)
        pos = m.end()
    if pos < len(text):
        r = paragraph.add_run(text[pos:])
        _set_run_font(r, FONT_TEXT, size_pt=size_pt, bold=base_bold, italic=base_italic, color=color)


# =============================================================================
# Lớp Builder chính chuẩn ĐHBK-ĐHĐN
# =============================================================================
class DutThesisDocxBuilder:
    """Trình dựng tài liệu Word (.docx) chuẩn luận văn ĐHBK-ĐHĐN."""

    def __init__(self, table_theme: str = "navy", cover_border: bool = True):
        if table_theme not in TABLE_THEMES:
            raise ValueError(f"table_theme phải thuộc {tuple(TABLE_THEMES)}, nhận {table_theme!r}")
        self.doc = Document()
        self.table_theme = table_theme
        self.cover_border = cover_border

        self._bm_counter = 1
        self._current_chapter = 0
        self._fig_in_chapter = 0
        self._tbl_in_chapter = 0
        self._eq_in_chapter = 0

        self._toc_entries: list[dict[str, Any]] = []
        self._fig_entries: list[dict[str, str]] = []
        self._tbl_entries: list[dict[str, str]] = []

        self._toc_anchor_p = None
        self._toc_mode = "word_field"
        self._lof_anchor_p = None
        self._lot_anchor_p = None

        self._configure_page_and_styles()

    def _configure_page_and_styles(self) -> None:
        sec = self.doc.sections[0]
        sec.page_width = Cm(21.0)
        sec.page_height = Cm(29.7)
        sec.top_margin = Cm(2.0)
        sec.bottom_margin = Cm(2.0)
        sec.left_margin = Cm(3.5)
        sec.right_margin = Cm(2.0)
        sec.gutter = Cm(0.0)
        sec.header_distance = Cm(1.27)
        sec.footer_distance = Cm(1.27)
        sec.different_first_page_header_footer = True

        if self.cover_border:
            sectPr = sec._sectPr
            pgBorders = parse_xml(
                f'<w:pgBorders {nsdecls("w")} w:offsetFrom="page" w:display="firstPage">'
                '<w:top w:val="double" w:sz="12" w:space="24" w:color="1E3A5F"/>'
                '<w:left w:val="double" w:sz="12" w:space="24" w:color="1E3A5F"/>'
                '<w:bottom w:val="double" w:sz="12" w:space="24" w:color="1E3A5F"/>'
                '<w:right w:val="double" w:sz="12" w:space="24" w:color="1E3A5F"/>'
                '</w:pgBorders>'
            )
            sectPr.append(pgBorders)

        # Footer: "Trang <PAGE>" căn giữa, ẩn trang 1 (trang bìa)
        ftr = sec.footer
        fp = ftr.paragraphs[0]
        fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r_lbl = fp.add_run("Trang ")
        _set_run_font(r_lbl, FONT_TEXT, size_pt=11.0, bold=False, italic=False, color=COLOR_BLACK)
        fld = parse_xml(
            f'<w:fldSimple {nsdecls("w")} w:instr="PAGE">'
            '<w:r><w:rPr>'
            f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            '<w:sz w:val="22"/><w:szCs w:val="22"/><w:color w:val="000000"/>'
            '</w:rPr><w:t>1</w:t></w:r></w:fldSimple>'
        )
        fp._p.append(fld)

        # Trang đầu tiên để trống footer
        sec.first_page_footer.paragraphs[0].text = ""

        # Cấu hình Normal & Heading 1/2/3 đồng nhất 100% Times New Roman
        normal = self.doc.styles["Normal"]
        _set_style_font(normal, FONT_TEXT, size_pt=13.0, bold=False, italic=False, color=COLOR_BLACK)
        normal.paragraph_format.line_spacing = 1.2
        normal.paragraph_format.space_before = Pt(0)
        normal.paragraph_format.space_after = Pt(3)

        h1 = self.doc.styles["Heading 1"]
        _set_style_font(h1, FONT_TEXT, size_pt=14.0, bold=True, italic=False, color=COLOR_BLACK)
        h1.paragraph_format.line_spacing = 1.2
        h1.paragraph_format.space_before = Pt(16)
        h1.paragraph_format.space_after = Pt(6)
        h1.paragraph_format.keep_with_next = True

        h2 = self.doc.styles["Heading 2"]
        _set_style_font(h2, FONT_TEXT, size_pt=13.0, bold=True, italic=False, color=COLOR_BLACK)
        h2.paragraph_format.line_spacing = 1.2
        h2.paragraph_format.space_before = Pt(12)
        h2.paragraph_format.space_after = Pt(4)
        h2.paragraph_format.keep_with_next = True

        h3 = self.doc.styles["Heading 3"]
        _set_style_font(h3, FONT_TEXT, size_pt=13.0, bold=True, italic=True, color=COLOR_BLACK)
        h3.paragraph_format.line_spacing = 1.2
        h3.paragraph_format.space_before = Pt(8)
        h3.paragraph_format.space_after = Pt(3)
        h3.paragraph_format.keep_with_next = True

        _enable_update_fields_on_open(self.doc)

    def _next_bookmark(self, prefix: str) -> tuple[int, str]:
        bm_id = self._bm_counter
        self._bm_counter += 1
        return bm_id, f"_dut_{prefix}_{bm_id}"

    # -------------------------------------------------------------------------
    # Trang bìa & Các phần đầu trang
    # -------------------------------------------------------------------------
    def add_cover_page(
        self,
        title: str,
        subtitle: str = "",
        document_type: str = "ĐỒ ÁN TỐT NGHIỆP ĐẠI HỌC",
        university_lines: Sequence[str] = (
            "BỘ GIÁO DỤC VÀ ĐÀO TẠO",
            "ĐẠI HỌC ĐÀ NẴNG",
            "TRƯỜNG ĐẠI HỌC BÁCH KHOA",
            "KHOA CƠ KHÍ – NGÀNH KỸ THUẬT CƠ ĐIỆN TỬ",
        ),
        metadata_rows: Sequence[tuple[str, str]] = (
            ("Đề tài:", "Nghiên cứu, thiết kế và điều khiển cánh tay robot 6 bậc tự do ứng dụng viết thư pháp"),
            ("Sinh viên thực hiện:", "Phạm Hoàng Anh"),
            ("Giảng viên hướng dẫn:", "[Điền họ tên Giảng viên hướng dẫn]"),
            ("Ngành đào tạo:", "Kỹ thuật Cơ điện tử"),
        ),
        location_year: str = "Đà Nẵng, Năm 2026",
    ) -> None:
        p_top = self.doc.add_paragraph()
        p_top.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_top.paragraph_format.space_before = Pt(12)
        p_top.paragraph_format.space_after = Pt(36)
        p_top.paragraph_format.line_spacing = 1.25
        for idx, line in enumerate(university_lines):
            r = p_top.add_run(line + ("\n" if idx < len(university_lines) - 1 else ""))
            _set_run_font(r, FONT_TEXT, size_pt=13.0, bold=True, color=COLOR_BLACK)

        p_type = self.doc.add_paragraph()
        p_type.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_type.paragraph_format.space_before = Pt(18)
        p_type.paragraph_format.space_after = Pt(14)
        r_t = p_type.add_run(document_type.upper())
        _set_run_font(r_t, FONT_TEXT, size_pt=16.0, bold=True, color=COLOR_BLACK)

        p_title = self.doc.add_paragraph()
        p_title.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_title.paragraph_format.space_before = Pt(6)
        p_title.paragraph_format.space_after = Pt(10 if subtitle else 42)
        p_title.paragraph_format.line_spacing = 1.3
        r_ti = p_title.add_run(title.upper())
        _set_run_font(r_ti, FONT_TEXT, size_pt=17.0, bold=True, color=COLOR_BLACK)

        if subtitle:
            p_sub = self.doc.add_paragraph()
            p_sub.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_sub.paragraph_format.space_before = Pt(0)
            p_sub.paragraph_format.space_after = Pt(42)
            p_sub.paragraph_format.line_spacing = 1.25
            r_sub = p_sub.add_run(subtitle)
            _set_run_font(r_sub, FONT_TEXT, size_pt=14.0, bold=True, italic=True, color=COLOR_BLACK)

        # Khối thông tin tác giả/GVHD trình bày trong bảng 2 cột không viền thẳng hàng tuyệt đối
        tbl = self.doc.add_table(rows=len(metadata_rows), cols=2)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, none=True)
        col_w = [5.2, 9.8]
        _set_table_fixed_layout(tbl, col_w)
        for ri, (k, v) in enumerate(metadata_rows):
            row = tbl.rows[ri]
            _set_row_cant_split(row)
            c0, c1 = row.cells[0], row.cells[1]
            _set_cell_width_cm(c0, col_w[0])
            _set_cell_width_cm(c1, col_w[1])
            _set_cell_margins(c0, top=60, bottom=60, left=80, right=60)
            _set_cell_margins(c1, top=60, bottom=60, left=60, right=80)
            p0 = c0.paragraphs[0]
            p0.paragraph_format.line_spacing = 1.3
            p0.paragraph_format.space_after = Pt(2)
            _set_run_font(p0.add_run(k), FONT_TEXT, size_pt=13.0, bold=True)
            p1 = c1.paragraphs[0]
            p1.paragraph_format.line_spacing = 1.3
            p1.paragraph_format.space_after = Pt(2)
            _set_run_font(p1.add_run(v), FONT_TEXT, size_pt=13.0, bold=False)

        p_loc = self.doc.add_paragraph()
        p_loc.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_loc.paragraph_format.space_before = Pt(96)
        p_loc.paragraph_format.space_after = Pt(0)
        _set_run_font(p_loc.add_run(location_year), FONT_TEXT, size_pt=13.0, bold=True)
        self.doc.add_page_break()

    def add_page_break(self) -> None:
        self.doc.add_page_break()

    def add_unnumbered_heading(self, title: str, page_break_before: bool = False,
                               include_in_toc: bool = True) -> Any:
        if page_break_before:
            self.doc.add_page_break()
        p = self.doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(12)
        p.paragraph_format.space_after = Pt(12)
        p.paragraph_format.keep_with_next = True
        _set_run_font(p.add_run(title.upper()), FONT_TEXT, size_pt=18.0, bold=True)
        bm_id, bm_name = self._next_bookmark("unnum")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        if include_in_toc:
            self._toc_entries.append({"level": 1, "text": title.upper(), "bookmark": bm_name, "bold": True})
        return p

    def add_toc_placeholder(self, title: str = "MỤC LỤC NỘI DUNG",
                            mode: str = "word_field",
                            page_break_before: bool = False) -> None:
        """Đặt vị trí Mục lục tự động (được tự điền đầy đủ trước khi save()).

        mode:
          - "word_field": Chèn trường TOC chuẩn Word (TOC \\o "1-3" \\h \\z \\u) KÈM sẵn danh sách
            hyperlink bấm nhảy đã nạp trước trong phần cached display (vừa bấm nhảy ngay lập tức,
            vừa tự cập nhật số trang khi mở trong Word).
          - "clickable_bookmarks": Chỉ dùng danh sách hyperlink + PAGEREF động (tương thích 100% mọi trình xem).
        """
        if page_break_before:
            self.doc.add_page_break()
        p_hdr = self.doc.add_paragraph()
        p_hdr.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_hdr.paragraph_format.line_spacing = 1.2
        p_hdr.paragraph_format.space_before = Pt(12)
        p_hdr.paragraph_format.space_after = Pt(12)
        _set_run_font(p_hdr.add_run(title.upper()), FONT_TEXT, size_pt=18.0, bold=True)
        self._toc_anchor_p = self.doc.add_paragraph()
        self._toc_anchor_p.paragraph_format.space_after = Pt(0)
        self._toc_mode = mode
        self.doc.add_page_break()

    def add_list_of_figures_placeholder(self, title: str = "DANH MỤC HÌNH VẼ") -> None:
        p_hdr = self.doc.add_paragraph()
        p_hdr.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_hdr.paragraph_format.line_spacing = 1.2
        p_hdr.paragraph_format.space_before = Pt(12)
        p_hdr.paragraph_format.space_after = Pt(12)
        _set_run_font(p_hdr.add_run(title.upper()), FONT_TEXT, size_pt=18.0, bold=True)
        self._lof_anchor_p = self.doc.add_paragraph()
        self._lof_anchor_p.paragraph_format.space_after = Pt(0)
        self.doc.add_page_break()

    def add_list_of_tables_placeholder(self, title: str = "DANH MỤC BẢNG BIỂU") -> None:
        p_hdr = self.doc.add_paragraph()
        p_hdr.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_hdr.paragraph_format.line_spacing = 1.2
        p_hdr.paragraph_format.space_before = Pt(12)
        p_hdr.paragraph_format.space_after = Pt(12)
        _set_run_font(p_hdr.add_run(title.upper()), FONT_TEXT, size_pt=18.0, bold=True)
        self._lot_anchor_p = self.doc.add_paragraph()
        self._lot_anchor_p.paragraph_format.space_after = Pt(0)
        self.doc.add_page_break()

    # -------------------------------------------------------------------------
    # Hệ thống Tiêu đề phân cấp (Heading 1 / 2 / 3)
    # -------------------------------------------------------------------------
    def add_chapter(self, chapter_num: int, title: str, page_break_before: bool = True) -> Any:
        self._current_chapter = int(chapter_num)
        self._fig_in_chapter = 0
        self._tbl_in_chapter = 0
        self._eq_in_chapter = 0
        if page_break_before:
            self.doc.add_page_break()
        clean_title = _inline_markdown_to_plain_unicode(title.strip())
        if not re.match(r"^CHƯƠNG\s+\d+", clean_title, re.I):
            full_text = f"CHƯƠNG {self._current_chapter}: {clean_title.upper()}"
        else:
            full_text = clean_title.upper()
        p = self.doc.add_paragraph(style="Heading 1")
        p.alignment = WD_ALIGN_PARAGRAPH.LEFT
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(16)
        p.paragraph_format.space_after = Pt(6)
        p.paragraph_format.keep_with_next = True
        _set_run_font(p.add_run(full_text), FONT_TEXT, size_pt=14.0, bold=True)
        bm_id, bm_name = self._next_bookmark(f"ch{self._current_chapter}")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        self._toc_entries.append({"level": 1, "text": full_text, "bookmark": bm_name, "bold": True})
        return p

    def add_section(self, code: str, title: str) -> Any:
        clean_code = code.strip().rstrip(".")
        full_text = f"{clean_code}. {title.strip()}" if clean_code else title.strip()
        p = self.doc.add_paragraph(style="Heading 2")
        p.alignment = WD_ALIGN_PARAGRAPH.LEFT
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(12)
        p.paragraph_format.space_after = Pt(4)
        p.paragraph_format.keep_with_next = True
        _append_rich_text(p, full_text, size_pt=13.0, base_bold=True, base_italic=False)
        bm_id, bm_name = self._next_bookmark("sec")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        self._toc_entries.append({"level": 2, "text": _inline_markdown_to_plain_unicode(full_text), "bookmark": bm_name, "bold": False})
        return p

    def add_subsection(self, code: str, title: str) -> Any:
        clean_code = code.strip().rstrip(".")
        full_text = f"{clean_code}. {title.strip()}" if clean_code else title.strip()
        p = self.doc.add_paragraph(style="Heading 3")
        p.alignment = WD_ALIGN_PARAGRAPH.LEFT
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(8)
        p.paragraph_format.space_after = Pt(3)
        p.paragraph_format.keep_with_next = True
        _append_rich_text(p, full_text, size_pt=13.0, base_bold=True, base_italic=True)
        bm_id, bm_name = self._next_bookmark("sub")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        self._toc_entries.append({"level": 3, "text": _inline_markdown_to_plain_unicode(full_text), "bookmark": bm_name, "bold": False})
        return p

    # -------------------------------------------------------------------------
    # Nội dung văn bản & Danh sách
    # -------------------------------------------------------------------------
    def add_body(self, text: str, first_line_indent_cm: float = 0.8,
                 align: WD_ALIGN_PARAGRAPH = WD_ALIGN_PARAGRAPH.JUSTIFY) -> Any:
        p = self.doc.add_paragraph()
        p.alignment = align
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(3)
        p.paragraph_format.first_line_indent = Cm(first_line_indent_cm)
        _append_rich_text(p, text, size_pt=13.0)
        return p

    def add_bullet(self, lead_in: str, text: str = "", level: int = 0) -> Any:
        p = self.doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
        p.paragraph_format.line_spacing = 1.2
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(2)
        p.paragraph_format.left_indent = Cm(0.6 + level * 0.5)
        p.paragraph_format.first_line_indent = Cm(0.0)
        sym = "• " if level == 0 else "– "
        _set_run_font(p.add_run(sym), FONT_TEXT, size_pt=13.0, bold=True)
        if text:
            _append_rich_text(p, lead_in.rstrip(":") + ": ", size_pt=13.0, base_bold=True)
            _append_rich_text(p, text, size_pt=13.0, base_bold=False)
        else:
            _append_rich_text(p, lead_in, size_pt=13.0, base_bold=False)
        return p

    # -------------------------------------------------------------------------
    # Công thức đánh số (C.n) căn giữa + số phải không viền
    # -------------------------------------------------------------------------
    def add_equation(self, latex_expr: str, eq_num: str | None = None,
                     use_omml: bool = True, size_pt: float = 12.0) -> str:
        self._eq_in_chapter += 1
        ch = max(self._current_chapter, 1)
        label = eq_num.strip() if eq_num else f"{ch}.{self._eq_in_chapter}"
        if not (label.startswith("(") and label.endswith(")")):
            label = f"({label})"

        tbl = self.doc.add_table(rows=1, cols=2)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, none=True)
        col_w = [CONTENT_WIDTH_CM - 2.2, 2.2]
        _set_table_fixed_layout(tbl, col_w)
        row = tbl.rows[0]
        _set_row_cant_split(row)

        c0, c1 = row.cells[0], row.cells[1]
        _set_cell_width_cm(c0, col_w[0])
        _set_cell_width_cm(c1, col_w[1])
        _set_cell_margins(c0, top=40, bottom=40, left=40, right=40)
        _set_cell_margins(c1, top=40, bottom=40, left=20, right=20)
        c0.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
        c1.vertical_alignment = WD_ALIGN_VERTICAL.CENTER

        p0 = c0.paragraphs[0]
        p0.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p0.paragraph_format.space_before = Pt(3)
        p0.paragraph_format.space_after = Pt(3)
        if use_omml:
            try:
                p0._p.append(latex_to_omml_para(latex_expr, size_pt=size_pt))
            except Exception:
                _append_math_inline_runs(p0, latex_expr, size_pt=12.5, base_bold=True)
        else:
            _append_math_inline_runs(p0, latex_expr, size_pt=12.5, base_bold=True)

        p1 = c1.paragraphs[0]
        p1.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        p1.paragraph_format.space_before = Pt(3)
        p1.paragraph_format.space_after = Pt(3)
        _set_run_font(p1.add_run(label), FONT_TEXT, size_pt=12.0, bold=False, italic=False)
        return label

    # -------------------------------------------------------------------------
    # Bảng biểu Zebra Striping + Caption "Bảng C.n:" phía trên
    # -------------------------------------------------------------------------
    def add_table(
        self,
        headers: Sequence[str],
        rows: Sequence[Sequence[Any]],
        caption: str | None = None,
        table_num: str | None = None,
        col_widths_cm: Sequence[float] | None = None,
        col_aligns: Sequence[str] | None = None,
        theme: str | None = None,
    ) -> Any:
        th = TABLE_THEMES[theme or self.table_theme]
        n_cols = len(headers)
        if n_cols == 0:
            raise ValueError("headers không được rỗng")

        if caption:
            self._tbl_in_chapter += 1
            ch = max(self._current_chapter, 1)
            num_str = table_num or f"{ch}.{self._tbl_in_chapter}"
            cap_text = caption if re.match(r"^Bảng\s+\d", caption, re.I) else f"Bảng {num_str}: {caption}"
            p_cap = self.doc.add_paragraph()
            p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_cap.paragraph_format.line_spacing = 1.15
            p_cap.paragraph_format.space_before = Pt(6)
            p_cap.paragraph_format.space_after = Pt(3)
            p_cap.paragraph_format.keep_with_next = True
            _append_rich_text(p_cap, cap_text, size_pt=11.0, base_bold=False, base_italic=True)
            bm_id, bm_name = self._next_bookmark("tbl")
            _add_bookmark_to_paragraph(p_cap, bm_id, bm_name)
            self._tbl_entries.append({"text": _inline_markdown_to_plain_unicode(cap_text), "bookmark": bm_name})

        # Tự tính độ rộng cột tổng đúng 15.5 cm nếu không truyền
        if col_widths_cm is not None:
            widths = list(col_widths_cm)
            scale = CONTENT_WIDTH_CM / sum(widths) if abs(sum(widths) - CONTENT_WIDTH_CM) > 0.2 else 1.0
            widths = [round(w * scale, 2) for w in widths]
        else:
            # Ước lượng trọng số theo độ dài chữ trung bình mỗi cột
            weights = []
            for ci in range(n_cols):
                lens = [len(str(headers[ci]))] + [len(str(r[ci])) for r in rows if ci < len(r)]
                avg_len = max(min(sum(lens) / max(len(lens), 1), 45), 6)
                weights.append(avg_len ** 0.7)
            s_w = sum(weights)
            widths = [round(CONTENT_WIDTH_CM * w / s_w, 2) for w in weights]

        align_map = {
            "L": WD_ALIGN_PARAGRAPH.LEFT,
            "C": WD_ALIGN_PARAGRAPH.CENTER,
            "R": WD_ALIGN_PARAGRAPH.RIGHT,
            "J": WD_ALIGN_PARAGRAPH.JUSTIFY,
        }

        tbl = self.doc.add_table(rows=1 + len(rows), cols=n_cols)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, color=th["border"], sz=4, none=False)
        _set_table_fixed_layout(tbl, widths)

        # Hàng tiêu đề
        hdr_row = tbl.rows[0]
        _set_row_header(hdr_row)
        _set_row_cant_split(hdr_row)
        for ci, h_txt in enumerate(headers):
            cell = hdr_row.cells[ci]
            _set_cell_width_cm(cell, widths[ci])
            _set_cell_shading(cell, th["header_fill"])
            _set_cell_margins(cell, top=120, bottom=120, left=150, right=150)
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            p = cell.paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.line_spacing = 1.1
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(0)
            _append_rich_text(p, str(h_txt), size_pt=11.0, base_bold=True, color=th["header_text"])

        # Các hàng dữ liệu Zebra
        for ri, r_data in enumerate(rows):
            row = tbl.rows[ri + 1]
            _set_row_cant_split(row)
            fill = th["zebra_odd"] if (ri % 2 == 1) else th["zebra_even"]
            for ci in range(n_cols):
                val = str(r_data[ci]) if ci < len(r_data) else ""
                cell = row.cells[ci]
                _set_cell_width_cm(cell, widths[ci])
                _set_cell_shading(cell, fill)
                _set_cell_margins(cell, top=80, bottom=80, left=120, right=120)
                cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
                p = cell.paragraphs[0]
                if col_aligns and ci < len(col_aligns):
                    p.alignment = align_map.get(col_aligns[ci].upper(), WD_ALIGN_PARAGRAPH.LEFT)
                else:
                    # Số/ký hiệu ngắn căn giữa, mô tả dài căn trái
                    p.alignment = WD_ALIGN_PARAGRAPH.CENTER if len(val) <= 14 else WD_ALIGN_PARAGRAPH.LEFT
                p.paragraph_format.line_spacing = 1.1
                p.paragraph_format.space_before = Pt(0)
                p.paragraph_format.space_after = Pt(0)
                _append_rich_text(p, val, size_pt=10.5, base_bold=False, color=COLOR_BLACK)

        p_sp = self.doc.add_paragraph()
        p_sp.paragraph_format.space_before = Pt(0)
        p_sp.paragraph_format.space_after = Pt(3)
        return tbl

    # -------------------------------------------------------------------------
    # Hình ảnh 300 DPI tự co khít 14.5 cm + Caption "Hình C.n:" phía dưới
    # -------------------------------------------------------------------------
    def add_figure(
        self,
        image_path: str | Path,
        caption: str,
        fig_num: str | None = None,
        width_cm: float = DEFAULT_FIG_WIDTH_CM,
        max_height_cm: float = DEFAULT_FIG_MAX_HEIGHT_CM,
    ) -> str:
        img_p = Path(image_path)
        if not img_p.exists():
            raise FileNotFoundError(f"Không tìm thấy tệp hình ảnh: {img_p}")

        # Tính kích thước giữ nguyên tỉ lệ khung hình và không tràn chiều cao trang A4
        target_w = min(float(width_cm), CONTENT_WIDTH_CM)
        if _PILImage is not None:
            with _PILImage.open(img_p) as im:
                px_w, px_h = im.size
            if px_w > 0 and px_h > 0:
                est_h = target_w * (px_h / px_w)
                if est_h > max_height_cm:
                    target_w = max_height_cm * (px_w / px_h)

        p_img = self.doc.add_paragraph()
        p_img.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_img.paragraph_format.space_before = Pt(6)
        p_img.paragraph_format.space_after = Pt(2)
        p_img.paragraph_format.keep_with_next = True
        p_img.add_run().add_picture(str(img_p), width=Cm(target_w))

        self._fig_in_chapter += 1
        ch = max(self._current_chapter, 1)
        num_str = fig_num or f"{ch}.{self._fig_in_chapter}"
        cap_text = caption if re.match(r"^Hình\s+\d", caption, re.I) else f"Hình {num_str}: {caption}"
        p_cap = self.doc.add_paragraph()
        p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p_cap.paragraph_format.line_spacing = 1.15
        p_cap.paragraph_format.space_before = Pt(2)
        p_cap.paragraph_format.space_after = Pt(6)
        _append_rich_text(p_cap, cap_text, size_pt=11.0, base_bold=False, base_italic=True)
        bm_id, bm_name = self._next_bookmark("fig")
        _add_bookmark_to_paragraph(p_cap, bm_id, bm_name)
        self._fig_entries.append({"text": _inline_markdown_to_plain_unicode(cap_text), "bookmark": bm_name})
        return cap_text

    # -------------------------------------------------------------------------
    # Hộp cảnh báo Alert Box (NOTE / IMPORTANT / WARNING / SUCCESS)
    # -------------------------------------------------------------------------
    def add_alert_box(self, kind: str, title: str | None, text: str) -> Any:
        key = kind.strip().upper()
        st = ALERT_STYLES.get(key, ALERT_STYLES["NOTE"])
        tbl = self.doc.add_table(rows=1, cols=1)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_fixed_layout(tbl, [CONTENT_WIDTH_CM])
        row = tbl.rows[0]
        _set_row_cant_split(row)
        cell = row.cells[0]
        _set_cell_width_cm(cell, CONTENT_WIDTH_CM)
        _set_cell_shading(cell, st["fill"])
        _set_cell_margins(cell, top=110, bottom=110, left=180, right=150)

        tcPr = cell._tc.get_or_add_tcPr()
        for old in tcPr.findall(qn("w:tcBorders")):
            tcPr.remove(old)
        tcPr.append(parse_xml(
            f'<w:tcBorders {nsdecls("w")}>'
            f'<w:top w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/>'
            f'<w:left w:val="single" w:sz="24" w:space="0" w:color="{st["accent"]}"/>'
            f'<w:bottom w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/>'
            f'<w:right w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/>'
            '</w:tcBorders>'
        ))

        p = cell.paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
        p.paragraph_format.line_spacing = 1.18
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(2)
        hdr_label = f"{st['label']}: {title}" if title else st["label"]
        _append_rich_text(p, hdr_label, size_pt=12.0, base_bold=True, color=st["title_rgb"])

        p2 = cell.add_paragraph()
        p2.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
        p2.paragraph_format.line_spacing = 1.18
        p2.paragraph_format.space_before = Pt(2)
        p2.paragraph_format.space_after = Pt(0)
        _append_rich_text(p2, text, size_pt=12.0, color=COLOR_BLACK)

        p_sp = self.doc.add_paragraph()
        p_sp.paragraph_format.space_before = Pt(0)
        p_sp.paragraph_format.space_after = Pt(3)
        return tbl

    # -------------------------------------------------------------------------
    # Tài liệu tham khảo
    # -------------------------------------------------------------------------
    def add_references(self, refs: Sequence[str], heading: str = "TÀI LIỆU THAM KHẢO") -> None:
        self.add_unnumbered_heading(heading, page_break_before=True, include_in_toc=True)
        for idx, ref in enumerate(refs, 1):
            p = self.doc.add_paragraph()
            p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
            p.paragraph_format.line_spacing = 1.2
            p.paragraph_format.space_before = Pt(2)
            p.paragraph_format.space_after = Pt(4)
            p.paragraph_format.left_indent = Cm(0.8)
            p.paragraph_format.first_line_indent = Cm(-0.8)
            txt = ref.strip()
            if not re.match(r"^\[\d+\]", txt):
                txt = f"[{idx}] {txt}"
            _append_rich_text(p, txt, size_pt=11.5)

    # -------------------------------------------------------------------------
    # Điền tự động Mục lục & Danh mục Hình/Bảng trước khi lưu tệp
    # -------------------------------------------------------------------------
    def _build_toc_entry_xml(self, text: str, bookmark: str, level: int = 1,
                             bold: bool = False, size_pt: float = 11.5,
                             wrap_field_begin: bool = False,
                             wrap_field_end: bool = False,
                             field_instr: str | None = None):
        indent_dxa = {1: 0, 2: 340, 3: 680}.get(level, 0)
        tab_dxa = int(round(CONTENT_WIDTH_CM * 566.929))
        sz_val = int(round(size_pt * 2))
        b_xml = "<w:b/>" if bold else ""

        p = OxmlElement("w:p")
        pPr = parse_xml(
            f'<w:pPr {nsdecls("w")}>'
            f'<w:spacing w:before="20" w:after="20" w:line="276" w:lineRule="auto"/>'
            f'<w:ind w:left="{indent_dxa}"/>'
            f'<w:tabs><w:tab w:val="right" w:leader="dot" w:pos="{tab_dxa}"/></w:tabs>'
            '</w:pPr>'
        )
        p.append(pPr)

        if wrap_field_begin and field_instr:
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:fldChar w:fldCharType="begin"/></w:r>'))
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:instrText xml:space="preserve"> {field_instr} </w:instrText></w:r>'))
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:fldChar w:fldCharType="separate"/></w:r>'))

        # Hyperlink bấm nhảy nội bộ kèm tab chấm dẫn và PAGEREF tự động
        hl = OxmlElement("w:hyperlink")
        hl.set(qn("w:anchor"), bookmark)
        hl.set(qn("w:history"), "1")

        r_txt = parse_xml(
            f'<w:r {nsdecls("w")}><w:rPr>'
            f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            f'{b_xml}<w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/><w:color w:val="000000"/>'
            '</w:rPr><w:t xml:space="preserve"></w:t></w:r>'
        )
        r_txt.find(qn("w:t")).text = text
        hl.append(r_txt)

        hl.append(parse_xml(
            f'<w:r {nsdecls("w")}><w:rPr>'
            f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            f'<w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/>'
            '</w:rPr><w:tab/></w:r>'
        ))

        hl.append(parse_xml(
            f'<w:fldSimple {nsdecls("w")} w:instr="PAGEREF {bookmark} \\h">'
            f'<w:r><w:rPr>'
            f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            f'{b_xml}<w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/><w:color w:val="000000"/>'
            '</w:rPr><w:t>…</w:t></w:r></w:fldSimple>'
        ))
        p.append(hl)

        if wrap_field_end:
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:fldChar w:fldCharType="end"/></w:r>'))
        return p

    def _populate_placeholders(self) -> None:
        if self._toc_anchor_p is not None and self._toc_entries:
            anchor_el = self._toc_anchor_p._p
            use_word_field = (self._toc_mode == "word_field")
            n = len(self._toc_entries)
            for idx, item in enumerate(self._toc_entries):
                p_el = self._build_toc_entry_xml(
                    text=item["text"],
                    bookmark=item["bookmark"],
                    level=item["level"],
                    bold=item["bold"],
                    size_pt=11.5,
                    wrap_field_begin=(use_word_field and idx == 0),
                    wrap_field_end=(use_word_field and idx == n - 1),
                    field_instr='TOC \\o "1-3" \\h \\z \\u',
                )
                anchor_el.addprevious(p_el)
            parent = anchor_el.getparent()
            if parent is not None:
                parent.remove(anchor_el)
            self._toc_anchor_p = None

        for anchor_attr, entries in (("_lof_anchor_p", self._fig_entries), ("_lot_anchor_p", self._tbl_entries)):
            anchor_p = getattr(self, anchor_attr)
            if anchor_p is not None:
                anchor_el = anchor_p._p
                for item in entries:
                    p_el = self._build_toc_entry_xml(
                        text=item["text"],
                        bookmark=item["bookmark"],
                        level=1,
                        bold=False,
                        size_pt=11.0,
                    )
                    anchor_el.addprevious(p_el)
                parent = anchor_el.getparent()
                if parent is not None:
                    parent.remove(anchor_el)
                setattr(self, anchor_attr, None)

    def save(self, output_path: str | Path) -> Path:
        self._populate_placeholders()
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        self.doc.save(str(out))
        return out


# =============================================================================
# Trình biên dịch trực tiếp Markdown -> Word (.docx) chuẩn ĐHBK-ĐHĐN
# =============================================================================
def compile_markdown_to_docx(
    md_path: str | Path,
    docx_path: str | Path,
    cover_meta: dict[str, Any] | None = None,
    include_toc: bool = True,
    include_lof: bool = True,
    include_lot: bool = True,
    table_theme: str = "navy",
    base_dir: str | Path | None = None,
) -> Path:
    """Biên dịch tệp Markdown kỹ thuật (Chương/Mục/Bảng/Hình/Công thức $$/Alert Box) thành .docx chuẩn ĐHBK-ĐHĐN."""
    md_file = Path(md_path)
    img_root = Path(base_dir) if base_dir is not None else md_file.parent
    lines = md_file.read_text(encoding="utf-8").splitlines()

    b = DutThesisDocxBuilder(table_theme=table_theme, cover_border=bool(cover_meta))
    if cover_meta:
        b.add_cover_page(**cover_meta)
    if include_toc:
        b.add_toc_placeholder()
    if include_lof:
        b.add_list_of_figures_placeholder()
    if include_lot:
        b.add_list_of_tables_placeholder()

    i = 0
    n = len(lines)
    pending_table_caption: str | None = None
    in_references = False
    ref_buffer: list[str] = []

    def _flush_refs():
        nonlocal in_references, ref_buffer
        if ref_buffer:
            b.add_references(ref_buffer)
            ref_buffer = []
        in_references = False

    while i < n:
        raw = lines[i]
        s = raw.strip()
        if not s or s == "---":
            i += 1
            continue

        # Khối công thức $$ ... $$ (1 dòng hoặc nhiều dòng), hỗ trợ thẻ \tag{C.n}
        if s.startswith("$$"):
            if s.endswith("$$") and len(s) > 4:
                eq_body = s[2:-2].strip()
                i += 1
            else:
                buf = [s[2:].strip()] if len(s) > 2 else []
                i += 1
                while i < n and not lines[i].strip().endswith("$$"):
                    buf.append(lines[i].strip())
                    i += 1
                if i < n:
                    tail = lines[i].strip()[:-2].strip()
                    if tail:
                        buf.append(tail)
                    i += 1
                eq_body = " ".join(x for x in buf if x)
            tag_m = re.search(r"\\tag\{([^}]+)\}", eq_body)
            eq_num = None
            if tag_m:
                eq_num = tag_m.group(1).strip()
                eq_body = eq_body[:tag_m.start()].strip() + " " + eq_body[tag_m.end():].strip()
            b.add_equation(eq_body.strip(), eq_num=eq_num)
            continue

        # Hộp cảnh báo GitHub-style: > [!NOTE] / > [!WARNING] / > [!IMPORTANT] / > [!SUCCESS]
        if s.startswith(">"):
            quote_lines = []
            while i < n and lines[i].strip().startswith(">"):
                quote_lines.append(lines[i].strip().lstrip(">").strip())
                i += 1
            first = quote_lines[0] if quote_lines else ""
            m_alert = re.match(r"^\[!(NOTE|IMPORTANT|WARNING|TIP|CAUTION|SUCCESS)\]\s*(.*)$", first, re.I)
            if m_alert:
                kind = m_alert.group(1).upper()
                if kind == "CAUTION":
                    kind = "WARNING"
                elif kind == "TIP":
                    kind = "NOTE"
                title = m_alert.group(2).strip() or None
                body = " ".join(x for x in quote_lines[1:] if x)
                if not body and title:
                    body, title = title, None
                b.add_alert_box(kind, title, body)
            else:
                b.add_alert_box("NOTE", None, " ".join(quote_lines))
            continue

        # Tiêu đề Markdown (# / ## / ###)
        m_h = re.match(r"^(#{1,3})\s+(.+)$", s)
        if m_h:
            lvl = len(m_h.group(1))
            htxt = m_h.group(2).strip()
            if in_references:
                _flush_refs()
            if re.match(r"^TÀI LIỆU THAM KHẢO", htxt, re.I):
                in_references = True
                i += 1
                continue
            m_ch = re.match(r"^CHƯƠNG\s+(\d+)\s*[:.\-–]?\s*(.+)$", htxt, re.I)
            if lvl == 1 and m_ch:
                need_pb = (b._current_chapter > 0) or (len(b._toc_entries) > 0)
                b.add_chapter(int(m_ch.group(1)), m_ch.group(2).strip(), page_break_before=need_pb)
            elif lvl == 1:
                b.add_unnumbered_heading(htxt, page_break_before=False)
            elif lvl == 2:
                m_sec = re.match(r"^(\d+\.\d+)\.?\s+(.+)$", htxt)
                if m_sec:
                    b.add_section(m_sec.group(1), m_sec.group(2))
                else:
                    b.add_section("", htxt)
            else:
                m_sub = re.match(r"^(\d+\.\d+\.\d+)\.?\s+(.+)$", htxt)
                if m_sub:
                    b.add_subsection(m_sub.group(1), m_sub.group(2))
                else:
                    b.add_subsection("", htxt)
            i += 1
            continue

        # Tài liệu tham khảo
        if in_references:
            ref_buffer.append(s)
            i += 1
            continue

        # Caption bảng đứng ngay trước bảng: **Bảng X.Y: ...** hoặc *Bảng X.Y: ...* hoặc Bảng X.Y: ...
        m_tcap = re.match(r"^(?:\*{1,2})?(Bảng\s+\d+\.\d+\s*[:.]\s*.+?)(?:\*{1,2})?$", s, re.I)
        if m_tcap:
            pending_table_caption = m_tcap.group(1).strip()
            i += 1
            continue

        # Bảng Markdown | a | b |
        if s.startswith("|") and s.endswith("|") and i + 1 < n and re.match(r"^\|[\s:\-|]+\|$", lines[i + 1].strip()):
            hdr = [c.strip() for c in s.strip("|").split("|")]
            align_cells = [c.strip() for c in lines[i + 1].strip().strip("|").split("|")]
            col_aligns = []
            for ac in align_cells:
                if ac.startswith(":") and ac.endswith(":"):
                    col_aligns.append("C")
                elif ac.endswith(":"):
                    col_aligns.append("R")
                else:
                    col_aligns.append("L")
            i += 2
            rows = []
            while i < n and lines[i].strip().startswith("|") and lines[i].strip().endswith("|"):
                rows.append([c.strip() for c in lines[i].strip().strip("|").split("|")])
                i += 1
            b.add_table(hdr, rows, caption=pending_table_caption, col_aligns=col_aligns)
            pending_table_caption = None
            continue

        # Hình ảnh Markdown ![caption](path)
        m_img = re.match(r"^!\[([^\]]*)\]\(([^)]+)\)$", s)
        if m_img:
            cap, rel_p = m_img.group(1).strip(), m_img.group(2).strip()
            img_path = Path(rel_p)
            if not img_path.is_absolute():
                img_path = img_root / rel_p
            if img_path.exists():
                b.add_figure(img_path, caption=cap or img_path.stem)
            else:
                b.add_alert_box("NOTE", "Hình ảnh chờ chèn", f"{cap} ({rel_p})")
            i += 1
            continue

        # Danh sách bullet (- hoặc * hoặc •)
        m_bul = re.match(r"^(\s*)([-*•])\s+(.+)$", raw)
        if m_bul:
            lvl = 1 if len(m_bul.group(1)) >= 2 else 0
            content = m_bul.group(3).strip()
            m_lead = re.match(r"^\*\*([^*]+?):\*\*\s*(.+)$", content)
            if m_lead:
                b.add_bullet(m_lead.group(1), m_lead.group(2), level=lvl)
            else:
                b.add_bullet(content, "", level=lvl)
            i += 1
            continue

        # Đoạn văn thông thường (gom các dòng liên tiếp trong cùng đoạn)
        para_lines = [s]
        i += 1
        while i < n:
            nxt = lines[i].strip()
            if (not nxt or nxt == "---" or nxt.startswith("#") or nxt.startswith("$$")
                    or nxt.startswith(">") or nxt.startswith("|") or nxt.startswith("![")
                    or re.match(r"^([-*•])\s+", nxt)
                    or re.match(r"^(?:\*{1,2})?Bảng\s+\d+\.\d+\s*[:.]", nxt, re.I)):
                break
            para_lines.append(nxt)
            i += 1
        b.add_body(" ".join(para_lines))

    if in_references:
        _flush_refs()
    return b.save(docx_path)


__all__ = [
    "DutThesisDocxBuilder",
    "compile_markdown_to_docx",
    "latex_to_omml_para",
    "TABLE_THEMES",
    "ALERT_STYLES",
]
