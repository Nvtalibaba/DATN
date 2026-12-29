# -*- coding: utf-8 -*-
"""Thư viện dựng tệp Word chuẩn luận văn ĐHBK-ĐHĐN dùng chung cho 3 cuốn thuyết minh.

A4 dọc (3.5/2.0/2.0/2.0 cm), Times New Roman (#000000) + Cambria Math OMML, bìa 1 trang
(`pgBorders firstPage`), TOC/LOF/LOT (`updateFields=true`), Heading 1–3, bảng Zebra `navy`,
hình ảnh 300 DPI, Alert Box, công thức đánh số `(C.n)` và trình biên dịch Markdown trực tiếp.
"""

from __future__ import annotations

import copy
import math
import os
import re
import unicodedata
import zipfile
from pathlib import Path
from typing import Any, Sequence

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.oxml.parser import oxml_parser as _oxml_parser
from docx.shared import Cm, Pt, RGBColor
from lxml import etree as _lxml_etree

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
_PT_TO_CM = 2.54 / 72.0
_DXA_PER_CM = 566.929
_MAX_CONTENT_DXA = int(CONTENT_WIDTH_CM * _DXA_PER_CM)  # 8787 dxa <= 15.50 cm

# Bề rộng ký tự (em) của Times New Roman (Regular, Bold) chuẩn hóa từ times.ttf/timesbd.ttf
_TNR_EM_EXACT: dict[str, tuple[float, float]] = {
    ch: pair
    for pair, chars in (
        ((0.180, 0.278), "'"), ((0.200, 0.220), "|"), ((0.250, 0.250), " .,"),
        ((0.250, 0.278), "′"), ((0.278, 0.278), "/il"), ((0.278, 0.333), ":;jt"),
        ((0.333, 0.333), "!()[]-f"), ((0.333, 0.389), "I"), ((0.333, 0.444), "r"),
        ((0.389, 0.389), "s"), ((0.389, 0.500), "J"), ((0.444, 0.444), "cez"),
        ((0.444, 0.500), "a"), ((0.500, 0.500), "–_ogvxy"), ((0.500, 0.556), "bdhknpqu"),
        ((0.556, 0.556), "S"), ((0.556, 0.611), "FP"), ((0.564, 0.570), "+="),
        ((0.611, 0.667), "ELTZ"), ((0.667, 0.667), "B"), ((0.667, 0.722), "CR"),
        ((0.722, 0.722), "ADNUVXYw"), ((0.722, 0.778), "GHKOQ"),
        ((0.778, 0.833), "m"), ((0.833, 1.000), "%"), ((0.889, 0.944), "M"),
        ((0.944, 1.000), "W"), ((1.000, 1.000), "—"),
    )
    for ch in chars
}
_SUB_SUP_CHARS = frozenset("₀₁₂₃₄₅₆₇₈₉₊₋₌₍₎ₐₑₒₓₕₖₗₘₙₚₛₜᵢⱼᵣ⁰¹²³⁴⁵⁶⁷⁸⁹⁺⁻⁼⁽⁾ⁱⁿ")

M_NS = "http://schemas.openxmlformats.org/officeDocument/2006/math"
W_NS = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"
_XML_SPACE_ATTR = "{http://www.w3.org/XML/1998/namespace}space"

TABLE_THEMES = {
    "navy": {
        "header_fill": "1E3A5F", "header_text": RGBColor(0xFF, 0xFF, 0xFF),
        "zebra_even": "FFFFFF", "zebra_odd": "F8FAFC", "border": "CBD5E1", "header_bottom_border": "1E3A5F",
    },
}

ALERT_STYLES = {
    "NOTE": {"label": "GHI CHÚ (NOTE)", "fill": "EFF6FF", "accent": "1D4ED8", "border": "BFDBFE", "title_rgb": RGBColor(0x1E, 0x3A, 0x8A)},
    "IMPORTANT": {"label": "QUAN TRỌNG (IMPORTANT)", "fill": "FFFBEB", "accent": "B45309", "border": "FDE68A", "title_rgb": RGBColor(0x92, 0x40, 0x0E)},
    "WARNING": {"label": "CẢNH BÁO KỸ THUẬT (WARNING)", "fill": "FEF2F2", "accent": "B91C1C", "border": "FECACA", "title_rgb": RGBColor(0x99, 0x1B, 0x1B)},
    "SUCCESS": {"label": "KẾT LUẬN ĐẠT CHUẨN (VERIFIED)", "fill": "F0FDF4", "accent": "15803D", "border": "BBF7D0", "title_rgb": RGBColor(0x16, 0x65, 0x34)},
}

# Bảng ánh xạ ký hiệu LaTeX -> Unicode toán học chuẩn
_LATEX_SYMBOLS = {
    "alpha": "α", "beta": "β", "gamma": "γ", "delta": "δ", "epsilon": "ε", "varepsilon": "ε",
    "zeta": "ζ", "eta": "η", "theta": "θ", "vartheta": "ϑ", "iota": "ι", "kappa": "κ",
    "lambda": "λ", "mu": "μ", "nu": "ν", "xi": "ξ", "pi": "π", "rho": "ρ", "sigma": "σ",
    "tau": "τ", "upsilon": "υ", "phi": "ϕ", "varphi": "φ", "chi": "χ", "psi": "ψ", "omega": "ω",
    "Gamma": "Γ", "Delta": "Δ", "Theta": "Θ", "Lambda": "Λ", "Xi": "Ξ", "Pi": "Π",
    "Sigma": "Σ", "Upsilon": "Υ", "Phi": "Φ", "Psi": "Ψ", "Omega": "Ω",
    "partial": "∂", "nabla": "∇", "infty": "∞", "pm": "±", "mp": "∓",
    "times": "×", "cdot": "·", "div": "÷", "circ": "°", "deg": "°",
    "le": "≤", "leq": "≤", "ge": "≥", "geq": "≥", "neq": "≠", "ne": "≠",
    "approx": "≈", "equiv": "≡", "sim": "∼", "simeq": "≃", "propto": "∝",
    "ll": "≪", "gg": "≫", "in": "∈", "notin": "∉", "subset": "⊂", "subseteq": "⊆",
    "forall": "∀", "exists": "∃", "to": "→", "rightarrow": "→", "leftarrow": "←",
    "leftrightarrow": "↔", "Rightarrow": "⇒", "Leftarrow": "⇐", "Leftrightarrow": "⇔",
    "implies": "⇒", "impliedby": "⇐", "iff": "⇔", "mapsto": "↦",
    "dots": "…", "ldots": "…", "cdots": "⋯", "vdots": "⋮", "ddots": "⋱",
    "quad": "  ", "qquad": "    ", ",": " ", ";": " ", " ": " ", "!": "",
    "sum": "∑", "prod": "∏", "int": "∫", "oint": "∮",
    "Vert": "‖", "lVert": "‖", "rVert": "‖", "lvert": "|", "rvert": "|", "|": "‖",
    "mid": "|", "{": "{", "}": "}", "%": "%", "_": "_", "&": "&",
    "mathbb{R}": "ℝ", "mathbb{Z}": "ℤ", "mathbb{N}": "ℕ",
}

_MATH_FUNCS = {
    "sin", "cos", "tan", "cot", "sec", "csc", "arcsin", "arccos", "arctan", "atan2",
    "sinh", "cosh", "tanh", "exp", "ln", "log", "det", "dim", "ker", "min", "max",
    "arg", "sup", "inf", "lim", "diag", "sgn", "sign", "tr", "rank",
}

_ACCENT_CHARS = {
    "dot": "\u0307", "ddot": "\u0308", "dddot": "\u20DB", "hat": "\u0302",
    "bar": "\u0304", "overline": "\u0305", "tilde": "\u0303", "vec": "\u20D7",
}
_ACCENT_OMML = {"dot": "˙", "ddot": "¨", "hat": "^", "bar": "¯", "overline": "¯", "tilde": "~", "vec": "→"}


# =============================================================================
# Tiện ích XML tốc độ cao (prototype cache + thứ tự XSD ECMA-376)
# =============================================================================
_mk_oxml = _oxml_parser.makeelement
_W_R_TAG, _W_T_TAG, _W_BR_TAG, _W_TAB_TAG = qn("w:r"), qn("w:t"), qn("w:br"), qn("w:tab")
_W_TCW_TAG, _W_W_ATTR, _W_TYPE_ATTR = qn("w:tcW"), qn("w:w"), qn("w:type")
_RUN_SPLIT_RE = re.compile(r"(\n|\t)")
_RPR_PROTO_CACHE: dict[tuple, Any] = {}
_XML_PROTO_CACHE: dict[str, Any] = {}


def _get_rpr_proto(
    font_name: str = FONT_TEXT,
    size_pt: float | None = None,
    bold: bool | None = None,
    italic: bool | None = None,
    color: RGBColor | str | None = COLOR_BLACK,
    vert_align: str | None = None,
):
    """Tạo/lấy bản mẫu <w:rPr> đúng thứ tự XSD CT_RPr (bold/italic tri-state: True/False/None)."""
    color_hex = str(color) if color is not None else None
    sz_val = int(round(size_pt * 2)) if size_pt is not None else None
    key = (font_name, sz_val, bold, italic, color_hex, vert_align)
    proto = _RPR_PROTO_CACHE.get(key)
    if proto is None:
        parts = [f'<w:rFonts w:ascii="{font_name}" w:hAnsi="{font_name}" w:eastAsia="{font_name}" w:cs="{font_name}"/>']
        if bold is True:
            parts.append("<w:b/><w:bCs/>")
        elif bold is False:
            parts.append('<w:b w:val="0"/><w:bCs w:val="0"/>')
        if italic is True:
            parts.append("<w:i/><w:iCs/>")
        elif italic is False:
            parts.append('<w:i w:val="0"/><w:iCs w:val="0"/>')
        if color_hex is not None:
            parts.append(f'<w:color w:val="{color_hex}"/>')
        if sz_val is not None:
            parts.append(f'<w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/>')
        if vert_align is not None:
            parts.append(f'<w:vertAlign w:val="{vert_align}"/>')
        proto = parse_xml(f'<w:rPr {nsdecls("w")}>{"".join(parts)}</w:rPr>')
        _RPR_PROTO_CACHE[key] = proto
    return proto


def _add_styled_run(
    paragraph,
    text: str,
    font_name: str = FONT_TEXT,
    size_pt: float | None = None,
    bold: bool | None = None,
    italic: bool | None = None,
    color: RGBColor | str | None = COLOR_BLACK,
    vert_align: str | None = None,
) -> None:
    """Chèn <w:r> tốc độ cao từ prototype <w:rPr>, tách nguyên vẹn \\n -> <w:br/> và \\t -> <w:tab/>."""
    r = _mk_oxml(_W_R_TAG)
    r.append(copy.deepcopy(_get_rpr_proto(font_name, size_pt, bold, italic, color, vert_align)))
    if "\n" not in text and "\t" not in text and "\r" not in text:
        if text:
            t = _mk_oxml(_W_T_TAG)
            if text[0].isspace() or text[-1].isspace():
                t.set(_XML_SPACE_ATTR, "preserve")
            t.text = text
            r.append(t)
    else:
        for part in _RUN_SPLIT_RE.split(text.replace("\r\n", "\n").replace("\r", "\n")):
            if part == "\n":
                r.append(_mk_oxml(_W_BR_TAG))
            elif part == "\t":
                r.append(_mk_oxml(_W_TAB_TAG))
            elif part:
                t = _mk_oxml(_W_T_TAG)
                if part[0].isspace() or part[-1].isspace():
                    t.set(_XML_SPACE_ATTR, "preserve")
                t.text = part
                r.append(t)
    paragraph._p.append(r)


def _cached_xml(xml_str: str):
    proto = _XML_PROTO_CACHE.get(xml_str)
    if proto is None:
        proto = parse_xml(xml_str)
        _XML_PROTO_CACHE[xml_str] = proto
    return copy.deepcopy(proto)


_PPR_AFTER_OUTLINE_TAGS = ("w:divId", "w:cnfStyle", "w:rPr", "w:sectPr", "w:pPrChange")
_PPR_AFTER_PBDR_TAGS = (
    "w:shd", "w:tabs", "w:suppressAutoHyphens", "w:kinsoku", "w:wordWrap",
    "w:overflowPunct", "w:topLinePunct", "w:autoSpaceDE", "w:autoSpaceDN", "w:bidi",
    "w:adjustRightInd", "w:snapToGrid", "w:spacing", "w:ind", "w:contextualSpacing",
    "w:mirrorIndents", "w:suppressOverlap", "w:jc", "w:rPr",
)
_SECTPR_TAIL_TAGS = (
    "w:cols", "w:formProt", "w:vAlign", "w:noEndnote", "w:titlePg", "w:textDirection",
    "w:bidi", "w:rtlGutter", "w:docGrid", "w:printerSettings", "w:sectPrChange",
)
_TCPR_ORDER = ("w:tcW", "w:gridSpan", "w:hMerge", "w:vMerge", "w:tcBorders", "w:shd", "w:noWrap", "w:tcMar", "w:textDirection", "w:tcFitText", "w:vAlign")
_TBLPR_ORDER = ("w:tblStyle", "w:tblW", "w:jc", "w:tblCellSpacing", "w:tblInd", "w:tblBorders", "w:shd", "w:tblLayout", "w:tblCellMar", "w:tblLook")
_STYLE_AFTER_RPR_TAGS = ("w:tblPr", "w:trPr", "w:tcPr", "w:tblStylePr")
_A4_MARGINS_CM = (
    ("page_width", 21.0), ("page_height", 29.7), ("top_margin", 2.0), ("bottom_margin", 2.0),
    ("left_margin", 3.5), ("right_margin", 2.0), ("gutter", 0.0), ("header_distance", 1.27), ("footer_distance", 1.27),
)


def _replace_xml_child(parent, tag: str, new_el=None, before_tags: Sequence[str] = ()) -> None:
    """Xóa mọi phần tử con `tag` khỏi `parent` và chèn `new_el` đúng vị trí schema (nếu có)."""
    qtag = qn(tag)
    for old in parent.findall(qtag):
        parent.remove(old)
    if new_el is None:
        return
    for tag_name in before_tags:
        el = parent.find(qn(tag_name))
        if el is not None:
            el.addprevious(new_el)
            return
    parent.append(new_el)


def _set_style_font(style, name: str = FONT_TEXT, size_pt: float | None = None,
                    bold: bool | None = None, italic: bool | None = None,
                    color: RGBColor | None = COLOR_BLACK) -> None:
    _replace_xml_child(
        style._element, "w:rPr",
        copy.deepcopy(_get_rpr_proto(name, size_pt, bold, italic, color)),
        _STYLE_AFTER_RPR_TAGS,
    )


def _fmt_cell(
    cell,
    *,
    width_dxa: int | None = None,
    width_cm: float | None = None,
    borders_xml: str | None = None,
    fill: str | None = None,
    margins: tuple[int, int, int, int] | None = None,
    v_align: WD_ALIGN_VERTICAL | None = None,
) -> None:
    """Thiết lập độ rộng, viền, màu nền, đệm lề và căn dọc ô bảng đúng thứ tự XSD CT_TcPr."""
    tcPr = cell._tc.get_or_add_tcPr()
    dxa = int(width_dxa) if width_dxa is not None else (int(round(width_cm * _DXA_PER_CM)) if width_cm is not None else None)
    if dxa is not None:
        tcW = _mk_oxml(_W_TCW_TAG)
        tcW.set(_W_W_ATTR, str(dxa))
        tcW.set(_W_TYPE_ATTR, "dxa")
        _replace_xml_child(tcPr, "w:tcW", tcW, _TCPR_ORDER[1:])
    if borders_xml is not None:
        _replace_xml_child(tcPr, "w:tcBorders", _cached_xml(borders_xml), _TCPR_ORDER[5:])
    if fill is not None:
        _replace_xml_child(tcPr, "w:shd", _cached_xml(f'<w:shd {nsdecls("w")} w:val="clear" w:color="auto" w:fill="{fill}"/>'), _TCPR_ORDER[6:])
    if margins is not None:
        top, bottom, left, right = margins
        _replace_xml_child(
            tcPr, "w:tcMar",
            _cached_xml(
                f'<w:tcMar {nsdecls("w")}>'
                f'<w:top w:w="{top}" w:type="dxa"/><w:left w:w="{left}" w:type="dxa"/>'
                f'<w:bottom w:w="{bottom}" w:type="dxa"/><w:right w:w="{right}" w:type="dxa"/></w:tcMar>'
            ),
            _TCPR_ORDER[8:],
        )
    if v_align is not None:
        cell.vertical_alignment = v_align


def _set_table_borders(table, color: str = "CBD5E1", sz: int = 4, none: bool = False) -> None:
    attr = 'w:val="none" w:sz="0" w:space="0" w:color="auto"' if none else f'w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"'
    sides = "".join(f"<w:{s} {attr}/>" for s in ("top", "left", "bottom", "right", "insideH", "insideV"))
    _replace_xml_child(table._tbl.tblPr, "w:tblBorders", _cached_xml(f'<w:tblBorders {nsdecls("w")}>{sides}</w:tblBorders>'), _TBLPR_ORDER[6:])


def _set_table_fixed_layout(table, widths_cm: Sequence[float]) -> list[int]:
    table.autofit = False
    tblPr = table._tbl.tblPr
    raw_total = int(round(sum(widths_cm) * _DXA_PER_CM))
    total_dxa = min(raw_total, _MAX_CONTENT_DXA)
    scale = (total_dxa / raw_total) if (raw_total > 0 and raw_total > _MAX_CONTENT_DXA) else 1.0
    dxa_list = [max(1, int(round(w_cm * _DXA_PER_CM * scale))) for w_cm in widths_cm]
    if dxa_list:
        diff = total_dxa - sum(dxa_list)
        if diff != 0:
            max_i = max(range(len(dxa_list)), key=dxa_list.__getitem__)
            dxa_list[max_i] = max(1, dxa_list[max_i] + diff)
        total_dxa = sum(dxa_list)
    _replace_xml_child(tblPr, "w:tblW", parse_xml(f'<w:tblW {nsdecls("w")} w:w="{total_dxa}" w:type="dxa"/>'), _TBLPR_ORDER[2:])
    _replace_xml_child(tblPr, "w:tblLayout", _cached_xml(f'<w:tblLayout {nsdecls("w")} w:type="fixed"/>'), _TBLPR_ORDER[8:])
    tblGrid = table._tbl.tblGrid
    if tblGrid is not None:
        for old in list(tblGrid):
            tblGrid.remove(old)
        for dxa in dxa_list:
            gc = OxmlElement("w:gridCol")
            gc.set(_W_W_ATTR, str(dxa))
            tblGrid.append(gc)
    return dxa_list


def _ensure_tr_flag(row, tag: str) -> None:
    trPr = row._tr.get_or_add_trPr()
    if trPr.find(qn(tag)) is None:
        trPr.append(OxmlElement(tag))


def _add_bookmark_to_paragraph(paragraph, bookmark_id: int, bookmark_name: str) -> None:
    p = paragraph._p
    bm_start, bm_end = OxmlElement("w:bookmarkStart"), OxmlElement("w:bookmarkEnd")
    bm_start.set(qn("w:id"), str(bookmark_id))
    bm_start.set(qn("w:name"), bookmark_name)
    bm_end.set(qn("w:id"), str(bookmark_id))
    p.insert(1 if p.find(qn("w:pPr")) is not None else 0, bm_start)
    p.append(bm_end)


def _set_paragraph_outline_level(paragraph, level: int = 0) -> None:
    ol = OxmlElement("w:outlineLvl")
    ol.set(qn("w:val"), str(int(level)))
    _replace_xml_child(paragraph._p.get_or_add_pPr(), "w:outlineLvl", ol, _PPR_AFTER_OUTLINE_TAGS)


def _set_section_pg_num_type(section, fmt: str = "decimal", start: int | None = None) -> None:
    el = OxmlElement("w:pgNumType")
    el.set(qn("w:fmt"), fmt)
    if start is not None:
        el.set(qn("w:start"), str(int(start)))
    _replace_xml_child(section._sectPr, "w:pgNumType", el, _SECTPR_TAIL_TAGS)


def _set_section_a4_margins(section) -> None:
    for attr, val in _A4_MARGINS_CM:
        setattr(section, attr, Cm(val))


def _enable_update_fields_on_open(doc: Document) -> None:
    settings = doc.settings.element
    uf = settings.find(qn("w:updateFields"))
    if uf is None:
        uf = OxmlElement("w:updateFields")
        settings.append(uf)
    uf.set(qn("w:val"), "true")


def ensure_docx_update_fields(docx_path: str | Path) -> bool:
    """Bảo đảm <w:updateFields w:val="true"/> và w:fmt="decimal" trên pgNumType sau khi Word COM Save."""
    target = Path(docx_path)
    tmp_path = target.with_suffix(target.suffix + ".uf_tmp")
    updated = False
    uf_tag, val_attr = f"{{{W_NS}}}updateFields", f"{{{W_NS}}}val"
    pg_tag, fmt_attr = f"{{{W_NS}}}pgNumType", f"{{{W_NS}}}fmt"
    with zipfile.ZipFile(target, "r") as zin, zipfile.ZipFile(tmp_path, "w") as zout:
        for info in zin.infolist():
            data = zin.read(info.filename)
            if info.filename == "word/settings.xml":
                root = _lxml_etree.fromstring(data)
                uf = root.find(uf_tag)
                if uf is None:
                    uf = _lxml_etree.SubElement(root, uf_tag)
                if uf.get(val_attr) != "true":
                    uf.set(val_attr, "true")
                    updated = True
                data = _lxml_etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True)
            elif info.filename == "word/document.xml":
                root = _lxml_etree.fromstring(data)
                doc_changed = False
                for pg in root.findall(f".//{pg_tag}"):
                    if pg.get(fmt_attr) is None:
                        pg.set(fmt_attr, "decimal")
                        doc_changed = True
                if doc_changed:
                    updated = True
                    data = _lxml_etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True)
            zout.writestr(info, data)
    os.replace(tmp_path, target)
    return updated


# =============================================================================
# Bộ chuyển đổi LaTeX -> OMML (<m:oMath>) native của Microsoft Word
# =============================================================================
def _m_el(tag: str, *children, **attrs):
    el = OxmlElement(f"m:{tag}")
    for k, v in attrs.items():
        el.set(qn(f"m:{k}"), str(v))
    for ch in children:
        if ch is not None:
            el.append(ch)
    return el


def _m_delim(beg: str, end: str, children):
    return _m_el("d", _m_el("dPr", _m_el("begChr", val=beg), _m_el("endChr", val=end)), _m_el("e", *children))


def _omml_run(text: str, italic: bool | None = None, bold: bool = False,
              size_pt: float = 12.0, normal_text: bool = False):
    mrPr = None
    if normal_text or italic is False or bold:
        sty = "bi" if (bold and italic) else ("b" if bold else ("p" if (not normal_text and italic is False) else None))
        mrPr = _m_el("rPr", _m_el("nor") if normal_text else None, _m_el("sty", val=sty) if sty else None)
    wrPr = copy.deepcopy(_get_rpr_proto(
        FONT_MATH, size_pt=size_pt,
        bold=True if bold else None, italic=True if italic is True else None, color=COLOR_BLACK,
    ))
    mt = _m_el("t")
    mt.set(_XML_SPACE_ATTR, "preserve")
    mt.text = text
    return _m_el("r", mrPr, wrPr, mt)


_OMML_SKIP = object()
_OMML_NORMAL_TEXT_CMDS = frozenset({"text", "textrm", "texttt", "mathsf"})
_OMML_TEXT_CMDS = _OMML_NORMAL_TEXT_CMDS | frozenset({"mathrm", "operatorname"})
_OMML_BIG_CMDS = frozenset({
    "big", "Big", "bigg", "Bigg", "bigl", "bigr", "Bigl", "Bigr",
    "biggl", "biggr", "Biggl", "Biggr", "bigm", "Bigm", "biggm", "Biggm",
})
_MATRIX_DELIMS = {
    "bmatrix": ("[", "]"), "pmatrix": ("(", ")"), "vmatrix": ("|", "|"),
    "Vmatrix": ("‖", "‖"), "Bmatrix": ("{", "}"), "cases": ("{", ""),
}
_OMML_EXPECT_OP_CMDS = frozenset({
    "pm", "mp", "times", "cdot", "div", "partial", "nabla", "forall", "exists",
    "le", "leq", "ge", "geq", "neq", "ne", "approx", "equiv", "sim", "simeq", "propto",
    "ll", "gg", "in", "notin", "subset", "subseteq", "mid",
    "to", "rightarrow", "leftarrow", "leftrightarrow",
    "Rightarrow", "Leftarrow", "Leftrightarrow", "implies", "impliedby", "iff", "mapsto",
    "quad", "qquad", ",", ";", " ", "{", "lvert", "lVert",
})
_OMML_KEEP_STATE_CMDS = frozenset({"|", "Vert"})
_OMML_PUNCT_THIN_RE = re.compile(r"([,;])(?:[ \t]*\\[,;])+[ \t]*")
_OMML_REL_LEFT_THIN_RE = re.compile(r"(?:[ \t]*\\[,;])+[ \t]*([=<>])")
_OMML_REL_RIGHT_THIN_RE = re.compile(r"([=<>])(?:[ \t]*\\[,;])+[ \t]*")
_OMML_DUP_THIN_RE = re.compile(r"(?:\\[,;][ \t]*){2,}")
_OMML_ENV_TAG_RE = re.compile(r"\\(?:begin|end)\{[^}]+\}")
_OMML_BRACE_CMD_RE = re.compile(r"\\(?:under|over)brace\s*\{")


class _LatexToOmmlParser:
    """Bộ phân tích đệ quy nhẹ chuyển công thức LaTeX sang Word OMML (<m:oMath>)."""

    def __init__(self, expr: str, size_pt: float = 12.0):
        s = _OMML_PUNCT_THIN_RE.sub(r"\1 ", expr.strip())
        s = _OMML_REL_LEFT_THIN_RE.sub(r" \1", s)
        s = _OMML_REL_RIGHT_THIN_RE.sub(r"\1 ", s)
        self.s = _OMML_DUP_THIN_RE.sub(r"\\; ", s)
        self.n, self.i, self.size_pt, self._expect_operand = len(self.s), 0, size_pt, True

    def _skip_ws(self) -> None:
        while self.i < self.n and self.s[self.i] in " \t\r\n":
            self.i += 1

    def _read_braced(self) -> str:
        self._skip_ws()
        if self.i >= self.n:
            return ""
        if self.s[self.i] != "{":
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
        close_idx = _find_matching_brace(self.s, self.i)
        start = self.i + 1
        if close_idx == -1:
            self.i = self.n
            return self.s[start:]
        self.i = close_idx + 1
        return self.s[start:close_idx]

    def _read_optional_bracket(self) -> str | None:
        self._skip_ws()
        if self.i >= self.n or self.s[self.i] != "[":
            return None
        start, depth = self.i + 1, 0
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

    def _append_subexpr(self, parent, sub: str) -> None:
        for child in self._parse_subexpr_elements(sub):
            parent.append(child)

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
        depth, start = 0, self.i
        while self.i < self.n:
            if self.s.startswith("\\left", self.i):
                depth += 1
                self.i += 5
            elif self.s.startswith("\\right", self.i):
                if depth == 0:
                    inner = self.s[start:self.i]
                    self.i += 6
                    return self._parse_subexpr_elements(inner), self._read_delim_char()
                depth -= 1
                self.i += 6
            else:
                self.i += 1
        return self._parse_subexpr_elements(self.s[start:]), ""

    def _read_scripts(self) -> tuple[str | None, str | None]:
        sub_s = sup_s = None
        while True:
            self._skip_ws()
            if self.i < self.n and self.s[self.i] == "_" and sub_s is None:
                self.i += 1
                sub_s = self._read_braced()
            elif self.i < self.n and self.s[self.i] == "^" and sup_s is None:
                self.i += 1
                sup_s = self._read_braced()
            else:
                return sub_s, sup_s

    def _parse_matrix(self, env_name: str):
        end_tag = f"\\end{{{env_name}}}"
        pos = self.s.find(end_tag, self.i)
        body = self.s[self.i:pos] if pos != -1 else self.s[self.i:]
        self.i = (pos + len(end_tag)) if pos != -1 else self.n
        m_el = _m_el("m")
        for r_str in (r.strip() for r in body.split(r"\\") if r.strip()):
            mr = _m_el("mr")
            for c_str in (c.strip() for c in r_str.split("&")):
                me = _m_el("e")
                self._append_subexpr(me, c_str)
                mr.append(me)
            m_el.append(mr)
        return _m_delim(*_MATRIX_DELIMS[env_name], (m_el,)) if env_name in _MATRIX_DELIMS else m_el

    def _parse_atom(self):
        self._skip_ws()
        if self.i >= self.n:
            return None
        ch = self.s[self.i]

        if ch == "{":
            inner = self._read_braced()
            if inner.strip() == ",":
                self._expect_operand = True
                return _omml_run(",", italic=False, normal_text=True, size_pt=self.size_pt)
            children = self._parse_subexpr_elements(inner)
            if children:
                self._expect_operand = False
            return children[0] if len(children) == 1 else children

        if ch == "\\":
            self.i += 1
            if self.i >= self.n:
                return None
            if not self.s[self.i].isalpha():
                sym = self.s[self.i]
                self.i += 1
                mapped = _LATEX_SYMBOLS.get(sym, sym)
                if not mapped:
                    return _OMML_SKIP
                if sym in _OMML_EXPECT_OP_CMDS:
                    self._expect_operand = True
                elif sym not in _OMML_KEEP_STATE_CMDS:
                    self._expect_operand = False
                return _omml_run(mapped, italic=False, size_pt=self.size_pt)
            start = self.i
            while self.i < self.n and self.s[self.i].isalpha():
                self.i += 1
            cmd = self.s[start:self.i]

            if cmd in ("frac", "dfrac", "tfrac"):
                num, den = _m_el("num"), _m_el("den")
                self._append_subexpr(num, self._read_braced())
                self._append_subexpr(den, self._read_braced())
                self._expect_operand = False
                return _m_el("f", num, den)
            if cmd == "sqrt":
                deg_s, rad_s = self._read_optional_bracket(), self._read_braced()
                deg, e = _m_el("deg"), _m_el("e")
                if deg_s:
                    self._append_subexpr(deg, deg_s)
                self._append_subexpr(e, rad_s)
                self._expect_operand = False
                return _m_el("rad", _m_el("radPr", _m_el("degHide", val="1") if not deg_s else None), deg, e)
            if cmd in _ACCENT_OMML:
                e = _m_el("e")
                self._append_subexpr(e, self._read_braced())
                self._expect_operand = False
                return _m_el("acc", _m_el("accPr", _m_el("chr", val=_ACCENT_OMML[cmd])), e)
            if cmd in _OMML_TEXT_CMDS:
                arg_s = self._read_braced().replace("{,}", ",").replace("\\_", "_").replace("\\%", "%").replace("\\&", "&")
                self._expect_operand = False
                return _omml_run(arg_s, italic=False, size_pt=self.size_pt, normal_text=(cmd in _OMML_NORMAL_TEXT_CMDS))
            if cmd in _OMML_BIG_CMDS:
                return _OMML_SKIP
            if cmd in ("underbrace", "overbrace"):
                base_elems = self._parse_subexpr_elements(self._read_braced()) or [_omml_run(" ", italic=False, size_pt=self.size_pt)]
                is_under = cmd == "underbrace"
                grp = _m_el(
                    "groupChr",
                    _m_el("groupChrPr", _m_el("chr", val="\u23df" if is_under else "\u23de"),
                          _m_el("pos", val="bot" if is_under else "top"), _m_el("vertJc", val="top" if is_under else "bot")),
                    _m_el("e", *base_elems),
                )
                self._skip_ws()
                self._expect_operand = False
                if self.i < self.n and self.s[self.i] == ("_" if is_under else "^"):
                    self.i += 1
                    if label_elems := self._parse_subexpr_elements(self._read_braced()):
                        return _m_el("limLow" if is_under else "limUpp", _m_el("e", grp), _m_el("lim", *label_elems))
                return grp
            if cmd in ("mathbf", "boldsymbol", "bm", "textbf"):
                self._expect_operand = False
                return _omml_run(_latex_plain_to_unicode(self._read_braced()), italic=(cmd in ("boldsymbol", "bm")), bold=True, size_pt=self.size_pt)
            if cmd == "mathbb":
                arg_s = self._read_braced()
                self._expect_operand = False
                return _omml_run(_LATEX_SYMBOLS.get(f"mathbb{{{arg_s}}}", arg_s), italic=False, size_pt=self.size_pt)
            if cmd == "left":
                open_ch = self._read_delim_char()
                inner_elems, close_ch = self._parse_until_right()
                self._expect_operand = False
                return _m_delim(open_ch, close_ch, inner_elems)
            if cmd == "begin":
                res = self._parse_matrix(self._read_braced())
                self._expect_operand = False
                return res
            if cmd in ("sum", "prod", "int", "oint"):
                sub_s, sup_s = self._read_scripts()
                naryPr = _m_el(
                    "naryPr", _m_el("chr", val=_LATEX_SYMBOLS[cmd]),
                    _m_el("limLoc", val="undOvr" if cmd in ("sum", "prod") else "subSup"),
                    _m_el("subHide", val="1") if sub_s is None else None,
                    _m_el("supHide", val="1") if sup_s is None else None,
                )
                sub_el, sup_el, e = _m_el("sub"), _m_el("sup"), _m_el("e")
                if sub_s:
                    self._append_subexpr(sub_el, sub_s)
                if sup_s:
                    self._append_subexpr(sup_el, sup_s)
                self._expect_operand = True
                while (nxt := self._parse_atom_with_scripts()) is _OMML_SKIP:
                    pass
                if nxt is not None:
                    for c in (nxt if isinstance(nxt, list) else [nxt]):
                        e.append(c)
                else:
                    self._expect_operand = False
                return _m_el("nary", naryPr, sub_el, sup_el, e)
            if cmd in _MATH_FUNCS:
                self._expect_operand = True
                return _omml_run(cmd, italic=False, size_pt=self.size_pt)
            if cmd in _LATEX_SYMBOLS:
                txt = _LATEX_SYMBOLS[cmd]
                if not txt:
                    return _OMML_SKIP
                if cmd in _OMML_EXPECT_OP_CMDS:
                    self._expect_operand = True
                elif cmd not in _OMML_KEEP_STATE_CMDS:
                    self._expect_operand = False
                is_greek_lower = len(txt) == 1 and ("\u03B1" <= txt <= "\u03C9" or txt in "ϑϕφ")
                return _omml_run(txt, italic=is_greek_lower, size_pt=self.size_pt)
            self._expect_operand = False
            return _omml_run(cmd, italic=False, size_pt=self.size_pt)

        if ch.isdigit():
            parts: list[str] = []
            while self.i < self.n:
                if self.s[self.i].isdigit():
                    parts.append(self.s[self.i])
                    self.i += 1
                elif self.s[self.i] == "." and self.i + 1 < self.n and self.s[self.i + 1].isdigit():
                    parts.append(".")
                    self.i += 1
                elif self.s.startswith("{,}", self.i) and self.i + 3 < self.n and self.s[self.i + 3].isdigit():
                    parts.append(",")
                    self.i += 3
                else:
                    break
            self._expect_operand = False
            return _omml_run("".join(parts), italic=False, size_pt=self.size_pt)

        if ch in "+-=<>*/()[]|,;:!":
            self.i += 1
            op = "−" if ch == "-" else ch
            if ch in "+-":
                pad = op if self._expect_operand else f" {op} "
                self._expect_operand = True
            else:
                pad = f" {op} " if ch in "=<>" else (f"{op} " if ch in ",;" else op)
                if ch in "([,;=<>*/:":
                    self._expect_operand = True
                elif ch in ")]!":
                    self._expect_operand = False
            return _omml_run(pad, italic=False, size_pt=self.size_pt)

        if ch == "'":
            start = self.i
            while self.i < self.n and self.s[self.i] == "'":
                self.i += 1
            self._expect_operand = False
            return _omml_run("′" * (self.i - start), italic=False, size_pt=self.size_pt)

        self.i += 1
        self._expect_operand = False
        return _omml_run(ch, italic=True, size_pt=self.size_pt)

    def _parse_atom_with_scripts(self):
        base = self._parse_atom()
        if base is None or base is _OMML_SKIP:
            return base
        sub_s, sup_s = self._read_scripts()
        if sub_s is None and sup_s is None:
            return base
        tag = "sSubSup" if (sub_s is not None and sup_s is not None) else ("sSub" if sub_s is not None else "sSup")
        parts = [_m_el("e", *(base if isinstance(base, list) else [base]))]
        for part_tag, part_s in (("sub", sub_s), ("sup", sup_s)):
            if part_s is not None:
                part_el = _m_el(part_tag)
                self._append_subexpr(part_el, part_s)
                parts.append(part_el)
        self._expect_operand = False
        return _m_el(tag, *parts)

    def parse_sequence(self) -> list:
        out: list = []
        while self.i < self.n:
            self._skip_ws()
            if self.i >= self.n:
                break
            item = self._parse_atom_with_scripts()
            if item is None:
                break
            if item is _OMML_SKIP:
                continue
            out.extend(item) if isinstance(item, list) else out.append(item)
        return out


def _estimate_omml_line_chars(expr: str) -> int:
    """Ước lượng số ký tự hiển thị của dòng dài nhất trong công thức LaTeX (tách \\\\, lấy max(num, den) cho \\frac)."""
    def _collapse_pair(t: str, cmd_re: re.Pattern, expect_script: bool = False) -> str:
        for _ in range(4):
            m = cmd_re.search(t)
            if not m:
                break
            o1 = m.end() - 1
            c1 = _find_matching_brace(t, o1)
            if c1 == -1:
                break
            j = c1 + 1
            while j < len(t) and t[j] in " \t":
                j += 1
            if expect_script:
                if j >= len(t) or t[j] not in "_^":
                    t = t[:m.start()] + t[o1 + 1 : c1] + t[c1 + 1 :]
                    continue
                j += 1
                while j < len(t) and t[j] in " \t":
                    j += 1
            if j >= len(t) or t[j] != "{":
                break
            c2 = _find_matching_brace(t, j)
            if c2 == -1:
                break
            a, b = t[o1 + 1 : c1], t[j + 1 : c2]
            pick = a if _estimate_omml_line_chars(a) >= _estimate_omml_line_chars(b) else b
            t = t[:m.start()] + pick + t[c2 + 1 :]
        return t

    cleaned = _OMML_ENV_TAG_RE.sub(" ", expr)
    best = 0
    for line in cleaned.split(r"\\"):
        ln = _collapse_pair(_collapse_pair(line, _FRAC_CMD_RE), _OMML_BRACE_CMD_RE, expect_script=True)
        ln = _strip_latex_wrapper_cmds(ln)
        ln = _LEFT_RIGHT_DELIM_RE.sub(lambda m: "" if m.group(2) == "." else m.group(2), ln)
        ln = _BIG_DELIM_CMD_RE.sub("", ln)
        ln = _LATEX_ALPHA_CMD_RE.sub(
            lambda m: _LATEX_SYMBOLS.get(m.group(1), m.group(1) if m.group(1) in _MATH_FUNCS else "X"), ln
        )
        ln = re.sub(r"\\[,;!]|[{}^_]", "", ln)
        ln = re.sub(r"\s+", " ", ln).strip()
        if len(ln) > best:
            best = len(ln)
    return best


def latex_to_omml_para(expr: str, size_pt: float = 12.0):
    """Tạo phần tử XML <m:oMathPara><m:oMath>...</m:oMath></m:oMathPara> từ biểu thức LaTeX."""
    return _m_el(
        "oMathPara",
        _m_el("oMathParaPr", _m_el("jc", val="center")),
        _m_el("oMath", *_LatexToOmmlParser(expr, size_pt=size_pt).parse_sequence()),
    )


_P_OPEN, _P_CLOSE = "\uE001", "\uE002"

_UNICODE_SUB_SRC = "0123456789+-=()aeoxhklmnpstijr"
_UNICODE_SUB_DST = "₀₁₂₃₄₅₆₇₈₉₊₋₌₍₎ₐₑₒₓₕₖₗₘₙₚₛₜᵢⱼᵣ"
_UNICODE_SUB_MAP, _UNICODE_SUB_SET = str.maketrans(_UNICODE_SUB_SRC, _UNICODE_SUB_DST), frozenset(_UNICODE_SUB_SRC)

_UNICODE_SUP_SRC = "0123456789+-=()in"
_UNICODE_SUP_DST = "⁰¹²³⁴⁵⁶⁷⁸⁹⁺⁻⁼⁽⁾ⁱⁿ"
_UNICODE_SUP_MAP, _UNICODE_SUP_SET = str.maketrans(_UNICODE_SUP_SRC, _UNICODE_SUP_DST), frozenset(_UNICODE_SUP_SRC)

_BIG_DELIM_CMD_RE = re.compile(r"\\(?:[Bb]igg?[lrm]?)(?![A-Za-z])[ \t]*")
_NEG_THIN_SPACE_RE = re.compile(r"([ \t]*)\\!([ \t]*)")
_PUNCT_THIN_SPACE_RE = re.compile(r"([,;])(?:[ \t]*\\[,;])+[ \t]*")
_SI_MICRO_RE = re.compile(r"\u03bc(?=(?:rad|N·m|Nm|Hz|s|m|g|A|V|W|F|H|Ω)(?![A-Za-zÀ-ỹ]))")
_LATEX_WRAPPER_CMDS_RE = re.compile(r"\\(?:text|mathrm|textrm|textbf|textit|texttt|mathsf|mathit|mathbf|boldsymbol|bm|operatorname)\s*\{")
_MATH_FUNCS_RE = re.compile(r"\\(" + "|".join(sorted(_MATH_FUNCS, key=len, reverse=True)) + r")(?![A-Za-z])")
_FRAC_CMD_RE = re.compile(r"\\(?:d|t)?frac\s*\{")
_SQRT_CMD_RE = re.compile(r"\\sqrt(?:\s*\[[^\]]*\])?\s*\{")
_ACCENT_NAMES_PAT = "|".join(sorted(_ACCENT_CHARS, key=len, reverse=True))
_ACCENT_BRACED_RE = re.compile(rf"\\({_ACCENT_NAMES_PAT})\s*\{{")
_ACCENT_UNBRACED_RE = re.compile(rf"\\({_ACCENT_NAMES_PAT})\s+([A-Za-z\u0370-\u03FF])")
_DEC_COMMA_RE = re.compile(r"\{\s*,\s*\}")
_DEG_BRACED_RE = re.compile(r"\^\s*\{\s*\\circ\s*\}")
_DEG_BARE_RE = re.compile(r"\^\s*\\circ\b")
_LEFT_RIGHT_DELIM_RE = re.compile(r"\\(left|right)\s*([()\[\]|.])")
_LEFT_RIGHT_NORM_RE = re.compile(r"\\(left|right)\\\|")
_LATEX_ALPHA_CMD_RE = re.compile(r"\\([A-Za-z]+)")
_MATHBB_CMD_RE = re.compile(r"\\mathbb\{([A-Z])\}")
_LATEX_ANY_SYM_RE = re.compile(r"\\([A-Za-z]+|[,;!|{}%_& ])")
_INLINE_MATH_SCRIPT_RE = re.compile(
    rf"([_^])(?:{_P_OPEN}([^{_P_OPEN}{_P_CLOSE}]+){_P_CLOSE}|\(([^()]+)\)|([A-Za-z0-9α-ωΑ-Ω∞±−\-+*′]))"
)
_INLINE_MD_MATH_RE = re.compile(r"\$(?!\$)(.+?)(?<!\$)\$")
_INLINE_MD_STRIP_PATTERNS = (
    re.compile(r"\*\*\*(?!\*)(.+?)(?<!\*)\*\*\*(?!\*)"),
    re.compile(r"\*\*(?!\*)(.+?)\*\*(?!\*)"),
    re.compile(r"`([^`]+)`"),
    re.compile(r"\*(?!\s)(.+?)(?<!\s)\*"),
)
_HTML_BR_RE = re.compile(r"<br\s*/?>", re.I)
_RICH_TEXT_RE = re.compile(
    r"(\$(?!\$)(.+?)(?<!\$)\$"
    r"|\*\*\*(?!\*)(.+?)(?<!\*)\*\*\*(?!\*)"
    r"|\*\*(?!\*)(.+?)\*\*(?!\*)"
    r"|`([^`]+)`"
    r"|\*(?!\s)(.+?)(?<!\s)\*)"
)
_CELL_SPLIT_RE = re.compile(r"<br\s*/?>|\n", re.I)
_UNBREAKABLE_SPLIT_RE = re.compile(r"(?<=[^ \t\d(][\-–—])")
_SOFT_BREAK_TOK_RE = re.compile(r"\S{21,}")
_HEX_RUN_RE = re.compile(r"[0-9A-Fa-f]{16,}")
_SOFT_BREAK_INS_RE = re.compile(r"([/_])(?![\u200b)\]\}>,.;:\"'”’]|$)")


def _insert_soft_breaks(text: str) -> str:
    """Chèn mềm \\u200b sau '/' và '_' trong token dài >20 ký tự (loại trừ URL, hex/SHA-256, đơn vị ngắn)."""
    if len(text) <= 20 or ("/" not in text and "_" not in text):
        return text

    def _repl(m: re.Match) -> str:
        tok = m.group(0)
        low = tok.lower()
        if "http://" in low or "https://" in low or "file://" in low or _HEX_RUN_RE.search(tok):
            return tok
        return _SOFT_BREAK_INS_RE.sub("\\1\u200b", tok)

    return _SOFT_BREAK_TOK_RE.sub(_repl, text)


def _find_matching_brace(s: str, open_idx: int) -> int:
    """Tìm vị trí '}' đóng khớp với '{' tại open_idx (bỏ qua escape \\{, \\}); trả -1 nếu lệch ngoặc."""
    depth, j, n = 0, open_idx, len(s)
    while j < n:
        ch = s[j]
        if ch == "\\" and j + 1 < n:
            j += 2
            continue
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return j
        j += 1
    return -1


def _replace_braced_cmd(s: str, cmd_re: re.Pattern, transform, max_passes: int = 4,
                        strip_unclosed: bool = False, post_pass=None) -> str:
    for _ in range(max_passes):
        out, pos, changed = [], 0, False
        while pos < len(s):
            m = cmd_re.search(s, pos)
            if not m:
                out.append(s[pos:])
                break
            open_idx = m.end() - 1
            close_idx = _find_matching_brace(s, open_idx)
            if close_idx == -1:
                out.append(s[pos : (m.start() if strip_unclosed else m.end())])
                pos = (open_idx + 1) if strip_unclosed else m.end()
                changed = changed or strip_unclosed
                continue
            out.append(s[pos : m.start()])
            out.append(transform(m, s[open_idx + 1 : close_idx]))
            pos = close_idx + 1
            changed = True
        s_next = "".join(out)
        if post_pass is not None:
            s_next = post_pass(s_next)
            changed = changed or (s_next != s)
        s = s_next
        if not changed:
            break
    return s


def _strip_latex_wrapper_cmds(s: str) -> str:
    return _replace_braced_cmd(s, _LATEX_WRAPPER_CMDS_RE, lambda _m, inner: inner, max_passes=32, strip_unclosed=True)


def _protect_script_groups(s: str) -> str:
    """Bảo toàn mọi nhóm _{...} / ^{...} bậc ngoài cùng bằng cặp sentinel PUA (\\uE001..\\uE002)."""
    out, i, n = [], 0, len(s)
    while i < n:
        ch = s[i]
        if ch == "\\" and i + 1 < n:
            out.append(s[i : i + 2])
            i += 2
            continue
        if ch in ("_", "^"):
            j = i + 1
            while j < n and s[j] in " \t":
                j += 1
            if j < n and s[j] == "{" and (close_idx := _find_matching_brace(s, j)) != -1:
                if inner_clean := _latex_plain_to_unicode(s[j + 1 : close_idx], preserve_script_groups=False, _force_clean_scripts=True):
                    out.append(f"{ch}{_P_OPEN}{inner_clean}{_P_CLOSE}")
                i = close_idx + 1
                continue
        out.append(ch)
        i += 1
    return "".join(out)


def _replace_fracs_balanced(s: str) -> str:
    for _ in range(4):
        if not _FRAC_CMD_RE.search(s):
            break
        out, pos, changed = [], 0, False
        while pos < len(s):
            m = _FRAC_CMD_RE.search(s, pos)
            if not m:
                out.append(s[pos:])
                break
            o1 = m.end() - 1
            c1 = _find_matching_brace(s, o1)
            if c1 == -1:
                out.append(s[pos : m.end()])
                pos = m.end()
                continue
            j = c1 + 1
            while j < len(s) and s[j] in " \t":
                j += 1
            c2 = _find_matching_brace(s, j) if (j < len(s) and s[j] == "{") else -1
            if c2 == -1:
                nxt = (j + 1) if (j < len(s) and s[j] == "{") else (c1 + 1)
                out.append(s[pos:nxt])
                pos = nxt
                continue
            out.append(s[pos : m.start()])
            out.append(f"({s[o1 + 1 : c1]})/({s[j + 1 : c2]})")
            pos, changed = c2 + 1, True
        s = "".join(out)
        if not changed:
            break
    return s


def _replace_sqrts_balanced(s: str) -> str:
    return _replace_braced_cmd(s, _SQRT_CMD_RE, lambda _m, inner: f"√({inner})", max_passes=4)


def _apply_accent_unicode(cmd: str, inner: str) -> str:
    if cmd in ("overline", "bar") and sum(not unicodedata.combining(c) for c in inner) > 1:
        return "".join((c + "\u0305") if c.isalnum() else c for c in inner)
    return inner + _ACCENT_CHARS[cmd]


def _replace_accents_balanced(s: str, max_passes: int = 3) -> str:
    def _xf(m, inner: str) -> str:
        if _ACCENT_BRACED_RE.search(inner) or _ACCENT_UNBRACED_RE.search(inner):
            inner = _replace_accents_balanced(inner, max_passes=max(1, max_passes - 1))
        return _apply_accent_unicode(m.group(1), inner)

    return _replace_braced_cmd(
        s, _ACCENT_BRACED_RE, _xf, max_passes=max_passes,
        post_pass=lambda t: _ACCENT_UNBRACED_RE.sub(lambda um: _apply_accent_unicode(um.group(1), um.group(2)), t),
    )


def _map_script_char(ch: str, is_sup: bool) -> str | None:
    if ch == "−":
        ch = "-"
    if is_sup:
        return ch.translate(_UNICODE_SUP_MAP) if ch in _UNICODE_SUP_SET else None
    key = ch.lower() if "A" <= ch <= "Z" else ch
    return key.translate(_UNICODE_SUB_MAP) if key in _UNICODE_SUB_SET else None


def _map_script_group(inner: str, is_sup: bool) -> str | None:
    if not inner:
        return None
    mapped, has_alnum = [], False
    for k, c in enumerate(inner):
        if c == "\\" and k + 1 < len(inner):
            return None
        if c in _SUB_SUP_CHARS or c in ", ":
            mapped.append(c)
        else:
            mc = _map_script_char(c, is_sup=is_sup)
            if mc is None:
                return None
            has_alnum = has_alnum or c.isalnum()
            mapped.append(mc)
    return "".join(mapped) if (has_alnum or all(c not in ", " for c in inner)) else None


def _convert_scripts_to_unicode(s: str, force_clean: bool = False) -> str:
    out, i, n = [], 0, len(s)
    while i < n:
        ch = s[i]
        if ch == "\\" and i + 1 < n:
            out.append(s[i : i + 2])
            i += 2
            continue
        if ch in ("_", "^"):
            is_sup, j = (ch == "^"), i + 1
            while j < n and s[j] in " \t":
                j += 1
            if j >= n:
                if not force_clean:
                    out.append(ch)
                i += 1
                continue
            if s[j] == "{" and (close_idx := _find_matching_brace(s, j)) != -1:
                inner = _convert_scripts_to_unicode(s[j + 1 : close_idx], force_clean=force_clean)
                mapped = _map_script_group(inner, is_sup)
                out.append(mapped if mapped is not None else (inner if force_clean else f"{ch}{{{inner}}}"))
                i = close_idx + 1
                continue
            if s[j] == "\\" and j + 1 < n:
                out.append(s[j : j + 2] if force_clean else ch + s[j : j + 2])
                i = j + 2
                continue
            c = s[j]
            mc = None if (j + 1 < n and unicodedata.combining(s[j + 1])) else _map_script_char(c, is_sup=is_sup)
            out.append(mc if mc is not None else (c if force_clean else ch + c))
            i = j + 1
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def _latex_plain_to_unicode(expr: str, preserve_script_groups: bool = False, _force_clean_scripts: bool = False) -> str:
    """Chuyển chuỗi LaTeX đơn giản sang Unicode sạch cho văn bản inline."""
    s = _DEC_COMMA_RE.sub(",", expr.strip())
    s = _PUNCT_THIN_SPACE_RE.sub(r"\1 ", s)
    s = _DEG_BARE_RE.sub("°", _DEG_BRACED_RE.sub("°", s))
    s = _LEFT_RIGHT_DELIM_RE.sub(lambda m: "" if m.group(2) == "." else m.group(2), s)
    s = _BIG_DELIM_CMD_RE.sub("", _LEFT_RIGHT_NORM_RE.sub("‖", s))
    s = _NEG_THIN_SPACE_RE.sub(lambda m: " " if (m.group(1) and m.group(2)) else "", s)
    if preserve_script_groups:
        s = _protect_script_groups(s)
    s = _MATH_FUNCS_RE.sub(lambda m: m.group(1), s)
    s = _LATEX_ALPHA_CMD_RE.sub(lambda m: _LATEX_SYMBOLS.get(m.group(1), m.group(0)), s)
    s = _strip_latex_wrapper_cmds(s)
    s = _replace_accents_balanced(_replace_sqrts_balanced(_replace_fracs_balanced(s)), max_passes=3)
    s = _MATH_FUNCS_RE.sub(lambda m: m.group(1), _MATHBB_CMD_RE.sub(lambda m: _LATEX_SYMBOLS.get(f"mathbb{{{m.group(1)}}}", m.group(1)), s))
    if not preserve_script_groups:
        s = _convert_scripts_to_unicode(s, force_clean=_force_clean_scripts)
    s = _LATEX_ANY_SYM_RE.sub(lambda m: _LATEX_SYMBOLS.get(m.group(1), m.group(1)), s)
    return _SI_MICRO_RE.sub("\u00b5", s.replace("{", "").replace("}", "").replace("^°", "°"))


def _append_math_inline_runs(paragraph, math_expr: str, size_pt: float, base_bold: bool,
                             color: RGBColor = COLOR_BLACK) -> None:
    """Chèn công thức inline $...$ với chỉ số trên/dưới Word native (KHÔNG chèn \\u200b)."""
    clean = _latex_plain_to_unicode(math_expr, preserve_script_groups=True)
    pos = 0
    for m in _INLINE_MATH_SCRIPT_RE.finditer(clean):
        if m.start() > pos and (seg := clean[pos : m.start()].replace(_P_OPEN, "").replace(_P_CLOSE, "")):
            _add_styled_run(paragraph, seg, FONT_TEXT, size_pt, base_bold, False, color)
        raw_sc = m.group(2) if m.group(2) is not None else (m.group(3) if m.group(3) is not None else m.group(4))
        if script_txt := raw_sc.replace(_P_OPEN, "").replace(_P_CLOSE, ""):
            _add_styled_run(paragraph, script_txt, FONT_TEXT, size_pt, base_bold, False, color,
                            vert_align="superscript" if m.group(1) == "^" else "subscript")
        pos = m.end()
    if pos < len(clean) and (tail := clean[pos:].replace(_P_OPEN, "").replace(_P_CLOSE, "")):
        _add_styled_run(paragraph, tail, FONT_TEXT, size_pt, base_bold, False, color)


def _inline_markdown_to_plain_unicode(text: str) -> str:
    """Chuyển tiêu đề/caption có $math$, **bold**, *italic*, `code` sang chuỗi Unicode sạch."""
    s = _INLINE_MD_MATH_RE.sub(lambda m: _latex_plain_to_unicode(m.group(1)), text)
    for pat in _INLINE_MD_STRIP_PATTERNS:
        s = pat.sub(r"\1", s)
    return s


def _append_rich_text(paragraph, text: str, size_pt: float = 13.0,
                      base_bold: bool = False, base_italic: bool = False,
                      color: RGBColor = COLOR_BLACK, soft_breaks: bool = True) -> None:
    """Phân tích inline markdown (**bold**, *italic*, `code`, $math$, <br>) thành runs Times New Roman."""
    text = _HTML_BR_RE.sub("\n", text)
    pos = 0
    for m in _RICH_TEXT_RE.finditer(text):
        if m.start() > pos:
            seg = text[pos : m.start()]
            _add_styled_run(paragraph, _insert_soft_breaks(seg) if soft_breaks else seg, FONT_TEXT, size_pt, base_bold, base_italic, color)
        if m.group(2) is not None:  # $math$
            _append_math_inline_runs(paragraph, m.group(2), size_pt=size_pt, base_bold=base_bold, color=color)
        elif m.group(3) is not None:  # ***bold+italic***
            _append_rich_text(paragraph, m.group(3), size_pt, True, True, color, soft_breaks)
        elif m.group(4) is not None:  # **bold**
            _append_rich_text(paragraph, m.group(4), size_pt, True, base_italic, color, soft_breaks)
        elif m.group(5) is not None:  # `code`
            code_pt = min(size_pt, max(size_pt - 0.5, 8.5))
            c_txt = _insert_soft_breaks(m.group(5)) if soft_breaks else m.group(5)
            _add_styled_run(paragraph, c_txt, FONT_TEXT, code_pt, base_bold, False, color)
        elif m.group(6) is not None:  # *italic*
            _append_rich_text(paragraph, m.group(6), size_pt, base_bold, True, color, soft_breaks)
        pos = m.end()
    if pos < len(text):
        tail = text[pos:]
        _add_styled_run(paragraph, _insert_soft_breaks(tail) if soft_breaks else tail, FONT_TEXT, size_pt, base_bold, base_italic, color)


# =============================================================================
# Thuật toán đo bề rộng chữ Times New Roman & chia cột chống gãy từ cho Bảng
# =============================================================================
def _char_em_width(ch: str, bold: bool = False) -> float:
    pair = _TNR_EM_EXACT.get(ch)
    if pair is not None:
        return pair[1] if bold else pair[0]
    if "0" <= ch <= "9":
        return 0.500
    if ch in _SUB_SUP_CHARS:
        return 0.360
    if ch in "×±−<>≤≥≈≠→←↔µμ°·":
        return 0.580 if bold else 0.550
    if ch in "đĐ":
        return 0.722 if ch == "Đ" else (0.556 if bold else 0.500)
    if decomp := unicodedata.normalize("NFD", ch):
        if (base_pair := _TNR_EM_EXACT.get(decomp[0])) is not None:
            return (base_pair[1] if bold else base_pair[0]) + (0.045 if "\u031B" in decomp else 0.0)
    return (0.760 if bold else 0.720) if ch.isupper() else (0.540 if bold else 0.500)


def _estimate_text_width_cm(text: str, size_pt: float, bold: bool = False) -> float:
    return sum(_char_em_width(ch, bold=bold) for ch in text) * float(size_pt) * _PT_TO_CM


def _cell_plain_lines(raw: Any) -> list[str]:
    return [c for part in _CELL_SPLIT_RE.split(str(raw)) if (c := _inline_markdown_to_plain_unicode(part).strip())] or [""]


def _extract_unbreakable_tokens(plain_line: str) -> list[str]:
    return [tok for chunk in plain_line.split() for tok in _UNBREAKABLE_SPLIT_RE.split(chunk) if tok]


_COL_TIER_CFG: dict[str, tuple[tuple[tuple[float, float, int], ...], float, float]] = {
    "wide": (((9.5, 9.5, 65), (9.0, 9.0, 60)), 3.25, 4.65),
    "mid": (((10.0, 10.0, 70), (9.5, 9.5, 64), (9.0, 9.0, 60)), 3.95, 5.40),
    "narrow": (((10.5, 10.0, 75), (10.0, 9.5, 70), (9.5, 9.0, 62)), 5.20, 6.80),
}


def _alloc_prop(widths: list[float], weights: Sequence[float], amount: float, caps: Sequence[float] | None = None) -> float:
    s_w = sum(weights)
    if s_w <= 1e-6:
        return 0.0
    used = 0.0
    for ci, wt in enumerate(weights):
        if caps is not None:
            if wt > 0.0:
                add = min(caps[ci], amount * (wt / s_w))
                widths[ci] += add
                used += add
        else:
            widths[ci] += amount * (wt / s_w)
    return used if caps is not None else amount


def _compute_col_widths(headers: Sequence[str], rows: Sequence[Sequence[Any]],
                        content_width_cm: float = CONTENT_WIDTH_CM) -> tuple[list[float], float, float, int]:
    """Tính bề rộng từng cột (cm), cỡ chữ (header_pt, body_pt) và padding ngang (dxa) chống gãy từ."""
    n_cols = len(headers)
    if n_cols == 0:
        raise ValueError("headers không được rỗng")

    tiers, max_hard_cap, max_pref_cap = _COL_TIER_CFG["wide" if n_cols >= 6 else ("mid" if n_cols == 5 else "narrow")]
    hdr_lines = [_cell_plain_lines(h) for h in headers]
    col_cell_lines: list[list[tuple[list[str], bool]]] = [[] for _ in range(n_cols)]
    for r in rows:
        for ci in range(n_cols):
            raw = str(r[ci]) if ci < len(r) else ""
            col_cell_lines[ci].append((_cell_plain_lines(raw), "**" in raw))

    HDR_SAFETY, BODY_SAFETY, BORDER_CUSHION_CM, ABS_MIN_COL_CM = 1.12, 1.08, 0.08, 1.22
    chosen = None
    for idx_tier, (hdr_pt, body_pt, pad_h_dxa) in enumerate(tiers):
        pad_total_cm = (2.0 * pad_h_dxa) / _DXA_PER_CM + BORDER_CUSHION_CM
        hard_min, pref_min, sat_w, demand = [], [], [], []
        for ci in range(n_cols):
            h_tok_w = h_line_w = 0.0
            for ln in hdr_lines[ci]:
                h_line_w = max(h_line_w, _estimate_text_width_cm(ln, hdr_pt, bold=True))
                for tok in _extract_unbreakable_tokens(ln):
                    h_tok_w = max(h_tok_w, _estimate_text_width_cm(tok, hdr_pt, bold=True))
            short_tok_w = long_tok_w = 0.0
            line_ws: list[float] = []
            for lines_c, is_bld in col_cell_lines[ci]:
                for ln in lines_c:
                    line_ws.append(_estimate_text_width_cm(ln, body_pt, bold=is_bld))
                    for tok in _extract_unbreakable_tokens(ln):
                        tw = _estimate_text_width_cm(tok, body_pt, bold=is_bld)
                        if len(tok) <= 16:
                            short_tok_w = max(short_tok_w, tw)
                        else:
                            long_tok_w = max(long_tok_w, tw)
            req_hdr_cm = h_tok_w * HDR_SAFETY + pad_total_cm
            req_short_cm = short_tok_w * BODY_SAFETY + pad_total_cm
            req_long_cm = long_tok_w * BODY_SAFETY + pad_total_cm
            hm = max(ABS_MIN_COL_CM, min(max(req_hdr_cm, req_short_cm), max_hard_cap))
            pm = max(hm, min(max(req_hdr_cm, req_short_cm, req_long_cm), max_pref_cap))
            max_ln_cm = max(h_line_w * HDR_SAFETY + pad_total_cm, (max(line_ws) * BODY_SAFETY + pad_total_cm) if line_ws else 0.0)
            if line_ws:
                s_lw = sorted(line_ws)
                avg_lw, p90_lw = sum(s_lw) / len(s_lw), s_lw[min(len(s_lw) - 1, int(0.90 * len(s_lw)))]
            else:
                avg_lw = p90_lw = h_line_w
            hard_min.append(hm)
            pref_min.append(pm)
            sat_w.append(max(pm, max_ln_cm))
            demand.append(max(0.45 * avg_lw + 0.55 * p90_lw, 0.50 * h_line_w))
        if sum(hard_min) <= content_width_cm or idx_tier == len(tiers) - 1:
            chosen = (hdr_pt, body_pt, pad_h_dxa, hard_min, pref_min, sat_w, demand)
            break

    assert chosen is not None
    hdr_pt, body_pt, pad_h_dxa, hard_min, pref_min, sat_w, demand = chosen
    widths, s_hm = list(hard_min), sum(hard_min)
    if s_hm > content_width_cm:
        excess = s_hm - content_width_cm
        flex = [max(0.0, w - ABS_MIN_COL_CM) for w in widths]
        if sum(flex) > 1e-6:
            _alloc_prop(widths, flex, -excess)
        else:
            scale = content_width_cm / s_hm
            widths = [w * scale for w in widths]
    else:
        surplus = content_width_cm - s_hm
        pref_def = [max(0.0, pm - w) for pm, w in zip(pref_min, widths)]
        if sum(pref_def) > 1e-6 and surplus > 1e-6:
            surplus -= _alloc_prop(widths, pref_def, min(sum(pref_def), surplus * 0.65))
        for _ in range(3):
            if surplus <= 1e-4:
                break
            caps = [max(0.0, sat_w[ci] - widths[ci]) for ci in range(n_cols)]
            unsat_w = [((max(demand[ci], 0.5) ** 0.72) * (cap ** 0.28)) if cap > 1e-4 else 0.0 for ci, cap in enumerate(caps)]
            used = _alloc_prop(widths, unsat_w, surplus, caps=caps)
            surplus -= used
            if used <= 1e-4:
                break
        if surplus > 1e-4:
            _alloc_prop(widths, list(widths), surplus)

    can_keep_floor = (n_cols * ABS_MIN_COL_CM) <= content_width_cm + 1e-6
    widths = [max(ABS_MIN_COL_CM, round(w, 2)) if can_keep_floor else round(w, 2) for w in widths]
    diff = round(content_width_cm - sum(widths), 2)
    if abs(diff) > 0.0:
        max_i = max(range(n_cols), key=widths.__getitem__)
        widths[max_i] = round(widths[max_i] + diff, 2)
    return widths, hdr_pt, body_pt, pad_h_dxa


DEFAULT_UNIVERSITY_LINES: tuple[str, ...] = (
    "BỘ GIÁO DỤC VÀ ĐÀO TẠO",
    "ĐẠI HỌC ĐÀ NẴNG",
    "TRƯỜNG ĐẠI HỌC BÁCH KHOA",
    "KHOA CƠ KHÍ – NGÀNH KỸ THUẬT CƠ ĐIỆN TỬ",
)

DEFAULT_COVER_METADATA_ROWS: tuple[tuple[str, str], ...] = (
    ("Đề tài:", "Nghiên cứu, thiết kế và điều khiển cánh tay robot 6 bậc tự do ứng dụng viết thư pháp"),
    ("Nội dung chính:", "Điều khiển tối ưu Deep-LQR v6 phản hồi encoder và phân tích – chống dao động robot 6-DOF"),
    ("Sinh viên thực hiện:", "Nguyễn Văn Tuấn"),
    ("Ngành đào tạo:", "Kỹ thuật Cơ điện tử"),
    ("Nền tảng phần cứng:", "STM32H723ZGT6 @ 550 MHz · 6× HBS57 · PCB 4L SMT"),
)


def build_standard_cover_meta(
    title: str,
    subtitle: str = "",
    document_type: str = "ĐỒ ÁN TỐT NGHIỆP ĐẠI HỌC",
    topic: str = "Nghiên cứu, thiết kế và điều khiển cánh tay robot 6 bậc tự do ứng dụng viết thư pháp",
    scope_label: str = "Nội dung chính:",
    scope_value: str = "Điều khiển tối ưu Deep-LQR v6 phản hồi encoder và phân tích – chống dao động robot 6-DOF",
    student_name: str = "Nguyễn Văn Tuấn",
    major: str = "Kỹ thuật Cơ điện tử",
    platform_label: str = "Nền tảng phần cứng:",
    platform_value: str = "STM32H723ZGT6 @ 550 MHz · 6× HBS57 · PCB 4L SMT",
    topic_label: str = "Đề tài:",
    extra_rows: Sequence[tuple[str, str]] = (),
    university_lines: Sequence[str] = DEFAULT_UNIVERSITY_LINES,
    location_year: str = "Đà Nẵng, Năm 2026",
) -> dict[str, Any]:
    """Dựng từ điển `cover_meta` chuẩn 5 hàng ĐHBK-ĐHĐN (không GVHD/MSSV, không placeholder `[Điền...]`)."""
    def _lbl(s: str) -> str:
        s = s.strip()
        return s if s.endswith(":") else f"{s}:"

    rows = [
        (_lbl(topic_label), topic.strip()),
        (_lbl(scope_label), scope_value.strip()),
        ("Sinh viên thực hiện:", student_name.strip()),
        ("Ngành đào tạo:", major.strip()),
        (_lbl(platform_label), platform_value.strip()),
    ]
    rows.extend((_lbl(str(k)), str(v).strip()) for k, v in extra_rows if str(k).strip() and str(v).strip())
    return {
        "document_type": document_type, "title": title, "subtitle": subtitle,
        "university_lines": tuple(university_lines), "metadata_rows": tuple(rows), "location_year": location_year,
    }


def _style_para(
    p,
    align: WD_ALIGN_PARAGRAPH | None = None,
    space_before: float | None = None,
    space_after: float | None = None,
    line_spacing: float | None = None,
    left_indent_cm: float | None = None,
    first_line_indent_cm: float | None = None,
    keep_with_next: bool | None = None,
    keep_together: bool | None = None,
    page_break_before: bool | None = None,
    line_last: bool = False,
):
    if align is not None:
        p.alignment = align
    pf = p.paragraph_format
    if line_spacing is not None and not line_last:
        pf.line_spacing = line_spacing
    if space_before is not None:
        pf.space_before = Pt(space_before)
    if space_after is not None:
        pf.space_after = Pt(space_after)
    if line_spacing is not None and line_last:
        pf.line_spacing = line_spacing
    if left_indent_cm is not None:
        pf.left_indent = Cm(left_indent_cm)
    if first_line_indent_cm is not None:
        pf.first_line_indent = Cm(first_line_indent_cm)
    if keep_with_next is not None:
        pf.keep_with_next = keep_with_next
    if keep_together is not None:
        pf.keep_together = keep_together
    if page_break_before is not None:
        pf.page_break_before = page_break_before
    return p


# =============================================================================
# Lớp Builder chính chuẩn ĐHBK-ĐHĐN
# =============================================================================
class DutThesisDocxBuilder:
    """Trình dựng tài liệu Word chuẩn luận văn ĐHBK-ĐHĐN."""

    def __init__(self, table_theme: str = "navy", cover_border: bool = True,
                 running_header: str | None = None, doc_title: str | None = None):
        if table_theme not in TABLE_THEMES:
            raise ValueError(f"table_theme phải thuộc {tuple(TABLE_THEMES)}, nhận {table_theme!r}")
        self.doc = Document()
        self.table_theme = table_theme
        self.cover_border = cover_border
        self._running_header = (running_header or doc_title or "").strip()
        self._main_section_started = False
        self._bm_counter = 1
        self._current_chapter = self._fig_in_chapter = self._tbl_in_chapter = self._eq_in_chapter = 0
        self._toc_entries: list[dict[str, Any]] = []
        self._fig_entries: list[dict[str, str]] = []
        self._tbl_entries: list[dict[str, str]] = []
        self._toc_anchor_p = self._lof_anchor_p = self._lot_anchor_p = None
        self._configure_page_and_styles()

    @staticmethod
    def _shorten_running_header(raw: str, max_width_cm: float = CONTENT_WIDTH_CM - 0.6) -> str:
        txt = re.sub(r"\s+", " ", _inline_markdown_to_plain_unicode(raw or "")).strip()
        if not txt:
            return "Thuyết minh Đồ án Tốt nghiệp — Trường Đại học Bách khoa, ĐHĐN"
        if _estimate_text_width_cm(txt, 9.0, bold=False) <= max_width_cm:
            return txt
        kept: list[str] = []
        for w in txt.split(" "):
            cand = (" ".join(kept + [w])).rstrip(" ,;:-–—") + "…"
            if _estimate_text_width_cm(cand, 9.0, bold=False) > max_width_cm and kept:
                break
            kept.append(w)
        res = " ".join(kept).rstrip(" ,;:-–—")
        return (res + "…") if res else (txt[:60] + "…")

    @staticmethod
    def _clear_para_content(p) -> None:
        for ch in list(p._p):
            if ch.tag != qn("w:pPr"):
                p._p.remove(ch)

    @staticmethod
    def _set_footer_page_field(footer, sample_text: str = "1", prefix: str = "Trang ",
                               align: WD_ALIGN_PARAGRAPH = WD_ALIGN_PARAGRAPH.CENTER) -> None:
        fp = footer.paragraphs[0]
        DutThesisDocxBuilder._clear_para_content(fp)
        _style_para(fp, align=align, space_before=0, space_after=0)
        if prefix:
            _add_styled_run(fp, prefix, FONT_TEXT, 11.0, False, False, COLOR_BLACK)
        fp._p.append(parse_xml(
            f'<w:fldSimple {nsdecls("w")} w:instr="PAGE"><w:r><w:rPr>'
            f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            f'<w:color w:val="000000"/><w:sz w:val="22"/><w:szCs w:val="22"/></w:rPr>'
            f'<w:t>{sample_text}</w:t></w:r></w:fldSimple>'
        ))

    @staticmethod
    def _set_running_header(header, text: str) -> None:
        hp = header.paragraphs[0]
        DutThesisDocxBuilder._clear_para_content(hp)
        _style_para(hp, WD_ALIGN_PARAGRAPH.RIGHT, 0, 2, 1.05, line_last=True)
        pBdr = _cached_xml(f'<w:pBdr {nsdecls("w")}><w:bottom w:val="single" w:sz="4" w:space="3" w:color="CBD5E1"/></w:pBdr>')
        _replace_xml_child(hp._p.get_or_add_pPr(), "w:pBdr", pBdr, _PPR_AFTER_PBDR_TAGS)
        _add_styled_run(hp, text, FONT_TEXT, 9.0, False, True, RGBColor(0x4B, 0x55, 0x63))

    def _is_bare_layout_p(self, el, require_page_break: bool) -> bool:
        if el is None or el.tag != qn("w:p"):
            return False
        if any(a is not None and a._p is el for a in (self._toc_anchor_p, self._lof_anchor_p, self._lot_anchor_p)):
            return False
        pPr = el.find(qn("w:pPr"))
        if (pPr is not None and pPr.find(qn("w:sectPr")) is not None) or el.find(qn("w:bookmarkStart")) is not None:
            return False
        if not require_page_break and el.find(qn("w:bookmarkEnd")) is not None:
            return False
        if any((t.text or "").strip() for t in el.findall(f".//{qn('w:t')}")) or el.find(f".//{{{M_NS}}}oMath") is not None:
            return False
        if require_page_break and not any(br.get(qn("w:type")) == "page" for br in el.findall(f".//{qn('w:br')}")):
            return False
        forbid = ("w:drawing", "w:fldChar", "w:fldSimple", "w:hyperlink") + (() if require_page_break else ("w:br", "w:pict", "w:object"))
        return not any(el.find(f".//{qn(t)}") is not None for t in forbid)

    @staticmethod
    def _has_block_sectpr(el) -> bool:
        if el is None:
            return False
        if el.tag == qn("w:sectPr"):
            return True
        pPr = el.find(qn("w:pPr"))
        return pPr is not None and pPr.find(qn("w:sectPr")) is not None

    def _should_page_break_before_major_block(self) -> bool:
        last = self._last_body_block()
        return last is not None and not self._is_bare_layout_p(last, True) and not self._has_block_sectpr(last)

    def _ensure_main_body_section(self) -> bool:
        """Tách sang Section 2 (số trang Ả Rập từ 1 + header 9pt + xóa khung bìa) đúng 1 lần trước CHƯƠNG 1."""
        if self._main_section_started:
            return False
        body = self.doc.element.body
        while True:
            last = self._last_body_block()
            if self._is_bare_layout_p(last, True) or self._is_bare_layout_p(last, False):
                body.remove(last)
            else:
                break
        has_front_matter = any(ch.tag != qn("w:sectPr") for ch in list(body))
        if has_front_matter:
            target_sec = self.doc.add_section(WD_SECTION.NEW_PAGE)
            sec1 = self.doc.sections[0]
            _set_section_pg_num_type(sec1, fmt="lowerRoman")
            sec1_pPr = sec1._sectPr.getparent()
            if sec1_pPr is not None and sec1_pPr.tag == qn("w:pPr"):
                _replace_xml_child(sec1_pPr, "w:spacing")
                sec1_pPr.insert(0, _cached_xml(f'<w:spacing {nsdecls("w")} w:before="0" w:after="0" w:line="20" w:lineRule="exact"/>'))
                _replace_xml_child(sec1_pPr, "w:rPr", _cached_xml(f'<w:rPr {nsdecls("w")}><w:sz w:val="2"/><w:szCs w:val="2"/></w:rPr>'), ("w:sectPr",))
            target_sec.header.is_linked_to_previous = False
            target_sec.footer.is_linked_to_previous = False
        else:
            target_sec = self.doc.sections[0]
        _replace_xml_child(target_sec._sectPr, "w:pgBorders")
        _set_section_a4_margins(target_sec)
        target_sec.different_first_page_header_footer = False
        _set_section_pg_num_type(target_sec, fmt="decimal", start=1)
        self._set_running_header(target_sec.header, self._shorten_running_header(self._running_header))
        self._set_footer_page_field(target_sec.footer, sample_text="1", prefix="Trang ")
        self._main_section_started = True
        return has_front_matter

    def _configure_page_and_styles(self) -> None:
        sec = self.doc.sections[0]
        _set_section_a4_margins(sec)
        sec.different_first_page_header_footer = True
        if self.cover_border:
            sides = "".join(f'<w:{s} w:val="double" w:sz="12" w:space="24" w:color="1E3A5F"/>' for s in ("top", "left", "bottom", "right"))
            pgBorders = parse_xml(f'<w:pgBorders {nsdecls("w")} w:offsetFrom="page" w:display="firstPage">{sides}</w:pgBorders>')
            _replace_xml_child(sec._sectPr, "w:pgBorders", pgBorders, ("w:lnNumType", "w:pgNumType") + _SECTPR_TAIL_TAGS)

        _set_section_pg_num_type(sec, fmt="lowerRoman")
        self._set_footer_page_field(sec.footer, sample_text="ii", prefix="Trang ")
        sec.first_page_footer.paragraphs[0].text = ""
        sec.first_page_header.paragraphs[0].text = ""
        sec.header.paragraphs[0].text = ""

        for st_name, sz, bld, itl, sb, sa, keep in (
            ("Normal", 13.0, False, False, 0, 3, False),
            ("Heading 1", 14.0, True, False, 16, 6, True),
            ("Heading 2", 13.0, True, False, 12, 4, True),
            ("Heading 3", 13.0, True, True, 8, 3, True),
        ):
            st = self.doc.styles[st_name]
            _set_style_font(st, FONT_TEXT, size_pt=sz, bold=bld, italic=itl, color=COLOR_BLACK)
            pf = st.paragraph_format
            pf.line_spacing = 1.2
            pf.space_before = Pt(sb)
            pf.space_after = Pt(sa)
            if keep:
                pf.keep_with_next = True
                pf.keep_together = True

        # Cấu hình tường minh TOC 1 / TOC 2 / TOC 3 (tự tạo nếu chưa có trong template): 11.5pt TNR, line=1.15, w:right=480
        styles_el = self.doc.styles.element
        style_tag, sid_attr, name_tag, val_attr = qn("w:style"), qn("w:styleId"), qn("w:name"), qn("w:val")
        for existing in list(styles_el.findall(style_tag)):
            sid = existing.get(sid_attr) or ""
            nm_el = existing.find(name_tag)
            nm = (nm_el.get(val_attr) or "").lower() if nm_el is not None else ""
            if sid in ("TOC1", "TOC2", "TOC3") or nm in ("toc 1", "toc 2", "toc 3"):
                styles_el.remove(existing)
        for sid, sname, left_dxa, before_dxa, is_bold in (
            ("TOC1", "toc 1", 0, 70, True),
            ("TOC2", "toc 2", 340, 0, False),
            ("TOC3", "toc 3", 680, 0, False),
        ):
            st_el = parse_xml(
                f'<w:style {nsdecls("w")} w:type="paragraph" w:styleId="{sid}">'
                f'<w:name w:val="{sname}"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/>'
                '<w:uiPriority w:val="39"/><w:unhideWhenUsed/>'
                f'<w:pPr><w:tabs><w:tab w:val="right" w:leader="dot" w:pos="{_MAX_CONTENT_DXA}"/></w:tabs>'
                f'<w:spacing w:before="{before_dxa}" w:after="30" w:line="276" w:lineRule="auto"/>'
                f'<w:ind w:left="{left_dxa}" w:right="480"/></w:pPr></w:style>'
            )
            st_el.append(copy.deepcopy(_get_rpr_proto(FONT_TEXT, 11.5, is_bold, False, COLOR_BLACK)))
            styles_el.append(st_el)

        _enable_update_fields_on_open(self.doc)

    def _next_bookmark(self, prefix: str) -> tuple[int, str]:
        bm_id = self._bm_counter
        self._bm_counter += 1
        return bm_id, f"_dut_{prefix}_{bm_id}"

    @staticmethod
    def _build_minimal_tbl_separator_el(line_pt: float = 1.5, space_after_pt: float = 0.0):
        line_twips, after_twips, sz_half_pt = max(20, int(round(line_pt * 20))), max(0, int(round(space_after_pt * 20))), max(2, int(round(line_pt * 2)))
        return _cached_xml(
            f'<w:p {nsdecls("w")}><w:pPr>'
            f'<w:spacing w:before="0" w:after="{after_twips}" w:line="{line_twips}" w:lineRule="exact"/>'
            f'<w:rPr><w:sz w:val="{sz_half_pt}"/><w:szCs w:val="{sz_half_pt}"/></w:rPr>'
            '</w:pPr></w:p>'
        )

    def _last_body_block(self):
        for child in reversed(list(self.doc.element.body)):
            if child.tag != qn("w:sectPr"):
                return child
        return None

    def _ensure_not_after_table(self) -> None:
        last = self._last_body_block()
        if last is not None and last.tag == qn("w:tbl"):
            last.addnext(self._build_minimal_tbl_separator_el(1.5, 0.0))

    def _append_table_spacer(self, line_pt: float = 2.0, space_after_pt: float = 0.0) -> None:
        p_el = self._build_minimal_tbl_separator_el(line_pt, space_after_pt)
        body = self.doc.element.body
        sectPr = body.find(qn("w:sectPr"))
        sectPr.addprevious(p_el) if sectPr is not None else body.append(p_el)

    def _sanitize_adjacent_tables(self) -> int:
        blocks = [ch for ch in list(self.doc.element.body) if ch.tag != qn("w:sectPr")]
        inserted = 0
        for prev_el, cur_el in zip(blocks, blocks[1:]):
            if prev_el.tag == qn("w:tbl") and cur_el.tag == qn("w:tbl"):
                prev_el.addnext(self._build_minimal_tbl_separator_el(1.5, 0.0))
                inserted += 1
        return inserted

    # -------------------------------------------------------------------------
    # Trang bìa & Các phần đầu trang
    # -------------------------------------------------------------------------
    def add_cover_page(
        self,
        title: str,
        subtitle: str = "",
        document_type: str = "ĐỒ ÁN TỐT NGHIỆP ĐẠI HỌC",
        university_lines: Sequence[str] = DEFAULT_UNIVERSITY_LINES,
        metadata_rows: Sequence[tuple[str, str]] = DEFAULT_COVER_METADATA_ROWS,
        location_year: str = "Đà Nẵng, Năm 2026",
    ) -> None:
        if not self._running_header and title:
            self._running_header = self._shorten_running_header(title)
        p_top = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 12, 36, 1.25, line_last=True)
        for idx, line in enumerate(university_lines):
            _add_styled_run(p_top, line + ("\n" if idx < len(university_lines) - 1 else ""), FONT_TEXT, 13.0, True, None, COLOR_BLACK)

        p_type = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 18, 14)
        _add_styled_run(p_type, document_type.upper(), FONT_TEXT, 16.0, True, None, COLOR_BLACK)

        p_title = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 6, 10 if subtitle else 42, 1.3, line_last=True)
        _add_styled_run(p_title, title.upper(), FONT_TEXT, 17.0, True, None, COLOR_BLACK)

        if subtitle:
            p_sub = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 0, 42, 1.25, line_last=True)
            _add_styled_run(p_sub, subtitle, FONT_TEXT, 14.0, True, True, COLOR_BLACK)

        self._ensure_not_after_table()
        tbl = self.doc.add_table(rows=len(metadata_rows), cols=2)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, none=True)
        col_w = [5.2, 9.8]
        _set_table_fixed_layout(tbl, col_w)
        tbl_rows = tbl.rows
        for ri, (k, v) in enumerate(metadata_rows):
            row = tbl_rows[ri]
            _ensure_tr_flag(row, "w:cantSplit")
            row_cells = row.cells
            for ci, txt, is_bold, mrg in ((0, k, True, (60, 60, 80, 60)), (1, v, False, (60, 60, 60, 80))):
                cell = row_cells[ci]
                _fmt_cell(cell, width_cm=col_w[ci], margins=mrg)
                p_c = _style_para(cell.paragraphs[0], space_after=2, line_spacing=1.3)
                _add_styled_run(p_c, txt, FONT_TEXT, 13.0, is_bold, None, COLOR_BLACK)

        p_loc = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 96, 0)
        _add_styled_run(p_loc, location_year, FONT_TEXT, 13.0, True, None, COLOR_BLACK)

    def add_page_break(self) -> None:
        self.doc.add_page_break()

    def _add_centered_major_heading(self, text: str, page_break_before: bool = False):
        p = _style_para(
            self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 12, 12, 1.2,
            keep_with_next=True, keep_together=True, page_break_before=True if page_break_before else None,
        )
        _add_styled_run(p, text, FONT_TEXT, 18.0, True, None, COLOR_BLACK)
        return p

    def add_unnumbered_heading(self, title: str, page_break_before: bool = False, include_in_toc: bool = True) -> Any:
        upper_title = _inline_markdown_to_plain_unicode(title.strip()).upper()
        p = self._add_centered_major_heading(upper_title, page_break_before=page_break_before)
        bm_id, bm_name = self._next_bookmark("unnum")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        if include_in_toc and not upper_title.startswith(("MỤC LỤC", "DANH MỤC HÌNH VẼ", "DANH MỤC BẢNG BIỂU")):
            _set_paragraph_outline_level(p, level=0)
            self._toc_entries.append({"level": 1, "text": upper_title, "bookmark": bm_name, "bold": True})
        return p

    def _add_front_list_placeholder(self, title: str, page_break_before: bool | None = None):
        use_pb = self._should_page_break_before_major_block() if page_break_before is None else bool(page_break_before)
        self._add_centered_major_heading(title.upper(), page_break_before=use_pb)
        return _style_para(self.doc.add_paragraph(), space_after=0)

    def add_toc_placeholder(self, title: str = "MỤC LỤC NỘI DUNG", page_break_before: bool | None = None) -> None:
        self._toc_anchor_p = self._add_front_list_placeholder(title, page_break_before)

    def add_list_of_figures_placeholder(self, title: str = "DANH MỤC HÌNH VẼ", page_break_before: bool | None = None) -> None:
        self._lof_anchor_p = self._add_front_list_placeholder(title, page_break_before)

    def add_list_of_tables_placeholder(self, title: str = "DANH MỤC BẢNG BIỂU", page_break_before: bool | None = None) -> None:
        self._lot_anchor_p = self._add_front_list_placeholder(title, page_break_before)

    # -------------------------------------------------------------------------
    # Hệ thống Tiêu đề phân cấp (Heading 1 / 2 / 3)
    # -------------------------------------------------------------------------
    def add_chapter(self, chapter_num: int, title: str, page_break_before: bool = True) -> Any:
        started_new_section = self._ensure_main_body_section()
        self._current_chapter = int(chapter_num)
        self._fig_in_chapter = self._tbl_in_chapter = self._eq_in_chapter = 0
        clean_title = _inline_markdown_to_plain_unicode(title.strip())
        full_text = clean_title.upper() if re.match(r"^CHƯƠNG\s+\d+", clean_title, re.I) else f"CHƯƠNG {self._current_chapter}: {clean_title.upper()}"
        p = _style_para(
            self.doc.add_paragraph(style="Heading 1"), WD_ALIGN_PARAGRAPH.LEFT, 16, 6, 1.2,
            keep_with_next=True, keep_together=True,
            page_break_before=True if (page_break_before and not started_new_section) else None,
        )
        _add_styled_run(p, full_text, FONT_TEXT, 14.0, True, None, COLOR_BLACK)
        bm_id, bm_name = self._next_bookmark(f"ch{self._current_chapter}")
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        self._toc_entries.append({"level": 1, "text": full_text, "bookmark": bm_name, "bold": True})
        return p

    def _add_heading_level(self, level: int, style_name: str, code: str, title: str,
                           space_before_pt: float, space_after_pt: float, italic: bool, bm_prefix: str) -> Any:
        clean_code = code.strip().rstrip(".")
        full_text = f"{clean_code}. {title.strip()}" if clean_code else title.strip()
        p = _style_para(
            self.doc.add_paragraph(style=style_name), WD_ALIGN_PARAGRAPH.LEFT,
            space_before_pt, space_after_pt, 1.2, keep_with_next=True, keep_together=True,
        )
        _append_rich_text(p, full_text, size_pt=13.0, base_bold=True, base_italic=italic, soft_breaks=False)
        bm_id, bm_name = self._next_bookmark(bm_prefix)
        _add_bookmark_to_paragraph(p, bm_id, bm_name)
        self._toc_entries.append({"level": level, "text": _inline_markdown_to_plain_unicode(full_text), "bookmark": bm_name, "bold": False})
        return p

    def add_section(self, code: str, title: str) -> Any:
        return self._add_heading_level(2, "Heading 2", code, title, 12, 4, False, "sec")

    def add_subsection(self, code: str, title: str) -> Any:
        return self._add_heading_level(3, "Heading 3", code, title, 8, 3, True, "sub")

    # -------------------------------------------------------------------------
    # Nội dung văn bản & Danh sách
    # -------------------------------------------------------------------------
    def add_body(self, text: str, first_line_indent_cm: float = 0.8,
                 align: WD_ALIGN_PARAGRAPH = WD_ALIGN_PARAGRAPH.JUSTIFY) -> Any:
        p = _style_para(self.doc.add_paragraph(), align, 0, 3, 1.2, first_line_indent_cm=first_line_indent_cm)
        _append_rich_text(p, text, size_pt=13.0)
        return p

    def add_bullet(self, lead_in: str, text: str = "", level: int = 0) -> Any:
        p = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.JUSTIFY, 0, 2, 1.2,
                        left_indent_cm=0.6 + level * 0.5, first_line_indent_cm=0.0)
        _add_styled_run(p, "• " if level == 0 else "– ", FONT_TEXT, 13.0, True, None, COLOR_BLACK)
        if text:
            _append_rich_text(p, lead_in.rstrip(":") + ": ", size_pt=13.0, base_bold=True)
            _append_rich_text(p, text, size_pt=13.0, base_bold=False)
        else:
            _append_rich_text(p, lead_in, size_pt=13.0, base_bold=False)
        return p

    def add_numbered_item(self, num_label: str, lead: str, text: str = "", level: int = 0,
                          bold_lead: bool = False) -> Any:
        p = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.JUSTIFY, 0, 2, 1.2,
                        left_indent_cm=0.8 + level * 0.4, first_line_indent_cm=-0.6)
        lbl = num_label.strip()
        if lbl and not lbl.endswith("."):
            lbl = f"{lbl}."
        _add_styled_run(p, f"{lbl} ", FONT_TEXT, 13.0, True, None, COLOR_BLACK)
        if text:
            if lead_clean := lead.strip():
                _append_rich_text(p, lead_clean + " ", size_pt=13.0, base_bold=True)
            _append_rich_text(p, text, size_pt=13.0, base_bold=False)
        else:
            _append_rich_text(p, lead, size_pt=13.0, base_bold=bold_lead)
        return p

    # -------------------------------------------------------------------------
    # Công thức đánh số (C.n) căn giữa + số phải không viền
    # -------------------------------------------------------------------------
    def add_equation(self, latex_expr: str, eq_num: str | None = None, size_pt: float = 12.0) -> str:
        # Chống tách câu dẫn ngắn kết thúc bằng ':' ngay trước công thức OMML (đúng thứ tự XSD CT_PPrBase)
        prev = self._last_body_block()
        if prev is not None and prev.tag == qn("w:p") and prev.find(qn("w:hyperlink")) is None:
            pPr_prev = prev.find(qn("w:pPr"))
            if pPr_prev is None or pPr_prev.find(qn("w:sectPr")) is None:
                prev_txt = "".join(t.text or "" for t in prev.findall(f".//{qn('w:t')}")).strip()
                if 0 < len(prev_txt) <= 280 and prev_txt.endswith(":"):
                    if pPr_prev is None:
                        pPr_prev = OxmlElement("w:pPr")
                        prev.insert(0, pPr_prev)
                    if pPr_prev.find(qn("w:keepNext")) is None:
                        pStyle = pPr_prev.find(qn("w:pStyle"))
                        kn = OxmlElement("w:keepNext")
                        pStyle.addnext(kn) if pStyle is not None else pPr_prev.insert(0, kn)

        self._eq_in_chapter += 1
        label = eq_num.strip() if eq_num else f"{max(self._current_chapter, 1)}.{self._eq_in_chapter}"
        if not (label.startswith("(") and label.endswith(")")):
            label = f"({label})"

        self._ensure_not_after_table()
        tbl = self.doc.add_table(rows=1, cols=2)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, none=True)
        dxa_w = _set_table_fixed_layout(tbl, [CONTENT_WIDTH_CM - 1.9, 1.9])
        row = tbl.rows[0]
        _ensure_tr_flag(row, "w:cantSplit")
        row_cells = row.cells
        c0, c1 = row_cells[0], row_cells[1]
        _fmt_cell(c0, width_dxa=dxa_w[0], margins=(40, 40, 40, 40), v_align=WD_ALIGN_VERTICAL.CENTER)
        _fmt_cell(c1, width_dxa=dxa_w[1], margins=(40, 40, 20, 20), v_align=WD_ALIGN_VERTICAL.CENTER)

        eff_pt = 11.0 if (size_pt > 11.0 and _estimate_omml_line_chars(latex_expr) > 90) else size_pt
        p0 = _style_para(c0.paragraphs[0], WD_ALIGN_PARAGRAPH.CENTER, 3, 3)
        try:
            p0._p.append(latex_to_omml_para(latex_expr, size_pt=eff_pt))
        except Exception:
            _append_math_inline_runs(p0, latex_expr, size_pt=12.5, base_bold=True)

        p1 = _style_para(c1.paragraphs[0], WD_ALIGN_PARAGRAPH.RIGHT, 3, 3)
        _add_styled_run(p1, label, FONT_TEXT, 12.0, False, False, COLOR_BLACK)
        self._append_table_spacer(line_pt=2.0, space_after_pt=1.0)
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
        col_aligns: Sequence[str] | None = None,
        theme: str | None = None,
    ) -> Any:
        th = TABLE_THEMES[theme or self.table_theme]
        n_cols, n_rows = len(headers), len(rows)
        if n_cols == 0:
            raise ValueError("headers không được rỗng")

        if caption:
            self._tbl_in_chapter += 1
            num_str = table_num or f"{max(self._current_chapter, 1)}.{self._tbl_in_chapter}"
            cap_text = caption if re.match(r"^Bảng\s+\d", caption, re.I) else f"Bảng {num_str}: {caption}"
            p_cap = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 6, 3, 1.15, keep_with_next=True, keep_together=True)
            _append_rich_text(p_cap, cap_text, size_pt=11.0, base_bold=False, base_italic=True, soft_breaks=False)
            bm_id, bm_name = self._next_bookmark("tbl")
            _add_bookmark_to_paragraph(p_cap, bm_id, bm_name)
            self._tbl_entries.append({"text": _inline_markdown_to_plain_unicode(cap_text), "bookmark": bm_name})

        widths, hdr_pt, body_pt, pad_h_dxa = _compute_col_widths(headers, rows, content_width_cm=CONTENT_WIDTH_CM)
        inner_w = [max(0.5, w - (2.0 * pad_h_dxa) / _DXA_PER_CM - 0.08) for w in widths]
        plain_grid = [[_cell_plain_lines(r_data[ci] if ci < len(r_data) else "") for ci in range(n_cols)] for r_data in rows]

        def _est_row_h(lines_per_col: Sequence[Sequence[str]], pt: float, bold: bool, vpad_pt: float) -> float:
            ch_w = (0.58 if bold else 0.52) * pt * _PT_TO_CM
            max_ln = max(
                (sum(max(1, math.ceil(len(ln) * ch_w / inner_w[ci])) for ln in lns) for ci, lns in enumerate(lines_per_col)),
                default=1,
            )
            return max_ln * (pt * 1.08) + vpad_pt + 2.0

        hdr_h = _est_row_h([_cell_plain_lines(h) for h in headers], hdr_pt, True, 8.0)
        row_h_pt = [_est_row_h(plain_grid[ri], body_pt, False, 6.5) for ri in range(n_rows)]
        est_h_pt = hdr_h + sum(row_h_pt)
        lock_whole = (n_rows <= 6 and est_h_pt <= 280.0)
        lock_top_orphan = (not lock_whole and n_rows >= 2 and (hdr_h + row_h_pt[0] + row_h_pt[1]) <= 420.0)
        lock_tail_orphan = (not lock_whole and n_rows >= 3)

        align_map = {"L": WD_ALIGN_PARAGRAPH.LEFT, "C": WD_ALIGN_PARAGRAPH.CENTER, "R": WD_ALIGN_PARAGRAPH.RIGHT, "J": WD_ALIGN_PARAGRAPH.JUSTIFY}
        col_final_aligns: list[WD_ALIGN_PARAGRAPH] = []
        for ci in range(n_cols):
            spec = col_aligns[ci].upper() if (col_aligns and ci < len(col_aligns) and col_aligns[ci]) else ""
            if spec in align_map:
                col_final_aligns.append(align_map[spec])
            elif ci > 0 and n_rows > 0 and all(len(" ".join(plain_grid[ri][ci]).strip()) <= 14 for ri in range(n_rows)):
                col_final_aligns.append(WD_ALIGN_PARAGRAPH.CENTER)
            else:
                col_final_aligns.append(WD_ALIGN_PARAGRAPH.LEFT)

        self._ensure_not_after_table()
        tbl = self.doc.add_table(rows=1 + n_rows, cols=n_cols)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_borders(tbl, color=th["border"], sz=4, none=False)
        dxa_widths = _set_table_fixed_layout(tbl, widths)
        tbl_rows = tbl.rows

        hdr_row = tbl_rows[0]
        _ensure_tr_flag(hdr_row, "w:tblHeader")
        _ensure_tr_flag(hdr_row, "w:cantSplit")
        hdr_bdr = f'<w:tcBorders {nsdecls("w")}><w:bottom w:val="single" w:sz="12" w:space="0" w:color="{th["header_bottom_border"]}"/></w:tcBorders>'
        hdr_cells = hdr_row.cells
        for ci, h_txt in enumerate(headers):
            cell = hdr_cells[ci]
            _fmt_cell(cell, width_dxa=dxa_widths[ci], borders_xml=hdr_bdr, fill=th["header_fill"],
                      margins=(80, 80, pad_h_dxa, pad_h_dxa), v_align=WD_ALIGN_VERTICAL.CENTER)
            p = _style_para(cell.paragraphs[0], WD_ALIGN_PARAGRAPH.CENTER, 0, 0, 1.08,
                            keep_together=True, keep_with_next=True if n_rows > 0 else None)
            _append_rich_text(p, str(h_txt), size_pt=hdr_pt, base_bold=True, color=th["header_text"])

        for ri, r_data in enumerate(rows):
            row = tbl_rows[ri + 1]
            _ensure_tr_flag(row, "w:cantSplit")
            fill = th["zebra_odd"] if (ri % 2 == 1) else th["zebra_even"]
            row_kwn = True if (
                (lock_whole and ri < n_rows - 1)
                or (lock_top_orphan and ri == 0)
                or (lock_tail_orphan and ri == n_rows - 2)
            ) else None
            row_kt = True if lock_whole else None
            row_cells = row.cells
            for ci in range(n_cols):
                val = str(r_data[ci]) if ci < len(r_data) else ""
                cell = row_cells[ci]
                _fmt_cell(cell, width_dxa=dxa_widths[ci], fill=fill, margins=(65, 65, pad_h_dxa, pad_h_dxa), v_align=WD_ALIGN_VERTICAL.CENTER)
                p = _style_para(cell.paragraphs[0], col_final_aligns[ci], 0, 0, 1.08, keep_with_next=row_kwn, keep_together=row_kt)
                _append_rich_text(p, val, size_pt=body_pt, base_bold=False, color=COLOR_BLACK)

        self._append_table_spacer(line_pt=3.0, space_after_pt=2.0)
        return tbl

    # -------------------------------------------------------------------------
    # Hình ảnh 300 DPI tự co khít 14.5 cm + Caption "Hình C.n:" phía dưới
    # -------------------------------------------------------------------------
    def add_figure(self, image_path: str | Path, caption: str, fig_num: str | None = None,
                   width_cm: float = DEFAULT_FIG_WIDTH_CM, max_height_cm: float = DEFAULT_FIG_MAX_HEIGHT_CM) -> str:
        img_p = Path(image_path)
        if not img_p.exists():
            raise FileNotFoundError(f"Không tìm thấy tệp hình ảnh: {img_p}")
        target_w = min(float(width_cm), CONTENT_WIDTH_CM)
        if _PILImage is not None:
            with _PILImage.open(img_p) as im:
                px_w, px_h = im.size
            if px_w > 0 and px_h > 0 and target_w * (px_h / px_w) > max_height_cm:
                target_w = max_height_cm * (px_w / px_h)

        p_img = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 6, 2, keep_with_next=True, keep_together=True)
        p_img.add_run().add_picture(str(img_p), width=Cm(target_w))

        self._fig_in_chapter += 1
        num_str = fig_num or f"{max(self._current_chapter, 1)}.{self._fig_in_chapter}"
        cap_text = caption if re.match(r"^Hình\s+\d", caption, re.I) else f"Hình {num_str}: {caption}"
        p_cap = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.CENTER, 2, 6, 1.15, keep_with_next=False, keep_together=True)
        _append_rich_text(p_cap, cap_text, size_pt=11.0, base_bold=False, base_italic=True, soft_breaks=False)
        bm_id, bm_name = self._next_bookmark("fig")
        _add_bookmark_to_paragraph(p_cap, bm_id, bm_name)
        self._fig_entries.append({"text": _inline_markdown_to_plain_unicode(cap_text), "bookmark": bm_name})
        return cap_text

    # -------------------------------------------------------------------------
    # Hộp cảnh báo Alert Box (NOTE / IMPORTANT / WARNING / SUCCESS)
    # -------------------------------------------------------------------------
    def add_alert_box(self, kind: str, title: str | None, text: str) -> Any:
        st = ALERT_STYLES.get(kind.strip().upper(), ALERT_STYLES["NOTE"])
        self._ensure_not_after_table()
        tbl = self.doc.add_table(rows=1, cols=1)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        _set_table_fixed_layout(tbl, [CONTENT_WIDTH_CM])
        row = tbl.rows[0]
        _ensure_tr_flag(row, "w:cantSplit")
        cell = row.cells[0]
        bdr_xml = (
            f'<w:tcBorders {nsdecls("w")}>'
            f'<w:top w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/>'
            f'<w:left w:val="single" w:sz="24" w:space="0" w:color="{st["accent"]}"/>'
            f'<w:bottom w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/>'
            f'<w:right w:val="single" w:sz="4" w:space="0" w:color="{st["border"]}"/></w:tcBorders>'
        )
        _fmt_cell(cell, width_cm=CONTENT_WIDTH_CM, borders_xml=bdr_xml, fill=st["fill"], margins=(110, 110, 180, 150))

        p = _style_para(cell.paragraphs[0], WD_ALIGN_PARAGRAPH.JUSTIFY, 0, 2, 1.18, keep_with_next=True, keep_together=True)
        _append_rich_text(p, f"{st['label']}: {title}" if title else st["label"], size_pt=12.0, base_bold=True, color=st["title_rgb"])
        p2 = _style_para(cell.add_paragraph(), WD_ALIGN_PARAGRAPH.JUSTIFY, 2, 0, 1.18, keep_together=True)
        _append_rich_text(p2, text, size_pt=12.0, color=COLOR_BLACK)
        self._append_table_spacer(line_pt=2.0, space_after_pt=2.0)
        return tbl

    # -------------------------------------------------------------------------
    # Tài liệu tham khảo
    # -------------------------------------------------------------------------
    def add_references(self, refs: Sequence[str], heading: str = "TÀI LIỆU THAM KHẢO") -> None:
        self.add_unnumbered_heading(heading, page_break_before=True, include_in_toc=True)
        for idx, ref in enumerate(refs, 1):
            p = _style_para(self.doc.add_paragraph(), WD_ALIGN_PARAGRAPH.JUSTIFY, 2, 4, 1.2,
                            left_indent_cm=0.8, first_line_indent_cm=-0.8)
            txt = ref.strip()
            if not re.match(r"^\[\d+\]", txt):
                txt = re.sub(r"^(?:\d+\.\s+|[-*•]\s+)", "", txt).strip()
                if not re.match(r"^\[\d+\]", txt):
                    txt = f"[{idx}] {txt}"
            _append_rich_text(p, txt, size_pt=11.5)

    # -------------------------------------------------------------------------
    # Điền tự động Mục lục & Danh mục Hình/Bảng trước khi lưu tệp
    # -------------------------------------------------------------------------
    def _build_toc_entry_xml(self, text: str, bookmark: str, level: int = 1, bold: bool = False,
                             size_pt: float = 11.5, wrap_field_begin: bool = False,
                             field_instr: str | None = None,
                             space_before_dxa: int = 20, space_after_dxa: int = 30):
        indent_dxa = {1: 0, 2: 340, 3: 680}.get(level, 0)
        sz_val = int(round(size_pt * 2))
        b_xml = "<w:b/><w:bCs/>" if bold else ""
        p = OxmlElement("w:p")
        p.append(parse_xml(
            f'<w:pPr {nsdecls("w")}>'
            f'<w:tabs><w:tab w:val="right" w:leader="dot" w:pos="{_MAX_CONTENT_DXA}"/></w:tabs>'
            f'<w:spacing w:before="{space_before_dxa}" w:after="{space_after_dxa}" w:line="276" w:lineRule="auto"/>'
            f'<w:ind w:left="{indent_dxa}" w:right="480"/></w:pPr>'
        ))
        if wrap_field_begin and field_instr:
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:fldChar w:fldCharType="begin"/></w:r>'))
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:instrText xml:space="preserve"> {field_instr} </w:instrText></w:r>'))
            p.append(parse_xml(f'<w:r {nsdecls("w")}><w:fldChar w:fldCharType="separate"/></w:r>'))

        hl = OxmlElement("w:hyperlink")
        hl.set(qn("w:anchor"), bookmark)
        hl.set(qn("w:history"), "1")
        rfonts_xml = f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
        rpr_txt = f'<w:rPr>{rfonts_xml}{b_xml}<w:color w:val="000000"/><w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/></w:rPr>'
        r_txt = parse_xml(f'<w:r {nsdecls("w")}>{rpr_txt}<w:t xml:space="preserve"></w:t></w:r>')
        r_txt.find(qn("w:t")).text = text
        hl.append(r_txt)
        hl.append(parse_xml(f'<w:r {nsdecls("w")}><w:rPr>{rfonts_xml}<w:sz w:val="{sz_val}"/><w:szCs w:val="{sz_val}"/></w:rPr><w:tab/></w:r>'))
        hl.append(parse_xml(f'<w:fldSimple {nsdecls("w")} w:instr="PAGEREF {bookmark} \\h"><w:r>{rpr_txt}<w:t>…</w:t></w:r></w:fldSimple>'))
        p.append(hl)
        return p

    def _populate_placeholders(self) -> None:
        if self._toc_anchor_p is not None and self._toc_entries:
            anchor_el = self._toc_anchor_p._p
            for idx, item in enumerate(self._toc_entries):
                before_dxa = 70 if (item["level"] == 1 and idx > 0) else 20
                anchor_el.addprevious(self._build_toc_entry_xml(
                    text=item["text"], bookmark=item["bookmark"], level=item["level"], bold=item["bold"],
                    size_pt=11.5, wrap_field_begin=(idx == 0), field_instr='TOC \\o "1-3" \\h \\z \\u',
                    space_before_dxa=before_dxa, space_after_dxa=30,
                ))
            # Đặt fldChar end vào đoạn siêu mảnh 1pt để không bao giờ tạo trang trắng trước pageBreakBefore
            rfonts_xml = f'<w:rFonts w:ascii="{FONT_TEXT}" w:hAnsi="{FONT_TEXT}" w:eastAsia="{FONT_TEXT}" w:cs="{FONT_TEXT}"/>'
            tiny_rpr = f'<w:rPr>{rfonts_xml}<w:sz w:val="2"/><w:szCs w:val="2"/></w:rPr>'
            anchor_el.addprevious(parse_xml(
                f'<w:p {nsdecls("w")}><w:pPr>'
                f'<w:spacing w:before="0" w:after="0" w:line="20" w:lineRule="exact"/>{tiny_rpr}</w:pPr>'
                f'<w:r>{tiny_rpr}<w:fldChar w:fldCharType="end"/></w:r></w:p>'
            ))
            if (parent := anchor_el.getparent()) is not None:
                parent.remove(anchor_el)
            self._toc_anchor_p = None

        for anchor_attr, entries in (("_lof_anchor_p", self._fig_entries), ("_lot_anchor_p", self._tbl_entries)):
            anchor_p = getattr(self, anchor_attr)
            if anchor_p is not None:
                anchor_el = anchor_p._p
                for item in entries:
                    anchor_el.addprevious(self._build_toc_entry_xml(
                        text=item["text"], bookmark=item["bookmark"], level=1, bold=False,
                        size_pt=11.0, space_before_dxa=20, space_after_dxa=20,
                    ))
                if (parent := anchor_el.getparent()) is not None:
                    parent.remove(anchor_el)
                setattr(self, anchor_attr, None)

    def save(self, output_path: str | Path | Any) -> Path | Any:
        self._populate_placeholders()
        self._sanitize_adjacent_tables()
        _enable_update_fields_on_open(self.doc)
        if hasattr(output_path, "write"):
            self.doc.save(output_path)
            return output_path
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        self.doc.save(str(out))
        return out


# =============================================================================
# Trình biên dịch trực tiếp Markdown -> Word chuẩn ĐHBK-ĐHĐN
# =============================================================================
_ALERT_ALIASES = {"CAUTION": "WARNING", "TIP": "NOTE"}
_MD_TBL_SEP_RE = re.compile(r"^\|[\s:\-|]+\|$")
_MD_EQ_TAG_RE = re.compile(r"\\tag\{([^}]+)\}")
_MD_ALERT_RE = re.compile(r"^\[!(NOTE|IMPORTANT|WARNING|TIP|CAUTION|SUCCESS)\]\s*(.*)$", re.I)
_MD_HEADING_RE = re.compile(r"^(#{1,3})\s+(.+)$")
_MD_REFS_HDR_RE = re.compile(r"^TÀI LIỆU THAM KHẢO", re.I)
_MD_CHAPTER_RE = re.compile(r"^CHƯƠNG\s+(\d+)\s*[:.\-–]?\s*(.+)$", re.I)
_MD_SEC_NUM_RE = re.compile(r"^(\d+\.\d+)\.?\s+(.+)$")
_MD_SUB_NUM_RE = re.compile(r"^(\d+\.\d+\.\d+)\.?\s+(.+)$")
_MD_TCAP_RE = re.compile(r"^(?:\*{1,2})?(Bảng\s+\d+\.\d+[a-z]?\s*[:.]\s*.+?)(?:\*{1,2})?$", re.I)
_MD_TCAP_START_RE = re.compile(r"^(?:\*{1,2})?Bảng\s+\d+\.\d+[a-z]?\s*[:.]", re.I)
_MD_IMG_RE = re.compile(r"^!\[([^\]]*)\]\(([^)]+)\)$")
_MD_BUL_RE = re.compile(r"^(\s*)([-*•])\s+(.+)$")
_MD_BUL_START_RE = re.compile(r"^([-*•])\s+")
_MD_OL_RE = re.compile(r"^(\s*)(\d{1,2}\.)\s+(.+)$")
_MD_OL_START_RE = re.compile(r"^\d{1,2}\.\s+")
_MD_BUL_OL_BOLD_RE = re.compile(r"^\*\*(\d{1,2}\.)\s+((?:(?!\*\*).)+?)\*\*\s*([:.])?\s*(.*)$")
_MD_BUL_OL_PLAIN_RE = re.compile(r"^(\d{1,2}\.)\s+(.+)$")
_MD_BUL_LEAD_RE = re.compile(r"^\*\*([^*]+?):\*\*\s*(.+)$")
_MD_OL_LEAD_RE = re.compile(r"^\*\*((?:(?!\*\*).)+?[:.])\*\*\s+(.+)$")
_MD_OL_BOLD_RE = re.compile(r"^\*\*((?:(?!\*\*).)+?)\*\*\s*([:.])?\s+(.+)$")
_MD_OL_ONLY_BOLD_RE = re.compile(r"^\*\*((?:(?!\*\*).)+?)\*\*$")


def _is_md_block_start(s: str) -> bool:
    return (
        not s or s == "---" or s.startswith(("#", "$$", ">", "|", "!["))
        or bool(_MD_BUL_START_RE.match(s) or _MD_OL_START_RE.match(s) or _MD_TCAP_START_RE.match(s))
    )


def compile_markdown_to_docx(
    md_path: str | Path,
    docx_path: str | Path | Any,
    cover_meta: dict[str, Any] | None = None,
    include_toc: bool = True,
    include_lof: bool = True,
    include_lot: bool = True,
    table_theme: str = "navy",
    base_dir: str | Path | None = None,
    running_header: str | None = None,
) -> Path | Any:
    """Biên dịch tệp Markdown kỹ thuật (Chương/Mục/Bảng/Hình/Công thức $$/Alert Box) thành Word chuẩn ĐHBK-ĐHĐN."""
    md_file = Path(md_path)
    img_root = Path(base_dir) if base_dir is not None else md_file.parent
    lines = md_file.read_text(encoding="utf-8").splitlines()

    b = DutThesisDocxBuilder(table_theme=table_theme, cover_border=bool(cover_meta), running_header=running_header)
    if cover_meta:
        b.add_cover_page(**cover_meta)
    for enabled, fn in ((include_toc, b.add_toc_placeholder), (include_lof, b.add_list_of_figures_placeholder), (include_lot, b.add_list_of_tables_placeholder)):
        if enabled:
            fn()

    i, n = 0, len(lines)
    pending_table_caption: str | None = None
    in_references = False
    ref_buffer: list[str] = []

    def _flush_refs():
        nonlocal in_references, ref_buffer
        if ref_buffer:
            b.add_references(ref_buffer)
            ref_buffer = []
        in_references = False

    def _emit_numbered(num_lbl: str, content: str, lvl: int) -> None:
        if m := _MD_OL_LEAD_RE.match(content):
            b.add_numbered_item(num_lbl, m.group(1), m.group(2), level=lvl)
        elif m := _MD_OL_BOLD_RE.match(content):
            b.add_numbered_item(num_lbl, m.group(1).strip() + (m.group(2) or ""), m.group(3), level=lvl)
        elif m := _MD_OL_ONLY_BOLD_RE.match(content):
            b.add_numbered_item(num_lbl, m.group(1).strip(), "", level=lvl, bold_lead=True)
        else:
            b.add_numbered_item(num_lbl, content, "", level=lvl)

    def _flush_pending_table_caption() -> None:
        nonlocal pending_table_caption
        if pending_table_caption is not None:
            b.add_body(pending_table_caption)
            pending_table_caption = None

    while i < n:
        raw = lines[i]
        s = raw.strip()
        if not s:
            i += 1
            continue
        if s == "---":
            _flush_pending_table_caption()
            i += 1
            continue
        is_md_table = s.startswith("|") and s.endswith("|") and i + 1 < n and bool(_MD_TBL_SEP_RE.match(lines[i + 1].strip()))
        if not is_md_table and pending_table_caption is not None:
            _flush_pending_table_caption()

        if s.startswith("$$"):
            if s.endswith("$$") and len(s) > 4:
                eq_body, i = s[2:-2].strip(), i + 1
            else:
                buf = [s[2:].strip()] if len(s) > 2 else []
                i += 1
                while i < n and not lines[i].strip().endswith("$$"):
                    buf.append(lines[i].strip())
                    i += 1
                if i < n:
                    if tail := lines[i].strip()[:-2].strip():
                        buf.append(tail)
                    i += 1
                eq_body = " ".join(x for x in buf if x)
            eq_num = None
            if tag_m := _MD_EQ_TAG_RE.search(eq_body):
                eq_num = tag_m.group(1).strip()
                eq_body = eq_body[:tag_m.start()].strip() + " " + eq_body[tag_m.end():].strip()
            b.add_equation(eq_body.strip(), eq_num=eq_num)
            continue

        if s.startswith(">"):
            quote_lines = []
            while i < n and lines[i].strip().startswith(">"):
                quote_lines.append(lines[i].strip().lstrip(">").strip())
                i += 1
            first = quote_lines[0] if quote_lines else ""
            if m_alert := _MD_ALERT_RE.match(first):
                kind = _ALERT_ALIASES.get(m_alert.group(1).upper(), m_alert.group(1).upper())
                title, body = m_alert.group(2).strip() or None, " ".join(x for x in quote_lines[1:] if x)
                if not body and title:
                    body, title = title, None
                b.add_alert_box(kind, title, body)
            else:
                b.add_alert_box("NOTE", None, " ".join(quote_lines))
            continue

        if m_h := _MD_HEADING_RE.match(s):
            lvl, htxt = len(m_h.group(1)), m_h.group(2).strip()
            if in_references:
                _flush_refs()
            if _MD_REFS_HDR_RE.match(htxt):
                in_references = True
                i += 1
                continue
            if lvl == 1 and (m_ch := _MD_CHAPTER_RE.match(htxt)):
                b.add_chapter(int(m_ch.group(1)), m_ch.group(2).strip(), page_break_before=(b._current_chapter > 0 or bool(b._toc_entries)))
            elif lvl == 1:
                b.add_unnumbered_heading(htxt, page_break_before=b._should_page_break_before_major_block())
            else:
                sec_re, fn = (_MD_SEC_NUM_RE, b.add_section) if lvl == 2 else (_MD_SUB_NUM_RE, b.add_subsection)
                m_sub = sec_re.match(htxt)
                fn(m_sub.group(1), m_sub.group(2)) if m_sub else fn("", htxt)
            i += 1
            continue

        if in_references:
            ref_buffer.append(s)
            i += 1
            continue

        if m_tcap := _MD_TCAP_RE.match(s):
            pending_table_caption = m_tcap.group(1).strip()
            i += 1
            continue

        if is_md_table:
            hdr = [c.strip() for c in s.strip("|").split("|")]
            col_aligns = [
                "C" if (ac.startswith(":") and ac.endswith(":")) else ("R" if ac.endswith(":") else ("L" if ac.startswith(":") else ""))
                for ac in (c.strip() for c in lines[i + 1].strip().strip("|").split("|"))
            ]
            i += 2
            rows = []
            while i < n and lines[i].strip().startswith("|") and lines[i].strip().endswith("|"):
                rows.append([c.strip() for c in lines[i].strip().strip("|").split("|")])
                i += 1
            b.add_table(hdr, rows, caption=pending_table_caption, col_aligns=col_aligns)
            pending_table_caption = None
            continue

        if m_img := _MD_IMG_RE.match(s):
            cap, rel_p = m_img.group(1).strip(), m_img.group(2).strip()
            img_path = Path(rel_p) if Path(rel_p).is_absolute() else (img_root / rel_p)
            if img_path.exists():
                b.add_figure(img_path, caption=cap or img_path.stem)
            else:
                b.add_alert_box("NOTE", "Hình ảnh chờ chèn", f"{cap} ({rel_p})")
            i += 1
            continue

        if m_bul := _MD_BUL_RE.match(raw):
            lvl, content = (1 if len(m_bul.group(1)) >= 2 else 0), m_bul.group(3).strip()
            if m := _MD_BUL_OL_BOLD_RE.match(content):
                body_txt = m.group(4).strip()
                b.add_numbered_item(m.group(1), m.group(2).strip() + (m.group(3) or ""), body_txt, level=lvl, bold_lead=not body_txt)
            elif m := _MD_BUL_OL_PLAIN_RE.match(content):
                _emit_numbered(m.group(1), m.group(2).strip(), lvl)
            elif m := _MD_BUL_LEAD_RE.match(content):
                b.add_bullet(m.group(1), m.group(2), level=lvl)
            else:
                b.add_bullet(content, "", level=lvl)
            i += 1
            continue

        if m_ol := _MD_OL_RE.match(raw):
            _emit_numbered(m_ol.group(2), m_ol.group(3).strip(), 1 if len(m_ol.group(1)) >= 2 else 0)
            i += 1
            continue

        para_lines = [s]
        i += 1
        while i < n and not _is_md_block_start(nxt := lines[i].strip()):
            para_lines.append(nxt)
            i += 1
        b.add_body(" ".join(para_lines))

    _flush_pending_table_caption()
    if in_references:
        _flush_refs()
    return b.save(docx_path)


__all__ = [
    "DutThesisDocxBuilder", "build_standard_cover_meta", "compile_markdown_to_docx",
    "ensure_docx_update_fields", "latex_to_omml_para", "DEFAULT_UNIVERSITY_LINES",
    "DEFAULT_COVER_METADATA_ROWS", "TABLE_THEMES", "ALERT_STYLES",
]
