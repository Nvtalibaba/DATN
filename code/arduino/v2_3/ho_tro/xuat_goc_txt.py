"""Xuất chuoi_goc.xlsx -> chuoi_goc_arduino.txt theo bố cục của goc.txt.

Chạy: python xuat_goc_txt.py
Hoặc: python xuat_goc_txt.py --vao duong_dan.xlsx --ra duong_dan.txt
Đọc sheet đầu, bỏ hàng tiêu đề, lấy 6 cột A..F (q1..q6, độ), bỏ cột t.
Mỗi dòng:   { q1, q2, q3, q4, q5, q6 },  (3 chữ số thập phân).
"""

import argparse
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
FILE_RA_MAC_DINH = HERE / "chuoi_goc_arduino.txt"


def xuat_goc(file_vao=HERE / "chuoi_goc.xlsx", file_ra=FILE_RA_MAC_DINH):
    """Giữ thứ tự các hàng; trả về số bộ góc đã xuất."""
    from openpyxl import load_workbook
    wb = load_workbook(file_vao, read_only=True, data_only=True)
    dong = []
    try:
        for so_hang, hang in enumerate(
            wb.worksheets[0].iter_rows(min_row=2, max_col=6, values_only=True), 2
        ):
            if all(v is None for v in hang):
                continue
            if any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in hang):
                raise ValueError(f"Hàng {so_hang}: cần đủ 6 góc là số hữu hạn ở cột A..F")
            # Giữ cả dấu -0.000 khi làm tròn, giống file mẫu goc.txt.
            le = " " if not dong else "  "
            dong.append(le + "{ " + ", ".join(f"{v:.3f}" for v in hang) + " },")
    finally:
        wb.close()
    if not dong:
        raise ValueError("File Excel không có hàng góc nào sau hàng tiêu đề")
    # Đọc và kiểm tra hết trước khi mở file đích, tránh ghi dở khi dữ liệu lỗi.
    with Path(file_ra).open("w", encoding="utf-8", newline="\r\n") as f:
        f.write("\n".join(dong) + "\n")
    return len(dong)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vao", type=Path, default=HERE / "chuoi_goc.xlsx")
    parser.add_argument("--ra", type=Path, default=FILE_RA_MAC_DINH)
    args = parser.parse_args()
    try:
        n = xuat_goc(args.vao, args.ra)
    except (OSError, ValueError) as e:
        parser.exit(1, f"Khong xuat duoc file: {e}\n")
    print(f"Da xuat {n} bo goc -> {args.ra}")


if __name__ == "__main__":
    main()
