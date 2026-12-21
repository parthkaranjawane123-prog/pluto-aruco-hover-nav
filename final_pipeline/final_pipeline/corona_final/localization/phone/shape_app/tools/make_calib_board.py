#!/usr/bin/env python3
"""Generate the A4 chessboard PDF used for Shape Cam camera calibration."""
import argparse
import os

from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

COLS, ROWS, SQ = 10, 7, 25.0


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-o", "--out", default=os.path.join(here, "..", "calib_board_A4.pdf"))
    a = ap.parse_args()
    W, H = landscape(A4)
    c = canvas.Canvas(a.out, pagesize=(W, H))
    c.setTitle("Shape Cam calibration board")
    bw, bh = COLS * SQ * mm, ROWS * SQ * mm
    x0, y0 = (W - bw) / 2, (H - bh) / 2 + 4 * mm
    c.setFillGray(0)
    for r in range(ROWS):
        for k in range(COLS):
            if (r + k) % 2 == 0:
                c.rect(x0 + k * SQ * mm, y0 + r * SQ * mm, SQ * mm, SQ * mm, stroke=0, fill=1)
    c.setFont("Helvetica", 8)
    c.setFillGray(0.35)
    c.drawString(x0, y0 - 6 * mm, f"Shape Cam calibration board: {COLS} x {ROWS} squares of {SQ:.0f} mm "
                 f"({COLS - 1} x {ROWS - 1} inner corners). Print at 100 %, matte, tape flat on card.")
    c.showPage()
    c.save()
    print("wrote", os.path.abspath(a.out))
    asset = os.path.join(here, "..", "app", "src", "main", "assets", "calib_board_A4.pdf")
    if os.path.abspath(a.out) != os.path.abspath(asset):
        with open(a.out, "rb") as src, open(asset, "wb") as dst:
            dst.write(src.read())
        print("copied to", os.path.abspath(asset))


if __name__ == "__main__":
    main()
