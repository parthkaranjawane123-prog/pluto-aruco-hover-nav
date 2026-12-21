#!/usr/bin/env python3
import argparse

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DICTS = {"tag36h11": cv2.aruco.DICT_APRILTAG_36h11, "tag25h9": cv2.aruco.DICT_APRILTAG_25h9,
         "tag16h5": cv2.aruco.DICT_APRILTAG_16h5}
CELLS = {"tag36h11": 8, "tag25h9": 7, "tag16h5": 6}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--family", default="tag36h11", choices=list(DICTS))
    ap.add_argument("--size", type=float, default=60.0, help="black square side, mm")
    ap.add_argument("--margin", type=float, default=1.5, help="white margin, in cells (>= 1)")
    ap.add_argument("--ids", type=int, nargs="*", default=list(range(10)))
    ap.add_argument("--dpi", type=int, default=600)
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    dic = cv2.aruco.getPredefinedDictionary(DICTS[a.family])
    cells = CELLS[a.family]
    mm = a.dpi / 25.4
    W, H = int(210 * mm), int(297 * mm)
    cell_mm = a.size / cells
    card_mm = a.size + 2 * a.margin * cell_mm
    label_mm = 6.0
    gap_mm = 5.0
    cols = max(1, int((210 - 16 + gap_mm) // (card_mm + gap_mm)))
    rows = max(1, int((297 - 16 + gap_mm) // (card_mm + label_mm + gap_mm)))
    font = ImageFont.load_default(size=int(2.6 * mm))
    pages = []
    ids = list(a.ids)
    while ids:
        page = Image.new("L", (W, H), 255)
        d = ImageDraw.Draw(page)
        for k in range(min(len(ids), cols * rows)):
            tid = ids.pop(0)
            r, c = divmod(k, cols)
            x0 = (8 + c * (card_mm + gap_mm)) * mm
            y0 = (8 + r * (card_mm + label_mm + gap_mm)) * mm
            d.rectangle([x0, y0, x0 + card_mm * mm, y0 + card_mm * mm], outline=170, width=max(1, int(0.15 * mm)))
            px = int(round(a.size * mm))
            tag = cv2.generateImageMarker(dic, tid, px, borderBits=1) if hasattr(cv2, "generateImageMarker") \
                else cv2.aruco.generateImageMarker(dic, tid, px, borderBits=1)
            off = a.margin * cell_mm * mm
            page.paste(Image.fromarray(tag), (int(round(x0 + off)), int(round(y0 + off))))
            d.text((x0, y0 + card_mm * mm + 1.0 * mm), f"{a.family} ID {tid}  {a.size:g} mm  front = top edge", fill=0, font=font)
        pages.append(page)
    out = a.out or f"tags_{a.family}_{a.size:g}mm.pdf"
    pages[0].save(out, save_all=True, append_images=pages[1:], resolution=a.dpi)
    print(f"{out}: {len(pages)} page(s), {cols} x {rows} per page; print at 100 % (no 'fit to page') and measure "
          f"the black square: {a.size:g} mm")


if __name__ == "__main__":
    main()
