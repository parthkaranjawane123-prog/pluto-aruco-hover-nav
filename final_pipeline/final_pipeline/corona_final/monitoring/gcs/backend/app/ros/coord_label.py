def draw_label(cv2, img, u, v, r, name, x, y, z, color_bgr, below=False, scale=1.0):
    lines = [(name, color_bgr), (f"x {x:+.2f}", (235, 235, 230)), (f"y {y:+.2f}", (235, 235, 230)), (f"z {z:.2f}", (235, 235, 230))]
    fs, th_ = 0.36 * scale, max(1, int(scale))
    sizes = [cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, fs, th_)[0] for t, _ in lines]
    lh = max(h for _, h in sizes) + int(4 * scale)
    pad = int(3 * scale)
    w = max(tw for tw, _ in sizes) + 2 * pad + int(3 * scale)
    h = lh * len(lines) + pad
    H, W = img.shape[:2]
    x0 = min(max(2, u - w // 2), W - w - 2)
    y0 = v + r + int(5 * scale) if below or v - r - h - 5 < 0 else v - r - h - int(5 * scale)
    y0 = min(max(2, y0), H - h - 2)
    cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (28, 27, 25), -1)
    cv2.rectangle(img, (x0, y0), (x0 + int(3 * scale), y0 + h), color_bgr, -1)
    for i, (t, col) in enumerate(lines):
        cv2.putText(img, t, (x0 + pad + int(3 * scale), y0 + lh * (i + 1) - int(2 * scale)), cv2.FONT_HERSHEY_SIMPLEX, fs, col, th_, cv2.LINE_AA)
