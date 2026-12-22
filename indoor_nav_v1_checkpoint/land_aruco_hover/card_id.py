import cv2
import numpy as np

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MIN_CARD_PX, MAX_CARD_PX = 25, 70
MIN_SCORE, MIN_MARGIN = 0.60, 0.15


def find_cards(gray):
    """Return every white-card candidate as (cx, cy, width, height)."""
    th = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                               cv2.THRESH_BINARY, 71, -20)
    cards = []
    for c in cv2.findContours(th, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        if not (MIN_CARD_PX <= w <= MAX_CARD_PX
                and MIN_CARD_PX <= h <= MAX_CARD_PX and 0.6 < w / h < 1.6):
            continue
        if cv2.contourArea(c) < 0.6 * w * h:
            continue
        roi = gray[y:y+h, x:x+w]
        if roi[h//3:2*h//3, w//3:2*w//3].mean() > 0.85 * np.percentile(roi, 90):
            continue
        cards.append((x + w / 2, y + h / 2, w, h))
    # Keep RETR_LIST, drop the smaller of any two overlapping card boxes
    cards.sort(key=lambda b: b[2] * b[3], reverse=True)
    kept = []
    for cx, cy, w, h in cards:
        x0, y0, x1, y1 = cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2
        if any(
            x0 < kx + kw / 2 and x1 > kx - kw / 2 and y0 < ky + kh / 2 and y1 > ky - kh / 2
            for kx, ky, kw, kh in kept
        ):
            continue
        kept.append((cx, cy, w, h))
    return kept


def _prep(a):
    a = a.astype(np.float32).ravel()
    return (a - a.mean()) / (a.std() + 1e-6)


_TEMPLATE_CACHE = {}


def _get_templates(ids):
    for i in ids:
        if i not in _TEMPLATE_CACHE:
            t = cv2.GaussianBlur(cv2.aruco.generateImageMarker(DICT, i, 60), (0, 0), 3)
            _TEMPLATE_CACHE[i] = [_prep(np.rot90(t, k)) for k in range(4)]
    return [(i, k, _TEMPLATE_CACHE[i][k]) for i in ids for k in range(4)]


_get_templates((0, 1, 2))


def read_id(gray, cx, cy, w, ids=(0, 1, 2)):
    """Return (id, quarter_turns, score), or None if not confident."""
    r = int(w * 0.32)
    x0, y0 = int(cx) - r, int(cy) - r
    if x0 < 0 or y0 < 0 or x0 + 2 * r > gray.shape[1] or y0 + 2 * r > gray.shape[0]:
        return None
    roi = gray[y0:y0+2*r, x0:x0+2*r]
    th = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)[1]
    cs = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not cs:
        return None
    box = cv2.boxPoints(cv2.minAreaRect(max(cs, key=cv2.contourArea)))
    box = np.roll(box, -int(box.sum(1).argmin()), axis=0).astype(np.float32)
    quad = np.float32([[0, 0], [60, 0], [60, 60], [0, 60]])
    v = _prep(cv2.warpPerspective(roi, cv2.getPerspectiveTransform(box, quad),
                                  (60, 60), flags=cv2.INTER_CUBIC))
    scores = [(float(v @ tmpl) / v.size, i, k) for i, k, tmpl in _get_templates(ids)]
    scores.sort(reverse=True)
    score, best_id, turns = scores[0]
    other = next((s for s, i, _ in scores if i != best_id), 0)
    if score > MIN_SCORE and score - other > MIN_MARGIN:
        return best_id, turns, score
    return None


if __name__ == "__main__":
    import sys
    for path in sys.argv[1:]:
        g = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if g is None:
            print(path, "could not be read")
            continue
        print(path, [(c, read_id(g, *c[:3])) for c in find_cards(g)])
