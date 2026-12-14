"""Plot the POLLEN launch table (Calibration.Pollen) with the same PCHIP curve LaunchTable.java uses.

Standard library only (writes an SVG; open it in any browser). Hover a dot for its exact values.
Usage: python tools/calibration/plot_pollen_table.py [out.svg]
Keep the arrays below in sync with TeamCode/.../aimv3/Calibration.java (Pollen).
"""
import sys

D = [21.70, 27.70, 34.10, 40.01, 46.02, 50.11, 56.85, 62.72, 70.65]
RPM = [2080, 2240, 2280, 2300, 2360, 2380, 2410, 2500, 2620]
HOOD = [.07, .12, .14, .21, .29, .32, .34, .36, .48]

SURFACE, INK, INK2, GRID, BLUE = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df", "#2a78d6"


def sign(v):
    return (v > 0) - (v < 0)


def end_slope(h0, h1, d0, d1):  # LaunchTable.endSlope
    m = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1)
    if sign(m) != sign(d0):
        return 0.0
    if sign(d0) != sign(d1) and abs(m) > 3 * abs(d0):
        return 3 * d0
    return m


def pchip(xs, ys):  # LaunchTable.pchipSlopes + get()
    n = len(xs)
    h = [xs[k + 1] - xs[k] for k in range(n - 1)]
    d = [(ys[k + 1] - ys[k]) / h[k] for k in range(n - 1)]
    m = [0.0] * n
    for k in range(1, n - 1):
        if d[k - 1] * d[k] > 0:
            w1, w2 = 2 * h[k] + h[k - 1], h[k] + 2 * h[k - 1]
            m[k] = (w1 + w2) / (w1 / d[k - 1] + w2 / d[k])
    m[0] = end_slope(h[0], h[1], d[0], d[1])
    m[-1] = end_slope(h[-1], h[-2], d[-1], d[-2])

    def f(x):
        i = 0
        while i < n - 2 and x > xs[i + 1]:
            i += 1
        s = xs[i + 1] - xs[i]
        t = (x - xs[i]) / s
        t2, t3 = t * t, t * t * t
        return ((2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * s * m[i]
                + (-2 * t3 + 3 * t2) * ys[i + 1] + (t3 - t2) * s * m[i + 1])

    return f


def panel(ox, title, ylabel, ys, y_lo, y_hi, y_step, fmt, note):
    """One chart at x offset ox. Plot area 440 x 260."""
    W, H, L, T = 440, 260, 70, 70
    x_lo, x_hi = 20, 75
    px = lambda x: ox + L + (x - x_lo) / (x_hi - x_lo) * W
    py = lambda y: T + H - (y - y_lo) / (y_hi - y_lo) * H
    out = [f'<text x="{ox + 16}" y="40" font-size="16" font-weight="700" fill="{INK}">{title}</text>']
    # grid + y ticks
    y = y_lo
    while y <= y_hi + 1e-9:
        out.append(f'<line x1="{ox + L}" x2="{ox + L + W}" y1="{py(y):.1f}" y2="{py(y):.1f}" stroke="{GRID}" stroke-width="1"/>')
        out.append(f'<text x="{ox + L - 8}" y="{py(y) + 4:.1f}" font-size="11" fill="{INK2}" text-anchor="end">{fmt.format(y)}</text>')
        y += y_step
    for x in range(20, 76, 10):
        out.append(f'<line x1="{px(x):.1f}" x2="{px(x):.1f}" y1="{T}" y2="{T + H}" stroke="{GRID}" stroke-width="1"/>')
        out.append(f'<text x="{px(x):.1f}" y="{T + H + 18}" font-size="11" fill="{INK2}" text-anchor="middle">{x}</text>')
    out.append(f'<text x="{ox + L + W / 2}" y="{T + H + 40}" font-size="12" fill="{INK2}" text-anchor="middle">'
               f'Distance, launcher exit to opening center (in)</text>')
    out.append(f'<text transform="translate({ox + 18},{T + H / 2}) rotate(-90)" font-size="12" fill="{INK2}" '
               f'text-anchor="middle">{ylabel}</text>')
    # PCHIP curve
    f = pchip(D, ys)
    pts = " ".join(f"{px(x):.1f},{py(f(x)):.1f}" for x in [D[0] + (D[-1] - D[0]) * i / 300 for i in range(301)])
    out.append(f'<polyline points="{pts}" fill="none" stroke="{BLUE}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>')
    # table points (2px surface ring), native hover tooltip, larger invisible hit target
    for i, (x, v) in enumerate(zip(D, ys)):
        tip = f"{x:.2f} in: {fmt.format(v)}"
        out.append(f'<g><title>{tip}</title><circle cx="{px(x):.1f}" cy="{py(v):.1f}" r="12" fill="transparent"/>'
                   f'<circle cx="{px(x):.1f}" cy="{py(v):.1f}" r="5" fill="{BLUE}" stroke="{SURFACE}" stroke-width="2"/></g>')
        if i in (0, len(D) - 1):  # selective direct labels: the two ends
            dy = 20 if i == 0 else -12  # first point: below, so the rising curve doesn't run through it
            out.append(f'<text x="{px(x):.1f}" y="{py(v) + dy:.1f}" font-size="11" fill="{INK2}" text-anchor="middle">{fmt.format(v)}</text>')
    out.append(f'<text x="{ox + 16}" y="{T + H + 66}" font-size="11" fill="{INK2}">{note}</text>')
    return out


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "pollen_regression.svg"
    w, h = 1160, 430
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" '
             f'font-family="Segoe UI, Arial, sans-serif">',
             f'<rect width="{w}" height="{h}" fill="{SURFACE}"/>',
             f'<text x="16" y="18" font-size="11" fill="{INK2}">BioBuzz POLLEN launch table, measured 2026-12-11 '
             f'(battery 12.2-12.6 V). Dots = the 9 table points, line = the PCHIP curve the robot uses.</text>']
    parts += panel(0, "Flywheel speed vs distance", "Flywheel target (RPM)", RPM, 2000, 2700, 100, "{:.0f}",
                   "Outside 21.7-70.65 in the shot is refused (no extrapolation).")
    parts += panel(580, "Hood servo vs distance", "Hood servo (lower = hood up)", HOOD, 0, .5, .1, "{:.2f}",
                   "Servo travel .030 (top) to .480 (bottom). 56.85 and 62.72 in are merged duplicate rows.")
    parts.append("</svg>")
    with open(out, "w", encoding="utf-8") as fh:
        fh.write("\n".join(parts))
    print("wrote", out)


if __name__ == "__main__":
    main()
