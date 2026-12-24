"""Pushpak Static Thrust Stand - single Arduino Mega wiring, pictorial schematic.

Run:  python build_wiring_diagram.py
Writes static_stand_single_mega_wiring.svg and .png next to this file.
The PNG is rendered with Qt's SVG renderer (PyQt6), so no browser is needed.

Drawing style (part pictures, coloured strands, ID pills, callouts, legend, connector key,
notes, wire schedule) follows the SAGE pictorial schematic (sagewire/scripts/pictorial).
"""
import math
import sys
import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "static_stand_single_mega_wiring"

# ================================================================== style (from the SAGE schematic)
FAM = {"pack": ("#2f6fde", "Battery power"), "ph": ("#ef8a1f", "Motor phases"),
       "r5": ("#27a35a", "Mega 5 V / GND pins (from USB)"), "sig": ("#6b7385", "Digital signal"),
       "ana": ("#8b4fd6", "Analog / load cell"), "usb": ("#1aa3b8", "USB"), "mech": ("#e0457b", "Mechanical")}
SC = {"RD": "#d8342c", "BK": "#26292f", "YE": "#f0c419", "GN": "#2f9e4f", "BU": "#2b6fd6", "WH": "#f5f6f8",
      "OG": "#f08a24", "BN": "#8a5a2b", "GY": "#9aa1ae", "VT": "#8b4fd6", "GNYE": ("#2f9e4f", "#f0c419")}
GW = {"10": 5.6, "16": 4.2, "18": 3.8, "20": 3.4, "22": 3.1, "24": 2.6, "26": 2.5, "28": 2.2}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def txt(x, y, s, size=12, fill="#1d2330", w=500, anchor="middle", extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" font-weight="{w}" fill="{fill}" '
            f'text-anchor="{anchor}" {extra}>{esc(s)}</text>')


def label(x, y, title, sub=None, anchor="middle", size=17):
    o = txt(x, y, title, size, "#1d2330", 700, anchor)
    if sub:
        o += txt(x, y + size * 0.95, sub, size * 0.68, "#5a6375", 500, anchor)
    return o


def shadow_rect(x, y, w, h, r=8, fill="#2a2f3a", stroke="#11141a", sw=1.5, dashed=False):
    d = ' stroke-dasharray="8 5"' if dashed else ""
    return (f'<rect x="{x+3}" y="{y+5}" width="{w}" height="{h}" rx="{r}" fill="#0b0e14" opacity=".14"/>'
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}/>')


def dashed_frame(x, y, w, h, r=10, pad=8):
    return (f'<rect x="{x-pad}" y="{y-pad}" width="{w+2*pad}" height="{h+2*pad}" rx="{r}" fill="none" '
            f'stroke="#8a93a6" stroke-width="1.4" stroke-dasharray="7 5"/>')


def pad(x, y, w=14, h=12, lab=None, lab_dx=0, lab_dy=-10, color="#f2f2f2", anchor="middle", size=10):
    o = f'<rect x="{x-w/2:.1f}" y="{y-h/2:.1f}" width="{w}" height="{h}" rx="2" fill="#d9a441" stroke="#7a5a15"/>'
    if lab:
        o += txt(x + lab_dx, y + lab_dy, lab, size, color, 800, anchor)
    return o


# ------------------------------------------------------------------ geometry (SAGE)
def offset_poly(p, d):
    if d == 0:
        return p
    out = []
    for i in range(len(p)):
        ns = []
        for a, b in ((p[i-1], p[i]) if i > 0 else (None, None), (p[i], p[i+1]) if i < len(p)-1 else (None, None)):
            if a is None:
                continue
            dx, dy = b[0]-a[0], b[1]-a[1]
            L = math.hypot(dx, dy) or 1
            ns.append((-dy/L, dx/L))
        if len(ns) == 1:
            n = ns[0]
            k = 1
        else:
            n = (ns[0][0]+ns[1][0], ns[0][1]+ns[1][1])
            k = 1/(1+ns[0][0]*ns[1][0]+ns[0][1]*ns[1][1]+1e-9)
        out.append((p[i][0]+n[0]*d*k, p[i][1]+n[1]*d*k))
    return out


def rounded(p, r=16):
    d = f"M{p[0][0]:.1f} {p[0][1]:.1f}"
    for i in range(1, len(p)-1):
        a, b, c = p[i-1], p[i], p[i+1]
        l1, l2 = math.dist(a, b), math.dist(b, c)
        rr = min(r, l1/2, l2/2)
        if rr < 0.5:
            d += f" L{b[0]:.1f} {b[1]:.1f}"
            continue
        p1 = (b[0]-(b[0]-a[0])/l1*rr, b[1]-(b[1]-a[1])/l1*rr)
        p2 = (b[0]+(c[0]-b[0])/l2*rr, b[1]+(c[1]-b[1])/l2*rr)
        d += f" L{p1[0]:.1f} {p1[1]:.1f} Q{b[0]:.1f} {b[1]:.1f} {p2[0]:.1f} {p2[1]:.1f}"
    return d + f" L{p[-1][0]:.1f} {p[-1][1]:.1f}"


def point_at(p, t):
    L = sum(math.dist(a, b) for a, b in zip(p, p[1:]))
    s = L*t
    for a, b in zip(p, p[1:]):
        l = math.dist(a, b)
        if s <= l:
            return (a[0]+(b[0]-a[0])*s/l, a[1]+(b[1]-a[1])*s/l)
        s -= l
    return p[-1]


# ------------------------------------------------------------------ layers
L_PARTS, L_THICK, L_THIN, L_TOP, L_PILL, L_CALL = [], [], [], [], [], []
PILL = {}


def wire(cid, pts, colors, gauge="26", fam="sig", t=0.5, pill=True, dashed=False, pill_at=None):
    width = GW.get(gauge, 2.5)
    n = len(colors)
    gap = width + 1.3
    tgt = L_THICK if width >= 3.8 else L_THIN
    g = []
    for i, col in enumerate(colors):
        d = rounded(offset_poly(pts, (i - (n-1)/2) * gap), 18)
        dash = ' stroke-dasharray="14 7"' if dashed else ""
        g.append(f'<path d="{d}" fill="none" stroke="#1b1e24" stroke-width="{width+1.8:.1f}" '
                 f'stroke-linecap="round" stroke-linejoin="round"{dash}/>')
        cc = SC[col]
        if isinstance(cc, tuple):
            g.append(f'<path d="{d}" fill="none" stroke="{cc[0]}" stroke-width="{width:.1f}" stroke-linecap="round" stroke-linejoin="round"/>')
            g.append(f'<path d="{d}" fill="none" stroke="{cc[1]}" stroke-width="{width:.1f}" stroke-dasharray="7 7"/>')
        else:
            g.append(f'<path d="{d}" fill="none" stroke="{cc}" stroke-width="{width:.1f}" '
                     f'stroke-linecap="round" stroke-linejoin="round"{dash}/>')
    tgt.append("".join(g))
    if pill:
        pos = pill_at or point_at(pts, t)
        add_pill(pos[0], pos[1], cid, fam, dashed)
        PILL[cid] = pos


def add_pill(x, y, s, fam, dashed=False):
    col = FAM[fam][0]
    w = 9 + 7.6 * len(s)
    da = ' stroke-dasharray="4 3"' if dashed else ""
    L_PILL.append(f'<rect x="{x-w/2:.1f}" y="{y-11}" width="{w:.1f}" height="22" rx="11" fill="{col}" '
                  f'stroke="#fff" stroke-width="2.2"{da}/>' + txt(x, y + 4.5, s, 12.5, "#fff", 800))


def callout(x, y, ids, fam, title, lines, w=400, anchor=None, dashed=False):
    lh = 17
    h = 40 + lh * len(lines) + 4
    pw = 10 + 7.3 * len(ids)
    da = ' stroke-dasharray="6 4"' if dashed else ""
    o = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="#ffffff" stroke="#c4cad6" stroke-width="1.4"{da}/>',
         f'<rect x="{x+12}" y="{y+11}" width="{pw:.1f}" height="21" rx="10.5" fill="{FAM[fam][0]}"/>',
         txt(x + 12 + pw/2, y + 26, ids, 11.5, "#fff", 800),
         txt(x + 20 + pw, y + 26.5, title, 14, "#1d2330", 750, "start")]
    for i, l in enumerate(lines):
        o.append(txt(x + 14, y + 52 + i*lh, l, 12.5, "#3d4555", 500, "start"))
    if anchor:
        ax, ay = PILL.get(anchor, anchor) if isinstance(anchor, str) else anchor
        bx = min(max(ax, x), x + w)
        by = min(max(ay, y), y + h)
        if x < ax < x + w:
            by = y if ay < y else y + h
        elif y < ay < y + h:
            bx = x if ax < x else x + w
        L_CALL.insert(0, f'<line x1="{bx:.1f}" y1="{by:.1f}" x2="{ax:.1f}" y2="{ay:.1f}" stroke="#4a5263" stroke-width="1.3"/>'
                         f'<circle cx="{ax:.1f}" cy="{ay:.1f}" r="3" fill="#4a5263"/>')
    L_CALL.append("".join(o))
    return h


# ================================================================== parts
def motor(cx, cy, r=100, prop=215, name="", sub=""):
    o = [f'<circle cx="{cx}" cy="{cy}" r="{prop}" fill="#eef1f6" stroke="#b7bfcd" stroke-width="1.6" stroke-dasharray="10 8"/>']
    for a in (35, 215):
        t = math.radians(a)
        x2, y2 = cx + math.cos(t) * prop * 0.92, cy + math.sin(t) * prop * 0.92
        nx, ny = -math.sin(t) * 24, math.cos(t) * 24
        o.append(f'<path d="M{cx+nx*.4:.1f} {cy+ny*.4:.1f} Q{(cx+x2)/2+nx:.1f} {(cy+y2)/2+ny:.1f} {x2:.1f} {y2:.1f} '
                 f'Q{(cx+x2)/2-nx*.6:.1f} {(cy+y2)/2-ny*.6:.1f} {cx-nx*.4:.1f} {cy-ny*.4:.1f}Z" fill="#d6dbe4" stroke="#aab2c0" stroke-width="1.2"/>')
    o.append(f'<circle cx="{cx+4}" cy="{cy+7}" r="{r}" fill="#0b0e14" opacity=".16"/>')
    o.append(f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="#2b2f37" stroke="#11141a" stroke-width="2"/>')
    o.append(f'<circle cx="{cx}" cy="{cy}" r="{r*0.86}" fill="#c96a24" stroke="#7a3d10" stroke-width="1.5"/>')
    for k in range(14):
        t = 2 * math.pi * k / 14
        x1, y1 = cx + math.cos(t) * r * 0.42, cy + math.sin(t) * r * 0.42
        x2, y2 = cx + math.cos(t) * r * 0.80, cy + math.sin(t) * r * 0.80
        o.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#3a2412" stroke-width="{r*0.13:.1f}" stroke-linecap="round"/>')
    o.append(f'<circle cx="{cx}" cy="{cy}" r="{r*0.36}" fill="#3a3f49" stroke="#1b1e24" stroke-width="1.5"/>')
    o.append('<polygon points="' + " ".join(f"{cx+math.cos(math.radians(60*k+30))*r*0.16:.1f},{cy+math.sin(math.radians(60*k+30))*r*0.16:.1f}" for k in range(6))
             + '" fill="#b9bfca" stroke="#555" stroke-width="1"/>')
    if name:
        o.append(label(cx, cy + prop + 30, name, sub, size=17))
    return "".join(o)


def apd_esc(x, y, w=200, h=90):
    """APD 120F3: power pads (+, -) on the left, phases A B C on the right, T S G pads on the bottom edge."""
    o = [shadow_rect(x, y, w, h, 6, "#14171d", "#000", 1.4)]
    o.append(f'<rect x="{x+28}" y="{y+12}" width="{w-56}" height="{h-24}" rx="3" fill="#20242c" stroke="#3a3f4a"/>')
    o.append(txt(x + w/2, y + h/2 - 6, "APD", 16, "#f2f2f2", 800))
    o.append(txt(x + w/2, y + h/2 + 11, "120F3", 10.5, "#c9ced8", 600))
    o.append(txt(x + w/2, y + h/2 + 23, "120 A", 8, "#9aa1ae", 500))
    for i, lab in enumerate(("A", "B", "C")):
        yy = y + 22 + i * 23
        o.append(f'<rect x="{x+w-17}" y="{yy-6}" width="14" height="12" rx="2" fill="#d9a441" stroke="#7a5a15"/>')
        o.append(txt(x + w - 10, yy + 3.5, lab, 8, "#3a2b05", 700))
    for i, lab in enumerate(("+", "−")):
        yy = y + 28 + i * 34
        o.append(f'<rect x="{x+2}" y="{yy-9}" width="16" height="18" rx="2" fill="#d9a441" stroke="#7a5a15"/>')
        o.append(txt(x + 10, yy + 4.5, lab, 12, "#3a2b05", 800))
    for i, lab in enumerate(("T", "S", "G")):
        xx = x + w/2 - 22 + i * 22
        o.append(f'<rect x="{xx-6}" y="{y+h-10}" width="12" height="9" rx="1.5" fill="#d9a441" stroke="#7a5a15"/>')
        o.append(txt(xx, y + h + 13, lab, 9.5, "#5a6375", 800))
    o.append(label(x + w/2, y - 16, "ESC · APD 120F3", "no BEC · signal pads T / S / G", size=15))
    return "".join(o)


def cap(cx, cy, h=46, wdt=22):
    return (f'<rect x="{cx-wdt/2}" y="{cy-h/2}" width="{wdt}" height="{h}" rx="5" fill="#2156a8" stroke="#0f2c5a" stroke-width="1.3"/>'
            f'<rect x="{cx+wdt/2-7}" y="{cy-h/2+2}" width="5" height="{h-4}" rx="2" fill="#c8d6ee" opacity=".8"/>'
            f'<ellipse cx="{cx}" cy="{cy-h/2+1}" rx="{wdt/2-1}" ry="3" fill="#9aa8bf"/>')


def battery(x, y, w=250, h=150):
    o = [shadow_rect(x, y, w, h, 14, "#1f232b", "#0b0d11", 2)]
    o.append(f'<rect x="{x+14}" y="{y+16}" width="{w-28}" height="{h-32}" rx="8" fill="#f7f8fb" stroke="#c9ced8"/>')
    o.append(f'<rect x="{x+14}" y="{y+16}" width="{w-28}" height="26" rx="8" fill="#2f6fde"/>')
    o.append(f'<rect x="{x+14}" y="{y+30}" width="{w-28}" height="12" fill="#2f6fde"/>')
    o.append(txt(x + 24, y + 34, "Battery pack", 11.5, "#fff", 700, "start"))
    o.append(txt(x + 24, y + 80, "LiPo", 30, "#1d2330", 800, "start"))
    o.append(txt(x + 24, y + 102, "cell count per test (ESC max 12S)", 9.5, "#5a6375", 500, "start"))
    o.append(f'<polygon points="{x+w-46},{y+94} {x+w-34},{y+72} {x+w-22},{y+94}" fill="#f2c12e" stroke="#7a5a15"/>')
    o.append(txt(x + w - 34, y + 91, "!", 12, "#1d2330", 800))
    return "".join(o)


def xt90(cx, cy, vertical=True):
    w, h = (22, 40) if vertical else (40, 22)
    return (f'<rect x="{cx-w/2:.1f}" y="{cy-h/2:.1f}" width="{w}" height="{h}" rx="3" fill="#f2c12e" stroke="#7a5a15" stroke-width="1.3"/>'
            f'<rect x="{cx-w/2+4:.1f}" y="{cy-h/2+4:.1f}" width="{w-8}" height="{h-8}" rx="2" fill="#e2a91a"/>')


def gh(cx, cy, n=6, vertical=False):
    w = 6 + n * 3.5
    if vertical:
        return f'<rect x="{cx-6}" y="{cy-w/2:.1f}" width="12" height="{w:.1f}" rx="1.5" fill="#f4f4f4" stroke="#6a7385"/>'
    return f'<rect x="{cx-w/2:.1f}" y="{cy-6}" width="{w:.1f}" height="12" rx="1.5" fill="#f4f4f4" stroke="#6a7385"/>'


def dupont(cx, cy, n=1):
    w = 4 + n * 8
    return f'<rect x="{cx-w/2:.1f}" y="{cy-5}" width="{w:.1f}" height="10" rx="1.5" fill="#16181d" stroke="#000"/>'


def hx711(x, y, w=170, h=150):
    o = [shadow_rect(x, y, w, h, 6, "#1f7a3f", "#0e3b25", 1.6)]
    o.append(f'<rect x="{x+w/2-26}" y="{y+h/2-22}" width="52" height="44" rx="3" fill="#16181d"/>')
    o.append(txt(x + w/2, y + h/2 + 4, "HX711", 11, "#d6e9dd", 800))
    o.append(label(x + w/2, y - 30, "HX711 load-cell amplifier", "next to the Mega · 10 SPS", size=14))
    return "".join(o)


def load_cell(x, y, w=520, h=56):
    o = [shadow_rect(x, y, w, h, 6, "#c9ced8", "#6a7385", 1.6)]
    for dx in (34, 74, w - 74, w - 34):
        o.append(f'<circle cx="{x+dx}" cy="{y+h/2}" r="9" fill="#8d95a3" stroke="#59606d"/>')
    o.append(f'<rect x="{x+w/2-62}" y="{y+10}" width="124" height="{h-20}" rx="6" fill="#f5f6f8" stroke="#9aa1ae"/>')
    o.append(txt(x + w/2, y + h/2 + 4, "strain gauges", 10, "#5a6375", 700))
    return "".join(o)


def stand_base(x, y, w, h):
    o = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" fill="#9aa1ae" stroke="#4a5263" stroke-width="1.4"/>']
    for k in range(-h, w, 12):
        x1, y1 = x + max(k, 0), y + max(-k, 0)
        x2, y2 = x + min(k + h, w), y + min(h, h - (k + h - w) if k + h > w else h)
        o.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#6d7585" stroke-width="1"/>')
    return "".join(o)


def mauch(x, y, w=180, h=100):
    o = [shadow_rect(x, y, w, h, 6, "#16181d", "#000", 1.6)]
    o.append(f'<rect x="{x}" y="{y+22}" width="{w}" height="14" fill="#c87533" stroke="#7a3d10"/>')
    o.append(f'<rect x="{x}" y="{y+62}" width="{w}" height="14" fill="#c87533" stroke="#7a3d10"/>')
    o.append(txt(x + w/2, y + 52, "MAUCH 200 A", 11, "#f2f2f2", 800))
    o.append(label(x + w/2, y + h + 26, "Mauch current / voltage sensor", "inline in the battery leads", size=14))
    return "".join(o)


def rpm_sensor(x, y, w=150, h=60):
    o = [shadow_rect(x, y, w, h, 10, "#1f232b", "#0b0d11", 1.6)]
    o.append(txt(x + w/2, y + 26, "HOBBYWING", 11, "#f2f2f2", 800))
    o.append(txt(x + w/2, y + 42, "RPM · back-EMF", 9, "#9aa1ae", 600))
    o.append(label(x + w/2, y + h + 26, "Hobbywing brushless RPM sensor", "reads the motor phases", size=14))
    return "".join(o)


def laptop(x, y, w=300, h=190):
    o = [shadow_rect(x, y, w, h, 10, "#2b2f37", "#11141a", 1.8)]
    o.append(f'<rect x="{x+12}" y="{y+12}" width="{w-24}" height="{h-24}" rx="4" fill="#0f1218"/>')
    o.append(f'<rect x="{x+12}" y="{y+12}" width="44" height="{h-24}" fill="#161a22"/>')
    o.append(f'<rect x="{x+66}" y="{y+24}" width="{w-90}" height="44" rx="4" fill="#1b212b"/>')
    o.append(f'<polyline points="{x+72},{y+58} {x+110},{y+46} {x+150},{y+52} {x+190},{y+34} {x+w-30},{y+40}" fill="none" stroke="#4d8df6" stroke-width="2"/>')
    for i in range(3):
        o.append(f'<rect x="{x+66+i*68}" y="{y+80}" width="60" height="44" rx="4" fill="#1b212b"/>')
    o.append(f'<rect x="{x+w-96}" y="{y+136}" width="70" height="24" rx="4" fill="#d8342c"/>')
    o.append(txt(x + w - 61, y + 152, "STOP", 10, "#fff", 800))
    o.append(f'<path d="M{x-24} {y+h} L{x+w+24} {y+h} L{x+w+8} {y+h+22} L{x-8} {y+h+22} Z" fill="#3a3f49" stroke="#11141a"/>')
    o.append(label(x + w/2, y + h + 54, "Laptop", "Pushpak Static Thrust Stand app · one COM port", size=15))
    return "".join(o)


def insulator(x, y, w, h):
    return (f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="3" fill="#ead9a7" stroke="#9c7f2c" stroke-width="1.4"/>'
            + txt(x + w/2, y + h/2 + 4, "insulating plate", 10, "#6a5212", 800))


def mega(x, y, w=640, h=300):
    """Arduino Mega 2560, USB on the left. Header order follows the real board; spacing is pictorial."""
    o = [shadow_rect(x, y, w, h, 10, "#1d5fae", "#0d2f5c", 1.8)]
    o.append(f'<rect x="{x+120}" y="{y+16}" width="{w-170}" height="18" rx="2" fill="#16181d"/>')       # top digital header
    o.append(f'<rect x="{x+130}" y="{y+h-34}" width="{w-180}" height="18" rx="2" fill="#16181d"/>')     # power + analog header
    o.append(f'<rect x="{x+w-34}" y="{y+40}" width="22" height="{h-80}" rx="2" fill="#16181d"/>')      # end double header
    o.append(txt(x + w - 23, y + h/2 + 4, "22–53", 9, "#9aa1ae", 700, extra=f'transform="rotate(-90 {x+w-23} {y+h/2})"'))
    # ICSP 2x3
    ix, iy = x + w - 150, y + 120
    o.append(f'<rect x="{ix}" y="{iy}" width="34" height="50" rx="2" fill="#16181d"/>')
    for r_ in range(3):
        for c_ in range(2):
            o.append(f'<circle cx="{ix+10+c_*14}" cy="{iy+11+r_*14}" r="3.2" fill="#d9a441"/>')
    o.append(txt(ix + 17, iy + 66, "ICSP", 9.5, "#c7d6ec", 800))
    o.append(f'<rect x="{x+w/2-75}" y="{y+h/2-40}" width="100" height="86" rx="4" fill="#1b1e24" stroke="#000"/>')
    o.append(txt(x + w/2 - 25, y + h/2 - 2, "ATmega", 12, "#c9ced8", 700))
    o.append(txt(x + w/2 - 25, y + h/2 + 15, "2560", 12, "#c9ced8", 700))
    o.append(txt(x + 110, y + h/2 + 22, "ARDUINO", 20, "#ffffff", 800, "start"))
    o.append(txt(x + 110, y + h/2 + 44, "MEGA 2560", 16, "#e7f0fb", 700, "start"))
    o.append(f'<rect x="{x-22}" y="{y+70}" width="62" height="56" rx="3" fill="#c9ced8" stroke="#6a7385" stroke-width="1.4"/>')
    o.append(f'<rect x="{x-14}" y="{y+82}" width="40" height="32" rx="2" fill="#8d95a3"/>')
    o.append(txt(x + 48, y + 64, "USB-B", 10, "#e7f0fb", 800, "start"))
    o.append(f'<rect x="{x-14}" y="{y+h-90}" width="52" height="46" rx="3" fill="#16181d" stroke="#000"/>')
    o.append(txt(x + 22, y + h - 30, "DC jack: not used", 9.5, "#c7d6ec", 600, "start"))
    return "".join(o)


def e18(x, y, w=124, h=34):
    """E18-D80NK: M18 threaded body, lens on the right, cable leaves on the left."""
    o = [shadow_rect(x, y, w, h, 6, "#e9dfc4", "#8a7a4c", 1.4)]
    for k in range(10, w - 24, 7):
        o.append(f'<line x1="{x+k}" y1="{y+2}" x2="{x+k+4}" y2="{y+h-2}" stroke="#b9a874" stroke-width="1"/>')
    for nx in (x + 24, x + 70):
        o.append(f'<rect x="{nx}" y="{y-6}" width="12" height="{h+12}" rx="2" fill="#2b2f37" stroke="#11141a"/>')
    o.append(f'<rect x="{x+w-14}" y="{y+3}" width="14" height="{h-6}" rx="3" fill="#1b1e24"/>')
    o.append(f'<circle cx="{x+w-7}" cy="{y+h/2}" r="5" fill="#d8342c" opacity=".85"/>')
    o.append(f'<line x1="{x+w+4}" y1="{y+h/2}" x2="{x+w+70}" y2="{y+h/2}" stroke="#d8342c" stroke-width="2" stroke-dasharray="6 5"/>')
    o.append(label(x + w/2, y + h + 30, "E18-D80NK optical RPM sensor", "aimed at the blade path", size=14))
    return "".join(o)


# ================================================================== LAYOUT
W = 2560
P = L_PARTS
MX, MY = 600, 250
P.append(f'<rect x="1610" y="40" width="910" height="1310" rx="18" fill="#e9edf3" stroke="#aab2c0" stroke-width="1.6" stroke-dasharray="12 8"/>')
P.append(txt(2495, 72, "THRUST STAND (mechanical)", 14, "#5a6375", 800, "end"))
P.append(laptop(70, 250))
P.append(mega(MX, MY))

# Mega pins used: (x, y, label, side)  side: t = top header, b = power/analog header, r = end header / ICSP
PINS = [(740, MY, "GND", "t"), (800, MY, "D11", "t"), (1050, MY, "D2", "t"), (1160, MY, "D20", "t"),
        (760, MY + 300, "5V", "b"), (790, MY + 300, "GND", "b"), (820, MY + 300, "GND", "b"),
        (900, MY + 300, "A0", "b"), (930, MY + 300, "A1", "b"),
        (1240, 300, "5V", "r"), (1240, 322, "5V", "r"), (1240, 343, "D22", "r"), (1240, 363, "D24", "r"),
        (1240, 385, "ICSP GND", "r"), (1240, 415, "ICSP 5V", "r"),
        (1240, 475, "GND", "r"), (1240, 500, "GND (spare)", "r")]
for px, py, lab, side in PINS:
    if side == "t":
        P.append(pad(px, py, 12, 12, lab, 0, 30, size=9.5))
    elif side == "b":
        P.append(pad(px, py, 12, 12, lab, 0, -14, size=9.5))
    else:
        P.append(pad(px, py, 14, 11, lab, -34 if lab.startswith(("ICSP", "GND (")) else -30, 4, size=9, anchor="end"))
# ICSP hint lines (the two jumpers plug onto ICSP pins 6 and 2)
P.append('<path d="M1114 381 L1205 385 M1114 409 L1205 415" stroke="#d9a441" stroke-width="1.2" stroke-dasharray="3 3" fill="none"/>')

P.append(hx711(1340, 60, 170, 135))
HXL = {"GND": 90, "DT": 115, "SCK": 140, "VCC": 170}
for k, py in HXL.items():
    P.append(pad(1340, py, 12, 10, k, 26, 4, "#d6e9dd", size=9.5))
for k, py in {"E+": 90, "E−": 115, "A−": 140, "A+": 170}.items():
    P.append(pad(1510, py, 12, 10, k, -24, 4, "#d6e9dd", size=9.5))

P.append(battery(70, 880))
P.append(xt90(352, 955))
P.append(mauch(560, 905))
P.append(gh(642, 895, 6))
P.append(cap(915, 880))
P.append(txt(890, 870, "ESC's own cap", 10, "#5a6375", 700, "end"))
EX, EY = 1080, 915
P.append(apd_esc(EX, EY))

P.append(stand_base(1640, 470, 60, 120))
P.append(load_cell(1700, 502))
P.append(insulator(2120, 558, 120, 26))
P.append(f'<rect x="2160" y="584" width="40" height="300" rx="4" fill="#59606d" stroke="#2b2f37" stroke-width="1.4"/>')
P.append(txt(2150, 770, "motor mount", 10, "#5a6375", 700, "end"))
P.append(label(1960, 470, "Load cell (bar)", "fixed end left · motor end right", size=14))
MOT = (2180, 975)
P.append(motor(*MOT, prop=190, name="Motor + propeller", sub="on the insulated mount"))
P.append(f'<rect x="2160" y="840" width="40" height="60" rx="4" fill="#59606d" stroke="#2b2f37" stroke-width="1.4"/>')
P.append(e18(1830, 773))
P.append(rpm_sensor(1680, 1080))

# ================================================================== WIRES
wire("USB 01", [(370, 348), (578, 348)], ["GY"], "22", "usb")
# HX711 <-> Mega (4 jumpers)
wire("LC 02", [(740, MY - 6), (740, 90), (1334, 90)], ["BK"], "26", "sig", pill_at=(740, 165))
wire("LC 02", [(1246, 363), (1278, 363), (1278, 115), (1334, 115)], ["YE"], "26", "sig", pill=False)
wire("LC 02", [(1246, 343), (1294, 343), (1294, 140), (1334, 140)], ["WH"], "26", "sig", pill=False)
wire("LC 02", [(1246, 300), (1310, 300), (1310, 170), (1334, 170)], ["RD"], "26", "sig", pill=False)
# load cell -> HX711
wire("LC 01", [(1700, 530), (1630, 530), (1630, 130), (1516, 130)], ["RD", "BK", "WH", "GN"], "26", "ana", pill_at=(1630, 330))
# E18-D80NK: black -> D20, brown -> end 5V, blue -> ICSP GND
wire("OPT 01", [(1160, MY - 6), (1160, 215), (1590, 215), (1590, 777), (1826, 777)], ["BK"], "26", "sig", pill=False)
wire("OPT 01", [(1246, 322), (1560, 322), (1560, 790), (1826, 790)], ["BN"], "26", "sig", pill=False)
wire("OPT 01", [(1246, 385), (1545, 385), (1545, 803), (1826, 803)], ["BU"], "26", "sig", pill_at=(1720, 790))
# Hobbywing output: signal -> D2, + -> ICSP 5V, - -> end GND
wire("RPM 02", [(1050, MY - 6), (1050, 228), (1575, 228), (1575, 1095), (1676, 1095)], ["WH"], "26", "sig", pill=False)
wire("RPM 02", [(1246, 415), (1530, 415), (1530, 1110), (1676, 1110)], ["RD"], "26", "sig", pill=False)
wire("RPM 02", [(1246, 475), (1515, 475), (1515, 1125), (1676, 1125)], ["BK"], "26", "sig", pill_at=(1605, 1110))
# Hobbywing pickups to two phases
wire("RPM 01", [(1767, 1080), (1767, 968)], ["YE", "BU"], "26", "ph")
# Mauch 6-pin cable: bundle, then I -> A0, V -> A1, GND -> GND, 5 V -> 5V (conditional)
wire("MCH 01", [(642, 889), (642, 760)], ["RD", "BK", "YE", "GN"], "26", "ana", pill_at=(642, 830))
wire("MCH 01", [(636.3, 760), (636.3, 610), (760, 610), (760, MY + 306)], ["RD"], "26", "ana", pill=False, dashed=True)
wire("MCH 01", [(640.1, 760), (640.1, 630), (820, 630), (820, MY + 306)], ["BK"], "26", "ana", pill=False)
wire("MCH 01", [(643.9, 760), (643.9, 650), (900, 650), (900, MY + 306)], ["YE"], "26", "ana", pill=False)
wire("MCH 01", [(647.7, 760), (647.7, 670), (930, 670), (930, MY + 306)], ["GN"], "26", "ana", pill=False)
# ESC signal pair: twisted to the left of the Mauch, then S -> D11 (top), G -> GND (bottom)
wire("SIG 01", [(1191, 1010), (1191, 1075), (530, 1075), (530, 600)], ["WH", "BK"], "26", "sig", pill_at=(1000, 1075))
wire("SIG 01", [(528.05, 600), (528.05, 200), (800, 200), (800, MY - 6)], ["WH"], "26", "sig", pill=False)
wire("SIG 01", [(531.95, 600), (531.95, 575), (790, 575), (790, MY + 306)], ["BK"], "26", "sig", pill=False)
# power chain
wire("PWR 01", [(320, 955), (340, 955)], ["RD", "BK"], "10", "pack", pill=False)
wire("PWR 01", [(364, 955), (560, 955)], ["RD", "BK"], "10", "pack", t=0.5)
wire("PWR 02", [(740, 955), (1080, 955)], ["RD", "BK"], "10", "pack", t=0.65)
wire("PWR 03", [(915, 903), (915, 949)], ["RD", "BK"], "16", "pack", pill_at=(880, 925))
wire("PH 01", [(EX + 200, 960), (1900, 960), (1900, MOT[1]), (MOT[0] - 100, MOT[1])], ["YE", "GN", "BU"], "10", "ph", pill_at=(1470, 960))
add_pill(2180, 610, "MECH 01", "mech")
PILL["MECH 01"] = (2180, 610)

# ================================================================== CALLOUTS
C = callout
C(70, 40, "LC 02", "sig", "HX711 to Mega (4 jumpers)", [
    "GND → top-header GND · DT → D24 · SCK → D22",
    "VCC → end-header 5V · jumpers as short as possible"], 440, "LC 02")
C(1660, 100, "LC 01", "ana", "Load cell to HX711", [
    "Load cell's own 4 wires: E+ RD, E− BK, A− WH, A+ GN (check)",
    "Shielded cable if you have one: shield → HX711 GND end only",
    "Keep it away from the phase wires; cross them at right angles"], 540, "LC 01")
C(70, 540, "USB 01", "usb", "Mega USB-B to laptop", [
    "The only PC link: powers the Mega and every sensor",
    "One COM port, 115200 baud · sensors draw well under 100 mA"], 440, "USB 01")
C(70, 660, "MCH 01", "ana", "Mauch 6-pin cable → Mega", [
    "I → A0, V → A1 · GND → Mega GND (power header)",
    "5 V (dashed) → Mega 5V only if the sensor needs supply",
    "Pin order: check the Mauch label / manual"], 440, "MCH 01")
C(70, 1110, "PWR 01 · 02", "pack", "Pack → Mauch sensor → ESC", [
    "10 AWG × 2 · RD/BK (as fitted) · short",
    "XT90 → Mauch pads → ESC + / −",
    "Unplug + and − together (XT90): never open the − lead alone"], 470, "PWR 01")
C(560, 1110, "PWR 03", "pack", "ESC input capacitor", [
    "The ESC's own capacitor at its + / − pads",
    "Keep its leads short",
    "Cuts supply ripple and ground bounce"], 380, "PWR 03")
C(960, 1110, "SIG 01", "sig", "ESC signal pair", [
    "Twist WH/BK together, run along the power leads",
    "S → D11 (top header) · G → Mega GND (power header)",
    "A/B test: also try without the G wire"], 470, "SIG 01")
C(1650, 640, "OPT 01", "sig", "E18-D80NK optical RPM sensor", [
    "Brown → end-header 5V · Blue → ICSP GND · Black → D20",
    "NPN output: pull-up in firmware · pulses/rev = blades",
    "≈ 250 Hz max: about 7,500 rpm with a 2-blade prop"], 480, "OPT 01")
C(2215, 640, "MECH 01", "mech", "Insulate the mount", [
    "Any non-conductive spacer you have",
    "(wood, plastic, 3D print) + nylon screws",
    "Meter: no continuity motor ↔ load cell"], 300, "MECH 01")
C(1580, 1240, "RPM 02", "sig", "Hobbywing RPM sensor output", [
    "Signal → D2 · + → ICSP 5V · − → end-header GND",
    "Check its label: supply range and output type"], 430, "RPM 02")
C(1100, 1240, "PH 01", "ph", "ESC phases A B C to motor", [
    "Motor leads, 4 mm bullets (or as fitted)",
    "Swap any two to reverse rotation",
    "Keep 10–15 cm from the load-cell wires"], 420, "PH 01")
C(2030, 1240, "RPM 01", "ph", "Hobbywing pickups", [
    "Two leads to any two motor phases",
    "Pulses/rev = motor pole pairs (magnets ÷ 2)"], 460, "RPM 01")

DRAW = (["<g>"] + L_PARTS + ["</g><g>"] + L_THICK + L_THIN + ["</g><g>"] + L_TOP + ["</g><g>"] + L_CALL
        + ["</g><g>"] + L_PILL + ["</g>"])


# ================================================================== SHEET: title, legend, key, pin map, notes, schedule
def box(x, y, w, h, title=None):
    o = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="#ffffff" stroke="#d3d8e2" stroke-width="1.4"/>'
    if title:
        o += txt(x + 22, y + 32, title, 13, "#5a6375", 800, "start")
    return o


def pill_svg(x, y, s, fam, dashed=False, h=21):
    w = 10 + 7.3 * len(s)
    da = ' stroke-dasharray="4 3" stroke="#fff" stroke-width="1.6"' if dashed else ""
    return (f'<rect x="{x:.1f}" y="{y-h/2:.1f}" width="{w:.1f}" height="{h}" rx="{h/2}" fill="{FAM[fam][0]}"{da}/>'
            + txt(x + w/2, y + 4.3, s, 11.5, "#fff", 800)), w


S2 = []
Y0 = 1420
S2.append(txt(60, Y0 + 50, "Pushpak Static Thrust Stand · single Arduino Mega wiring, pictorial schematic", 40, "#1d2330", 800, "start"))
S2.append(txt(W - 60, Y0 + 48, f"Rev C · {datetime.date.today().strftime('%d %b %Y')} · not to scale", 20, "#3d4555", 500, "end"))
S2.append(txt(60, Y0 + 86, "One Mega drives the ESC and reads the load cell (HX711), two RPM sensors (E18-D80NK optical, Hobbywing back-EMF) and the Mauch current/voltage sensor. "
                           "No extra parts: every wire is a jumper onto a Mega header pin.", 17, "#3d4555", 500, "start"))

LY = Y0 + 112
S2.append(box(60, LY, 1200, 290, "LEGEND"))
S2.append(txt(82, LY + 66, "Wire ID pills, coloured by supply or signal family", 14, "#1d2330", 700, "start"))
for i, (k, (col, nm)) in enumerate(FAM.items()):
    cx = 84 + (i % 4) * 290
    cy = LY + 102 + (i // 4) * 38
    p, w = pill_svg(cx, cy, "ID", k)
    S2.append(p + txt(cx + w + 12, cy + 5, nm, 13.5, "#3d4555", 500, "start"))
for i, l in enumerate(["Each strand is drawn in its conductor colour: red + / black − on power, phases yellow / green / blue.",
                       "Dashed wire: conditional link (Mauch 5 V, only if the sensor needs supply).",
                       "Crossing wires are not connected. Header order follows the real Mega; spacing is pictorial.",
                       "All Mega GND pins are joined on the board: together they are the single ground point."]):
    S2.append(txt(82, LY + 192 + i * 24, l, 13.5, "#3d4555", 500, "start"))

KX = 1290
S2.append(box(KX, LY, W - 60 - KX, 290, "CONNECTOR KEY"))
keys = [(lambda x, y: xt90(x, y, False), "XT90 (pack)"), (lambda x, y: gh(x, y, 6), "JST GH 6-pin (Mauch)"),
        (lambda x, y: dupont(x, y, 1), "Dupont jumper 2.54 mm"), (lambda x, y: dupont(x, y, 3), "Servo 3-pin (sensor leads)"),
        (lambda x, y: f'<rect x="{x-12}" y="{y-16}" width="24" height="32" rx="2" fill="#16181d"/>'
                      + "".join(f'<circle cx="{x-5+c*10}" cy="{y-9+r*9}" r="2.4" fill="#d9a441"/>' for r in range(3) for c in range(2)), "ICSP 2×3 (5V, GND)"),
        (lambda x, y: f'<rect x="{x-14}" y="{y-7}" width="28" height="14" rx="2" fill="#d9a441" stroke="#7a5a15"/>', "Solder pads"),
        (lambda x, y: f'<rect x="{x-18}" y="{y-6}" width="36" height="12" rx="6" fill="#c9a24a" stroke="#6a5212"/>', "4 mm bullets (phases)"),
        (lambda x, y: f'<rect x="{x-16}" y="{y-12}" width="32" height="24" rx="3" fill="#c9ced8" stroke="#6a7385"/><rect x="{x-10}" y="{y-7}" width="20" height="14" rx="2" fill="#8d95a3"/>', "USB-B")]
for i, (fn, nm) in enumerate(keys):
    cx = KX + 110 + (i % 4) * 290
    cy = LY + 90 + (i // 4) * 100
    S2.append(f'<g transform="translate({cx} {cy}) scale(1.6) translate({-cx} {-cy})">' + fn(cx, cy) + "</g>"
              + txt(cx, cy + 40, nm, 12.5, "#3d4555", 600))

# Mega pin map
PY = LY + 320
PIN_MAP = [
    ("Top header", "GND", "HX711 GND", "sig"), ("Top header", "D11", "ESC signal S", "sig"),
    ("End header", "D22", "HX711 SCK", "sig"), ("End header", "D24", "HX711 DT", "sig"),
    ("Top header", "D20 (INT1)", "E18 signal (black)", "sig"), ("Top header", "D2 (INT4)", "Hobbywing signal", "sig"),
    ("Power header", "5V", "Mauch 5 V, only if needed", "r5"), ("Power header", "GND", "ESC signal G", "r5"),
    ("Power header", "GND", "Mauch GND", "r5"), ("Analog header", "A0", "Mauch current (I)", "ana"),
    ("Analog header", "A1", "Mauch voltage (V)", "ana"), ("USB-B", "USB", "Laptop (power + data)", "usb"),
    ("End header", "5V", "HX711 VCC", "r5"), ("End header", "5V", "E18 + (brown)", "r5"),
    ("End header", "GND", "Hobbywing −", "r5"), ("End header", "GND", "Spare (optional load-cell bond)", "r5"),
    ("ICSP", "pin 6 GND", "E18 − (blue)", "r5"), ("ICSP", "pin 2 5V", "Hobbywing +", "r5")]
PMH = 60 + 6 * 30 + 10
S2.append(box(60, PY, W - 120, PMH, "MEGA PIN MAP"))
colw = (W - 120) / 3
for i, (hdr, pin, to, fam) in enumerate(PIN_MAP):
    cx = 82 + (i // 6) * colw
    cy = PY + 66 + (i % 6) * 30
    S2.append(f'<rect x="{cx}" y="{cy-15}" width="{colw-44:.1f}" height="26" rx="5" fill="{"#f7f8fb" if i % 2 else "#ffffff"}"/>')
    S2.append(f'<circle cx="{cx+10}" cy="{cy-2}" r="5" fill="{FAM[fam][0]}"/>')
    S2.append(txt(cx + 24, cy + 3, hdr, 13, "#5a6375", 600, "start"))
    S2.append(txt(cx + 150, cy + 3, pin, 13.5, "#1d2330", 800, "start"))
    S2.append(txt(cx + 260, cy + 3, "→  " + to, 13.5, "#1d2330", 500, "start"))

NY = PY + PMH + 30
notes = [
    "No extra parts: every wire is a Dupont jumper onto a Mega header pin. The Mega's GND pins are joined on the board, so the Mega is the one ground point.",
    "The Mauch GND jumper ties the Mega to battery − right at the stand, so ESC switching noise returns there instead of through the USB / laptop.",
    "Power from USB only. Do not tie the Mauch 5 V to the Mega 5V while USB is plugged in unless the sensor needs supply: two 5 V sources fight.",
    "Mauch 5 V check: battery on the Mauch, USB unplugged, meter its 5 V pin. ≈ 5.3 V = output (leave it open). 0 V = needs supply (fit the dashed jumper).",
    "A0 / A1 read against the Mega's 5 V, which moves with USB. Calibrate V and I in the app against a meter; firmware can correct with the 1.1 V bandgap.",
    "Two RPM sources that cross-check: the E18 counts blades (pulses/rev = blades), the Hobbywing counts poles (pulses/rev = pole pairs).",
    "E18-D80NK output is NPN open collector: it needs a pull-up (INPUT_PULLUP in firmware). Aim it across the blade path, with nothing shiny behind.",
    "Motor mount insulated from the load cell (MECH 01). If thrust still jumps with the ESC beep, jumper the load-cell body to the spare end-header GND.",
    "Routing: load-cell wires and HX711 jumpers away from phases and ESC. ESC signal pair twisted, along the power leads. Cross power at right angles.",
    "ESC S, HX711 and E18 signal pins match the APD 120F3 wiring, so they stay put when changing ESC type. Needs Static_Stand_Mega_Combined V18.",
    "Test after wiring: ESC idle beep (no 200 g spikes), then a sweep to 80 %, compared with the clean flight-controller run.",
    "Keep a way to cut battery power within reach (pull the XT90). The ESC signal stays off until Arm (new firmware).",
]
NH = 60 + 26 * math.ceil(len(notes) / 2) + 10
S2.append(box(60, NY, W - 120, NH, "NOTES"))
for i, n in enumerate(notes):
    cx = 82 + (i % 2) * ((W - 120) / 2)
    cy = NY + 64 + (i // 2) * 26
    S2.append(txt(cx, cy, "•  " + n, 13, "#1d2330", 500, "start"))

SY = NY + NH + 50
S2.append(txt(60, SY, "WIRE AND CONNECTOR SCHEDULE", 26, "#1d2330", 800, "start"))
SCHED = [
    ("POWER", [
        ("PWR 01 · 02", "pack", "Pack → Mauch → ESC + / −", ["10 AWG × 2 · RD/BK · short", "XT90 → Mauch solder pads → ESC + / − pads"]),
        ("PWR 03", "pack", "ESC input capacitor", ["The ESC's own capacitor", "Legs at the ESC + / − pads, short"]),
        ("PH 01", "ph", "ESC A B C → motor", ["Motor leads · YE/GN/BU", "ESC phase pads → 4 mm bullets (or as fitted)"]),
        ("USB 01", "usb", "Mega → laptop", ["USB A-to-B cable", "Only PC link; powers the Mega and the sensors"]),
    ]),
    ("ESC AND RPM", [
        ("SIG 01", "sig", "ESC S / G → Mega D11 / GND", ["2 jumpers twisted · WH/BK", "ESC S → D11 (top), G → GND (power header)"]),
        ("OPT 01", "sig", "E18-D80NK → D20 / 5V / GND", ["Sensor's own lead: black, brown, blue", "Black → D20 · brown → end 5V · blue → ICSP GND"]),
        ("RPM 02", "sig", "Hobbywing output → D2 / 5V / GND", ["Sensor 3-pin lead: signal WH → D2", "+ RD → ICSP 5V · − BK → end-header GND"]),
        ("RPM 01", "ph", "Hobbywing pickups → 2 phases", ["Sensor's own leads", "Clipped / soldered to two phase leads"]),
    ]),
    ("LOAD CELL", [
        ("LC 01", "ana", "Load cell → HX711 E+ E− A− A+", ["Load cell's own 4 wires · RD/BK/WH/GN (check)", "Shield (if any) → HX711 GND at that end only"]),
        ("LC 02", "sig", "HX711 → Mega (4 jumpers)", ["GND → top GND · DT → D24 · SCK → D22", "VCC → end-header 5V"]),
        ("MECH 01", "mech", "Insulating spacer under the mount", ["Any non-conductive material + nylon screws", "Meter check: no continuity"]),
        ("Bond", "r5", "Load-cell body → spare GND (optional)", ["Only if spikes remain after the other steps", "Any wire → end-header GND (spare)"], True),
    ]),
    ("MAUCH SENSOR", [
        ("MCH 01", "ana", "Mauch I / V → A0 / A1", ["From the JST-GH 6-pin cable", "Current → A0, voltage → A1"]),
        ("MCH 01", "r5", "Mauch GND → Mega GND", ["Power-header GND", "The local battery-negative ground link"]),
        ("MCH 01", "r5", "Mauch 5 V → Mega 5V (conditional)", ["Only if the sensor needs supply", "Meter check first (notes)"], True),
    ]),
]
CWID = (W - 120 - 3 * 20) / 4
for c, (sec, rows) in enumerate(SCHED):
    x = 60 + c * (CWID + 20)
    cy = SY + 40
    S2.append(txt(x + 4, cy + 26, sec, 13, "#5a6375", 800, "start"))
    cy += 42
    for row in rows:
        ptxt, fam, title, lns = row[:4]
        dashed = len(row) > 4 and row[4]
        S2.append(f'<rect x="{x:.1f}" y="{cy}" width="{CWID:.1f}" height="82" rx="9" fill="#ffffff" stroke="#d3d8e2" stroke-width="1.2"'
                  + (' stroke-dasharray="6 4"' if dashed else "") + '/>')
        p, w = pill_svg(x + 14, cy + 22, ptxt, fam, dashed)
        S2.append(p + txt(x + 24 + w, cy + 27, title, 14, "#1d2330", 750, "start"))
        for j, l in enumerate(lns):
            S2.append(txt(x + 16, cy + 52 + j * 18, l, 12.5, "#3d4555", 500, "start"))
        cy += 92
PAGE_H = int(SY + 40 + 42 + 4 * 92 + 50)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {PAGE_H}" width="{W}" height="{PAGE_H}" '
       f'font-family="Segoe UI, Inter, Arial, sans-serif">'
       f'<rect width="{W}" height="{PAGE_H}" fill="#f4f6f9"/>' + "".join(DRAW) + "".join(S2) + "</svg>")
OUT.with_suffix(".svg").write_text(svg, encoding="utf-8")
print("page", W, "x", PAGE_H)


def render_png(scale=1.5):
    from PyQt6.QtCore import QByteArray, QRectF
    from PyQt6.QtGui import QGuiApplication, QImage, QPainter, QColor
    from PyQt6.QtSvg import QSvgRenderer
    app = QGuiApplication.instance() or QGuiApplication(sys.argv[:1])
    r = QSvgRenderer(QByteArray(svg.encode("utf-8")))
    img = QImage(int(W * scale), int(PAGE_H * scale), QImage.Format.Format_ARGB32)
    img.fill(QColor("#f4f6f9"))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setRenderHint(QPainter.RenderHint.TextAntialiasing)
    r.render(p, QRectF(0, 0, W * scale, PAGE_H * scale))
    p.end()
    img.save(str(OUT.with_suffix(".png")))
    print("wrote", OUT.with_suffix(".png"))
    del app


if __name__ == "__main__":
    render_png()
