"""
Drawing helpers shared by the schematic scripts.
Originally from: generates hardware/gridmap_circuit.svg - the GRIDMAP wiring schematic.
Pin numbers here MUST match firmware/gridmap_esp32/gridmap_esp32.ino.
Run:  python hardware/make_schematic.py
"""
import os

W, H = 1760, 1240
PIN_GAP = 30
out = []

COL = {
    "5v": "#d6452f", "vbat": "#b0127a", "3v3": "#e08a00", "gnd": "#2b2b2b",
    "pwm": "#1f6fd1", "dir": "#2c9b5a", "enc": "#7b3fc4", "sensor": "#0e8c99",
    "i2c": "#a86b00", "motor": "#6b4a2b", "servo": "#d07a00",
}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=13, anchor="start", weight="normal", fill="#1d2430", italic=False, family=None):
    fam = family or "Inter, 'Segoe UI', Helvetica, Arial, sans-serif"
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-family="{fam}" font-size="{size}" text-anchor="{anchor}" '
               f'font-weight="{weight}" fill="{fill}"{st}>{esc(s)}</text>')


def mono(x, y, s, size=12, anchor="start", fill="#1d2430", weight="normal"):
    text(x, y, s, size, anchor, weight, fill, family="'JetBrains Mono', Consolas, 'Courier New', monospace")


def wire(pts, color, width=2.2, dash=None):
    d = " ".join(f"{'M' if i == 0 else 'L'}{x},{y}" for i, (x, y) in enumerate(pts))
    ds = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
               f'stroke-linejoin="round" stroke-linecap="round"{ds}/>')


def dot(x, y, color):
    out.append(f'<circle cx="{x}" cy="{y}" r="4" fill="{color}"/>')


def module(x, y, w, title, sub, left=(), right=(), fill="#f4f6f9", head="#2a3342", min_h=0, gap=PIN_GAP):
    """Draw a module box. left/right: list of pin names (None = gap).
    Returns dict pin_name -> (x, y) of the pin tip."""
    n = max(len(left), len(right), 1)
    h = max(60 + n * gap, min_h)
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{head}" stroke-width="1.6"/>')
    out.append(f'<path d="M{x},{y + 8} a8,8 0 0 1 8,-8 h{w - 16} a8,8 0 0 1 8,8 v30 h-{w} z" fill="{head}"/>')
    text(x + w / 2, y + 17, title, 13.5, "middle", "700", "#ffffff")
    text(x + w / 2, y + 32, sub, 10.5, "middle", "normal", "#c9d2de")
    pins = {}
    for i, p in enumerate(left):
        if p is None:
            continue
        py = y + 60 + i * gap
        out.append(f'<line x1="{x - 14}" y1="{py}" x2="{x}" y2="{py}" stroke="{head}" stroke-width="2"/>')
        mono(x + 8, py + 4, p.split("#")[0], 11.5)
        pins[p] = (x - 14, py)
    for i, p in enumerate(right):
        if p is None:
            continue
        py = y + 60 + i * gap
        out.append(f'<line x1="{x + w}" y1="{py}" x2="{x + w + 14}" y2="{py}" stroke="{head}" stroke-width="2"/>')
        mono(x + w - 8, py + 4, p.split("#")[0], 11.5, "end")
        pins[p] = (x + w + 14, py)
    return pins, h


def net(x, y, name, color, side="right"):
    """A net label flag. Pins with the same label are connected."""
    tw = 7.4 * len(name) + 14
    if side == "right":
        out.append(f'<path d="M{x},{y} l8,-10 h{tw} v20 h-{tw} z" fill="{color}" />')
        mono(x + 8 + tw / 2, y + 4, name, 11, "middle", "#ffffff", "700")
    else:
        out.append(f'<path d="M{x},{y} l-8,-10 h-{tw} v20 h{tw} z" fill="{color}" />')
        mono(x - 8 - tw / 2, y + 4, name, 11, "middle", "#ffffff", "700")


def gnd(x, y, color=COL["gnd"]):
    wire([(x, y), (x, y + 10)], color)
    for i, half in enumerate((11, 7, 3)):
        out.append(f'<line x1="{x - half}" y1="{y + 10 + i * 4}" x2="{x + half}" y2="{y + 10 + i * 4}" '
                   f'stroke="{color}" stroke-width="2"/>')


def resistor_h(x, y, length, label, value, color):
    """Horizontal resistor centred on (x..x+length, y)."""
    bw = 34
    cx = x + length / 2
    wire([(x, y), (cx - bw / 2, y)], color)
    wire([(cx + bw / 2, y), (x + length, y)], color)
    out.append(f'<rect x="{cx - bw / 2}" y="{y - 7}" width="{bw}" height="14" rx="2" fill="#fff" stroke="#1d2430" stroke-width="1.6"/>')
    mono(cx, y - 12, f"{label} {value}", 10.5, "middle")


def resistor_v(x, y, length, label, value, color, label_side="right"):
    bh = 34
    cy = y + length / 2
    wire([(x, y), (x, cy - bh / 2)], color)
    wire([(x, cy + bh / 2), (x, y + length)], color)
    out.append(f'<rect x="{x - 7}" y="{cy - bh / 2}" width="14" height="{bh}" rx="2" fill="#fff" stroke="#1d2430" stroke-width="1.6"/>')
    if label_side == "right":
        mono(x + 12, cy - 2, label, 10.5)
        mono(x + 12, cy + 11, value, 10.5)
    else:
        mono(x - 12, cy - 2, label, 10.5, "end")
        mono(x - 12, cy + 11, value, 10.5, "end")


def cap_v(x, y, label, value, color, polar=True):
    wire([(x, y), (x, y + 14)], color)
    out.append(f'<line x1="{x - 12}" y1="{y + 14}" x2="{x + 12}" y2="{y + 14}" stroke="#1d2430" stroke-width="2.4"/>')
    if polar:
        out.append(f'<path d="M{x - 12},{y + 24} q12,-7 24,0" fill="none" stroke="#1d2430" stroke-width="2.4"/>')
        mono(x - 16, y + 12, "+", 11, "end")
    else:
        out.append(f'<line x1="{x - 12}" y1="{y + 21}" x2="{x + 12}" y2="{y + 21}" stroke="#1d2430" stroke-width="2.4"/>')
    mono(x + 16, y + 14, label, 10.5)
    mono(x + 16, y + 27, value, 10.5)
    wire([(x, y + 22), (x, y + 34)], COL["gnd"])
    gnd(x, y + 34)


def section(x, y, w, h, title):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="none" stroke="#c3cad5" '
               f'stroke-width="1.4" stroke-dasharray="6 5"/>')
    text(x + 14, y + 20, title.upper(), 11, "start", "700", "#6b7685")




def begin(width, height):
    """Start a new drawing (clears the buffer)."""
    global W, H
    W, H = width, height
    out.clear()


def save(path):
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">'
           + "".join(out) + "</svg>")
    with open(path, "w") as f:
        f.write(svg)
