"""The logos of bitsim, bitrl and bitsim_ros2: a square icon and a wordmark for each.

The words are drawn from the outlines of DejaVu Sans Bold, so the logos look the same without the
font. Needs fontTools. Usage: python make_logos.py [path to DejaVuSans-Bold.ttf]
"""

import sys

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
from fontTools.ttLib import TTFont

FONT_FILE = sys.argv[1] if len(sys.argv) > 1 else "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

TILE = "#1f2731"     # the tile
BIT = "#3b8fe0"      # the bits, and bitsim's colour
GOAL = "#f39219"     # the goal, and bitrl's colour
START = "#26a65b"    # the start, and bitsim_ros2's colour
LIGHT = "#e8edf3"
INK = "#1f2731"      # the words
FONT_SIZE = 132
TRACKING = -3  # between the letters [px]


def tile():
    return f'<rect x="8" y="8" width="240" height="240" rx="52" fill="{TILE}"/>'


def bits_to_path(end=(206, 62), goal=True):
    """A staircase of bits that becomes a smooth path"""
    squares = [(36, 178), (66, 178), (66, 148), (96, 148), (96, 118)]
    parts = [f'<rect x="{x}" y="{y}" width="26" height="26" rx="5" fill="{BIT}"/>'
             for x, y in squares]
    ex, ey = end
    parts.append(f'<path d="M 120 131 C 158 131, {ex - 40} {ey + 2}, {ex} {ey}" fill="none" '
                 f'stroke="{BIT}" stroke-width="14" stroke-linecap="round"/>')
    if goal:
        parts.append(f'<circle cx="{ex}" cy="{ey}" r="15" fill="{GOAL}"/>')
    return "".join(parts)


def bitsim_mark():
    return tile() + bits_to_path()


def bitrl_mark():
    # the agent, a bit, in the loop of acting on the environment and seeing what follows
    agent = f'<rect x="100" y="100" width="56" height="56" rx="10" fill="{BIT}"/>'
    act = (f'<path d="M 60 112 A 70 70 0 0 1 186 92" fill="none" stroke="{GOAL}" '
           f'stroke-width="14" stroke-linecap="round"/>'
           f'<path d="M 172 70 L 200 96 L 164 108 Z" fill="{GOAL}"/>')
    see = (f'<path d="M 196 144 A 70 70 0 0 1 70 164" fill="none" stroke="{START}" '
           f'stroke-width="14" stroke-linecap="round"/>'
           f'<path d="M 84 186 L 56 160 L 92 148 Z" fill="{START}"/>')
    return tile() + act + see + agent


def ros2_mark():
    # bitsim's bits to path, which ends at a node joined to two others: the topics of a graph
    nodes = [(196, 66), (214, 132), (152, 52)]
    links = "".join(f'<line x1="{nodes[0][0]}" y1="{nodes[0][1]}" x2="{x}" y2="{y}" '
                    f'stroke="{LIGHT}" stroke-width="7" stroke-linecap="round"/>'
                    for x, y in nodes[1:])
    circles = "".join(f'<circle cx="{x}" cy="{y}" r="{15 if i == 0 else 11}" '
                      f'fill="{START if i == 0 else LIGHT}"/>' for i, (x, y) in enumerate(nodes))
    return tile() + bits_to_path(end=nodes[0], goal=False) + links + circles


def icon(mark):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="256" height="256" '
            f'viewBox="0 0 256 256">{mark}</svg>\n')


def outline(text, x, y, colour, font):
    """The text as filled paths from the font's outlines, its baseline at y, and where it ends"""
    glyphs = font.getGlyphSet()
    cmap = font.getBestCmap()
    scale = FONT_SIZE / font["head"].unitsPerEm
    paths = []
    for ch in text:
        name = cmap[ord(ch)]
        pen = SVGPathPen(glyphs)
        # font units have y up; the picture has y down
        glyphs[name].draw(TransformPen(pen, (scale, 0, 0, -scale, x, y)))
        paths.append(f'<path d="{pen.getCommands()}" fill="{colour}"/>')
        x += glyphs[name].width * scale + TRACKING
    return "".join(paths), x


def wordmark(mark, first, second, colour, font, ink=INK):
    words, x = outline(first, 292, 168, ink, font)
    rest, x = outline(second, x, 168, colour, font)
    width = round(x + 24)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="256" '
            f'viewBox="0 0 {width} 256">{mark}{words}{rest}</svg>\n')


LOGOS = {
    "bitsim": (bitsim_mark(), "bit", "sim", BIT),
    "bitrl": (bitrl_mark(), "bit", "rl", GOAL),
    "bitsim_ros2": (ros2_mark(), "bitsim", "_ros2", START),
}

font = TTFont(FONT_FILE)
for name, (mark, first, second, colour) in LOGOS.items():
    with open(f"{name}_icon.svg", "w") as f:
        f.write(icon(mark))
    with open(f"{name}_logo.svg", "w") as f:
        f.write(wordmark(mark, first, second, colour, font))
    # for a dark background, as in GitHub's dark theme: the first word light
    with open(f"{name}_logo_dark.svg", "w") as f:
        f.write(wordmark(mark, first, second, colour, font, ink=LIGHT))
    print("wrote", name)
