#!/usr/bin/env python3
"""Generate BSP/Inc/aa_font_data.h — anti-aliased UI fonts for lcd_render.

Each font is rendered once from a TrueType face with FreeType's own hinted
anti-aliasing (Pillow), quantised to 4-bit coverage and stored as one ink
box per glyph (printable ASCII 32..126).  The firmware draws them per scan
line with LCD_LineText() and measures with LCD_TextWidth() (lcd_render.c).

Cell model (what the renderer's `row` argument means): a font has a cell
of `height` rows; the baseline sits at row `baseline`.  Glyph ink above
row 0 or below height-1 is clipped — the cells are sized to replace the
old fixed bitmap cells (6x8, 8x10, 12x16) without moving layouts.

Fonts: DejaVu Sans / Sans Bold / Sans Mono (Bitstream Vera / DejaVu
licence — free to embed and redistribute).  The TTFs are not stored in the
repo; matplotlib ships them, or pass --fontdir.

Usage:  python tools/gen_aa_fonts.py [--fontdir DIR] [--preview out.png]
"""
import argparse
import os
import sys

from PIL import Image, ImageDraw, ImageFont

FIRST, LAST = 32, 126

# name, ttf file, pixel size, cell height, baseline row, fixed advance (or None),
# charset (None = all of 32..126; otherwise only these characters get ink —
# the rest are empty zero-advance entries, keeping big fonts small)
FONTS = [
    ('AA_Small',   'DejaVuSans.ttf',           10, 10,  8, None, None),  # was Font6x8 / Font5x8
    ('AA_SmallB',  'DejaVuSans-Bold.ttf',      10, 10,  8, None, None),  # was Font8x10
    ('AA_Mono',    'DejaVuSansMono.ttf',       10, 10,  8, 6,    None),  # CW/RTTY text: 6-px columns
    ('AA_Med',     'DejaVuSans-Bold.ttf',      15, 16, 13, None, None),  # was 2x Font6x8 (12x16)
    ('AA_MonoMed', 'DejaVuSansMono-Bold.ttf',  16, 16, 13, 10,   None),  # FT8 list: 10-px columns
    ('AA_Large',   'DejaVuSans-Bold.ttf',      20, 16, 15, None, None),  # S-value / SWR readout
    ('AA_Huge',    'DejaVuSans-Bold.ttf',      56, 56, 50, None, ' -0123456789mACDFRSU'),  # PA Idq readout, splash "CSDR", DFU
]


def default_fontdir():
    try:
        import matplotlib
        return os.path.join(os.path.dirname(matplotlib.__file__), 'mpl-data', 'fonts', 'ttf')
    except ImportError:
        return None


def render_font(path, px, mono_adv, charset=None):
    """Return {code: (w, h, xo, yo_from_baseline, adv, [coverage rows])}."""
    f = ImageFont.truetype(path, px)
    pad = px * 2
    out = {}
    for code in range(FIRST, LAST + 1):
        c = chr(code)
        if charset is not None and c not in charset:
            out[code] = (0, 0, 0, 0, 0, [])
            continue
        adv = int(round(f.getlength(c)))
        im = Image.new('L', (pad * 3, pad * 3), 0)
        # anchor 'ls' = left/baseline at (pad, pad*2)
        ImageDraw.Draw(im).text((pad, pad * 2), c, font=f, fill=255, anchor='ls')
        bb = im.getbbox()
        if bb is None:
            out[code] = (0, 0, 0, 0, mono_adv or adv, [])
            continue
        x0, y0, x1, y1 = bb
        rows = [[(im.getpixel((x, y)) * 15 + 127) // 255 for x in range(x0, x1)]
                for y in range(y0, y1)]
        # trim rows/cols that quantised to zero
        while rows and not any(rows[0]):
            rows.pop(0); y0 += 1
        while rows and not any(rows[-1]):
            rows.pop(); y1 -= 1
        xo = x0 - pad
        if mono_adv:
            # centre the ink in the fixed column
            w = x1 - x0
            xo = (mono_adv - w) // 2
            adv = mono_adv
        out[code] = (x1 - x0, len(rows), xo, y0 - pad * 2, adv, rows)
    return out


def pack_rows(rows, w):
    data = []
    for r in rows:
        r = r + [0] * (w & 1)
        data += [(r[i] << 4) | r[i + 1] for i in range(0, len(r), 2)]
    return data


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--fontdir', default=default_fontdir())
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..',
                                                  'BSP', 'Inc', 'aa_font_data.h'))
    ap.add_argument('--preview', help='PNG sample sheet (x3)')
    a = ap.parse_args()
    if not a.fontdir or not os.path.isdir(a.fontdir):
        sys.exit('font directory not found: pass --fontdir')

    parts, total, rendered = [], 0, {}
    for name, ttf, px, height, baseline, mono, charset in FONTS:
        g = render_font(os.path.join(a.fontdir, ttf), px, mono, charset)
        rendered[name] = (g, height, baseline)
        bmp, tab = [], []
        for code in range(FIRST, LAST + 1):
            w, h, xo, yo, adv, rows = g[code]
            off = len(bmp)
            bmp += pack_rows(rows, w)
            # y offset of the ink top relative to the cell top
            tab.append((off, w, h, xo, baseline + yo, adv))
        if len(bmp) > 0xFFFF:
            sys.exit(f'{name}: bitmap too large for 16-bit offsets')
        lo = name.lower()
        s = [f'/* {name}: {ttf} {px} px, cell {height} rows, baseline row {baseline}'
             + (f', fixed advance {mono} px' if mono else '')
             + (f', only "{charset}"' if charset else '') + ' */\n']
        s.append(f'static const uint8_t {lo}_bmp[{len(bmp)}] = {{\n')
        for i in range(0, len(bmp), 16):
            s.append('  ' + ','.join(f'0x{b:02X}' for b in bmp[i:i + 16]) + ',\n')
        s.append('};\n')
        s.append(f'static const AAGlyph_t {lo}_glyphs[{LAST - FIRST + 1}] = {{\n')
        for code, (off, w, h, xo, yo, adv) in zip(range(FIRST, LAST + 1), tab):
            ch = chr(code)
            cm = {'\\': 'backslash', '*': 'star', '/': 'slash'}.get(ch, ch)
            s.append(f'  {{{off:5d},{w:3d},{h:3d},{xo:3d},{yo:3d},{adv:3d}}}, /* {cm} */\n')
        s.append('};\n')
        s.append(f'const AAFont_t {name} = {{ {lo}_bmp, {lo}_glyphs, {FIRST}U, {LAST}U, '
                 f'{height}U, {baseline}U }};\n\n')
        parts.append(''.join(s))
        total += len(bmp) + (LAST - FIRST + 1) * 8

    with open(a.out, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('/* AUTO-GENERATED by tools/gen_aa_fonts.py — do not edit by hand.\n'
                 ' *\n'
                 ' * Anti-aliased UI fonts (4-bit coverage, high nibble = left pixel,\n'
                 ' * rows padded to whole bytes).  Included ONLY by lcd_render.c.\n'
                 ' * Font licence: Bitstream Vera / DejaVu — free to embed.\n'
                 ' */\n'
                 '#ifndef AA_FONT_DATA_H_INCLUDED\n#define AA_FONT_DATA_H_INCLUDED\n\n'
                 '#include "lcd_render.h"\n\n')
        fh.write(''.join(parts))
        fh.write('#endif /* AA_FONT_DATA_H_INCLUDED */\n')
    print(f'wrote {os.path.normpath(a.out)}: ~{total} B')

    if a.preview:
        lines = [('AA_Small', 'Small: -91dBm  14.195 MHz  ! OVERCURRENT  FOLDBACK'),
                 ('AA_SmallB', 'SmallB: 1 3 5 7 9 20 40 60   0 25 50 75 100'),
                 ('AA_Mono', 'Mono: [DEC] CQ CQ DE XV9ABC K 599'),
                 ('AA_Med', 'Med: USB NR NB VOL 78 SQL 0 BW 2.7K AGC:S 13.8V'),
                 ('AA_MonoMed', '123045 -12 1234 CQ XV9ABC OK30'),
                 ('AA_Large', 'Large: S6 S9+20 1.5'),
                 ('AA_Huge', 'CSDR DFU 1234 mA')]
        W = 480
        img = Image.new('RGB', (W, sum(rendered[n][1] + 6 for n, _ in lines)), (0, 0, 0))
        y = 0
        for n, txt in lines:
            g, height, baseline = rendered[n]
            x = 4
            for ch in txt:
                w, h, xo, yo, adv, rows = g[ord(ch)]
                for ry, r in enumerate(rows):
                    for rx, v in enumerate(r):
                        yy = y + baseline + yo + ry
                        if v and 0 <= yy - y < height and 0 <= x + xo + rx < W:
                            img.putpixel((x + xo + rx, yy), (v * 17,) * 3)
                x += adv
            y += height + 6
        img.resize((img.width * 3, img.height * 3), Image.NEAREST).save(a.preview)
        print('preview:', a.preview)


if __name__ == '__main__':
    main()
