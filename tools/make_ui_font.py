"""Build the signed-distance-field font atlas the headset window uses (app/src/main/assets/ui_font.sdf).

    python tools/make_ui_font.py path/to/Roboto[wdth,wght].ttf

Needs numpy, scipy, Pillow and fontTools. Roboto (SIL Open Font License, see assets/Roboto-OFL.txt) at two weights. Each glyph is rendered large, turned
into a distance field and scaled down, so the shader can draw crisp text at any size and distance.

File layout (little-endian): b"SDF1", u32 W, u32 H, f32 em_px, f32 spread_px, f32 ascent, f32 descent, u32 n,
then n x (u32 codepoint, u32 weight, f32 x, y, w, h [atlas px], f32 xoff, yoff [px from pen/baseline to the box's
top-left, y down], f32 advance), then W*H bytes (128 = edge, larger = inside).
"""
import struct, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import distance_transform_edt

EM = 48          # atlas glyph size (px per em)
SS = 4           # render this much bigger, then downsample
SPREAD = 6.0     # distance range in atlas px
PAD = 7
WEIGHTS = [400, 600]
CHARS = [chr(c) for c in range(32, 127)] + list("°±×–—…·●−")
W = 1024

def glyph(font, ch):
    big = EM * SS
    l, t, r, b = font.getbbox(ch, anchor="ls")
    adv = font.getlength(ch) / SS
    if r <= l or b <= t:
        return None, 0, 0, adv
    p = PAD * SS
    img = Image.new("L", (r - l + 2 * p, b - t + 2 * p), 0)
    ImageDraw.Draw(img).text((p - l, p - t), ch, font=font, fill=255, anchor="ls")
    m = np.asarray(img) > 127
    d = distance_transform_edt(~m) - distance_transform_edt(m)   # >0 outside
    d = d / SS
    h, w = m.shape
    hh, ww = h // SS, w // SS
    d = d[: hh * SS, : ww * SS].reshape(hh, SS, ww, SS).mean(axis=(1, 3))
    v = np.clip(128 - d * (127 / SPREAD), 0, 255).astype(np.uint8)
    return v, (l - p) / SS, (t - p) / SS, adv

def main(ttf, out):
    entries, rows = [], []
    atlas = np.zeros((2048, W), np.uint8)
    x = y = shelf = 0
    asc = desc = 0
    from fontTools.ttLib import TTFont
    cmap = TTFont(ttf).getBestCmap()
    for wi, wt in enumerate(WEIGHTS):
        f = ImageFont.truetype(ttf, EM * SS)
        f.set_variation_by_axes([wt, 100])
        a, dsc = f.getmetrics()
        asc, desc = a / SS, dsc / SS
        for ch in CHARS:
            if ord(ch) not in cmap:
                continue  # not in the font
            v, xo, yo, adv = glyph(f, ch)
            if v is None:
                entries.append((ord(ch), wi, 0, 0, 0, 0, 0, 0, adv)); continue
            h, w = v.shape
            if x + w > W: x, y, shelf = 0, y + shelf + 1, 0
            atlas[y:y + h, x:x + w] = v
            entries.append((ord(ch), wi, x, y, w, h, xo, yo, adv))
            x += w + 1
            shelf = max(shelf, h)
    H = 1 << int(np.ceil(np.log2(y + shelf + 1)))
    atlas = atlas[:H]
    with open(out, "wb") as o:
        o.write(b"SDF1" + struct.pack("<IIffffI", W, H, EM, SPREAD, asc, desc, len(entries)))
        for e in entries:
            o.write(struct.pack("<II7f", *e))
        o.write(atlas.tobytes())
    print(f"{len(entries)} glyphs, atlas {W}x{H}, {out}")

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "app/src/main/assets/ui_font.sdf")
