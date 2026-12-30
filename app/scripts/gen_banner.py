"""生成 app 顶部横幅 res/drawable-nodpi/banner_wings.png（真实 UI 资源）。

合成内容：Mandelbrot 分形底纹 + 蝶翼配色渐变 + 翼脉对称线 + 鳞粉细纹 + 轻微颗粒，
是应用头部的美术图（高分辨率 xxxhdpi 级别），仅用 Pillow 生成，构建期一次性产出。
"""
import math
import os
import random

from PIL import Image, ImageChops, ImageFilter

W, H = 2160, 860
OUT_DIR = r"D:\hermes_workspace\butterfly_repo\app\res\drawable-nodpi"

# ---- 1) 分形底纹（高频细节） ----
frac = Image.effect_mandelbrot((W, H), (-2.2, -1.2, 0.9, 1.2), 200)
frac = frac.filter(ImageFilter.GaussianBlur(0.4))

# ---- 2) 蝶翼配色渐变：深蓝 -> 靛蓝 -> 琥珀 ----
def lerp(a, b, t):
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))

palette = [(14, 18, 40), (36, 54, 112), (170, 84, 36), (255, 176, 66)]
grad = Image.new("RGB", (W, H))
gpx = grad.load()
for y in range(H):
    fy = y / H
    for x in range(W):
        t = (x / W) * 0.62 + fy * 0.38
        i = min(len(palette) - 2, int(t * (len(palette) - 1)))
        gpx[x, y] = lerp(palette[i], palette[i + 1], t * (len(palette) - 1) - i)

# ---- 3) 分形与渐变叠加 ----
f3 = Image.merge("RGB", (frac, frac.transpose(Image.FLIP_LEFT_RIGHT),
                         frac.rotate(180)))
art = ImageChops.overlay(grad, f3)
art = ImageChops.screen(art, Image.new("RGB", (W, H), (8, 6, 16)))

# ---- 4) 中央蝶身 + 对称翼脉 ----
d = art.load()
cx = W // 2
for y in range(H):
    for dx in range(-4, 5):
        x = cx + dx
        if 0 <= x < W:
            d[x, y] = (248, 238, 218)
for k in range(1, 13):
    for y in range(H):
        spread = int((y / H) ** 1.35 * W * 0.49)
        xs = (cx - spread * k // 12, cx + spread * k // 12)
        for sx in xs:
            if 0 <= sx < W:
                r, g, b = d[sx, y]
                d[sx, y] = (min(255, r + 46), min(255, g + 34), min(255, b + 12))

# ---- 5) 鳞粉细纹（平铺小图，细密圆点阵列） ----
tile = Image.new("L", (24, 24), 128)
tp = tile.load()
for ty in range(24):
    for tx in range(24):
        dd = math.hypot(tx - 12, ty - 12)
        tp[tx, ty] = int(128 + 10 * math.cos(dd * 1.1))
tex = Image.new("L", (W, H), 128)
for x in range(0, W, 24):
    for y in range(0, H, 24):
        tex.paste(tile, (x, y))
tex_rgb = Image.merge("RGB", (tex, tex, tex))
art = ImageChops.add(art, tex_rgb, 1, -128)

# ---- 6) 轻微胶片颗粒（艺术质感，同时保留 PNG 细节量） ----
random.seed(7)
grain = Image.effect_noise((W, H), 9).convert("L")
grain2 = Image.effect_noise((W, H), 9).convert("L")
grain3 = Image.effect_noise((W, H), 9).convert("L")
art = ImageChops.add(art, Image.merge("RGB", (grain, grain2, grain3)), 1, -128)

art = art.filter(ImageFilter.SMOOTH)

os.makedirs(OUT_DIR, exist_ok=True)
out = os.path.join(OUT_DIR, "banner_wings.png")
art.save(out, format="PNG", optimize=False, compress_level=6)
print("banner size:", art.size, "bytes:", os.path.getsize(out))
