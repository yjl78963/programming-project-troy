#!/usr/bin/env python3
"""스쿨존 소품 텍스처 생성: SchoolZoneBoard / SchoolZoneFence / SchoolZoneRedPatch  (_Diff.png)"""
import glob, os, random, sys
from PIL import Image, ImageDraw, ImageFont, ImageFilter

OUT = sys.argv[1] if len(sys.argv) > 1 else "."

def find_font():
    pats = ["/usr/share/fonts/truetype/nanum/NanumGothicExtraBold.ttf",
            "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc",
            "/usr/share/fonts/**/*CJK*Bold*.tt*", "/usr/share/fonts/**/Nanum*Bold*.ttf"]
    for p in pats:
        hit = sorted(glob.glob(p, recursive=True))
        if hit:
            return hit[0]
    sys.exit("한글 폰트 없음: sudo apt install -y fonts-nanum 후 다시 실행")

FONT = find_font()
def font(sz):
    # .ttc 는 index 1 = KR (Noto Sans CJK: JP,KR,SC,TC,HK 순)
    return ImageFont.truetype(FONT, sz, index=1 if FONT.endswith(".ttc") else 0)

def ctext(d, cx, cy, s, f, fill):
    b = d.textbbox((0, 0), s, font=f)
    d.text((cx - (b[0] + b[2]) / 2, cy - (b[1] + b[3]) / 2), s, font=f, fill=fill)

def child(d, cx, base, h, col, flip=False):
    """간단한 아이 실루엣 (머리+몸+팔다리)"""
    r = h * 0.13; w = h * 0.06
    hx = cx; hy = base - h + r
    d.ellipse([hx - r, hy - r, hx + r, hy + r], fill=col)
    top = hy + r * 1.2; hip = base - h * 0.42
    d.line([(cx, top), (cx, hip)], fill=col, width=int(w * 1.6))
    s = -1 if flip else 1
    d.line([(cx, top + h * .05), (cx + s * h * .2, hip - h * .05)], fill=col, width=int(w))
    d.line([(cx, top + h * .05), (cx - s * h * .18, hip - h * .12)], fill=col, width=int(w))
    d.line([(cx, hip), (cx + s * h * .16, base)], fill=col, width=int(w * 1.2))
    d.line([(cx, hip), (cx - s * h * .14, base)], fill=col, width=int(w * 1.2))

def sign():
    # 판 0.8 m x 1.4 m -> 512 x 896
    W, H = 512, 896
    im = Image.new("RGB", (W, H), (245, 245, 245)); d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(40, 40, 40), width=6)
    # 1) 주의표지 삼각형 (빨간 테, 노란 바탕, 어린이 2명)
    cx, top, side = W / 2, 30, 400
    hgt = side * 0.866
    tri = [(cx, top), (cx - side / 2, top + hgt), (cx + side / 2, top + hgt)]
    d.polygon(tri, fill=(200, 20, 30))
    k = 34
    inner = [(cx, top + k * 2), (cx - side / 2 + k * 1.73, top + hgt - k), (cx + side / 2 - k * 1.73, top + hgt - k)]
    d.polygon(inner, fill=(255, 205, 0))
    child(d, cx - 40, top + hgt - k - 18, 170, (20, 20, 20))
    child(d, cx + 45, top + hgt - k - 18, 135, (20, 20, 20), flip=True)
    # 2) "어린이 보호구역" 판
    y0 = top + hgt + 25
    d.rectangle([30, y0, W - 30, y0 + 190], fill=(255, 255, 255), outline=(20, 20, 20), width=5)
    ctext(d, W / 2, y0 + 55, "어린이", font(82), (20, 20, 20))
    ctext(d, W / 2, y0 + 140, "보호구역", font(82), (20, 20, 20))
    # 3) 30 제한 원
    cy = y0 + 190 + 150; R = 128
    d.ellipse([cx - R, cy - R, cx + R, cy + R], fill=(200, 20, 30))
    r = R - 28
    d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(255, 255, 255))
    ctext(d, cx, cy + 4, "30", font(140), (20, 20, 20))
    im.save(os.path.join(OUT, "SchoolZoneBoard_Diff.png"))

def fence():
    im = Image.new("RGB", (64, 64), (255, 200, 0))
    im.save(os.path.join(OUT, "SchoolZoneFence_Diff.png"))

def patch():
    # 3.5 m x 8 m -> 448 x 1024, 위쪽(v=1) = +X(진행 방향)
    W, H = 448, 1024
    random.seed(7)
    im = Image.new("RGB", (W, H), (178, 40, 38))
    px = im.load()
    for y in range(H):
        for x in range(W):
            n = random.randint(-18, 18)
            r, g, b = px[x, y]
            px[x, y] = (max(0, min(255, r + n)), max(0, min(255, g + n // 2)), max(0, min(255, b + n // 2)))
    im = im.filter(ImageFilter.GaussianBlur(0.6))
    d = ImageDraw.Draw(im)
    ctext(d, W / 2, H * 0.62, "어린이", font(100), (235, 235, 235))
    ctext(d, W / 2, H * 0.40, "보호구역", font(100), (235, 235, 235))
    im.save(os.path.join(OUT, "SchoolZoneRedPatch_Diff.png"))

sign(); fence(); patch()
print("TEX_OK", FONT)
