"""스쿨존 추가 소품 v3 (Blender 배치 스크립트)
사용: blender -b --factory-startup -P make_props2.py -- <출력 SchoolZone 폴더> <한글 폰트 경로>
단위 m, 원점 = 바닥 중심. 노면 글자: 이미지 위쪽 = +X(먼 쪽), 이미지 왼쪽 = +Y.
이름에 sign / light 를 넣지 않는다 (CARLA 쿠킹 제외 규칙)."""
import os, sys
import bpy, bmesh
from PIL import Image, ImageDraw, ImageFont

argv = sys.argv[sys.argv.index("--") + 1:]
PKG, FONT = os.path.abspath(argv[0]), argv[1]
TEXDIR = os.path.join(PKG, "_tex"); os.makedirs(TEXDIR, exist_ok=True)

def font(sz):
    return ImageFont.truetype(FONT, sz, index=1 if FONT.endswith(".ttc") else 0)

def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)

def material(name, color=None, image=None):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; b = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
    b.inputs['Roughness'].default_value = 0.8
    if image:
        t = nt.nodes.new('ShaderNodeTexImage'); t.image = bpy.data.images.load(image)
        nt.links.new(t.outputs['Color'], b.inputs['Base Color'])
    else:
        b.inputs['Base Color'].default_value = (*color, 1.0)
    return m

def box(bm, uv, mi, x0, x1, y0, y1, z0, z1, front_uv=False, side_mi=None):
    P = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    v = [bm.verts.new(p) for p in P]
    F = {'-Z': [0, 3, 2, 1], '+Z': [4, 5, 6, 7], '-Y': [0, 1, 5, 4],
         '+Y': [2, 3, 7, 6], '-X': [3, 0, 4, 7], '+X': [1, 2, 6, 5]}
    for k, idx in F.items():
        f = bm.faces.new([v[i] for i in idx])
        f.material_index = mi if (side_mi is None or k == '+X') else side_mi
        for lp in f.loops:
            x, y, z = lp.vert.co
            lp[uv].uv = ((y - y0) / (y1 - y0), (z - z0) / (z1 - z0)) if (front_uv and k == '+X') else (0.5, 0.5)

def prism(bm, uv, mi, pts, z0, z1):
    """XY 다각형(반시계) 을 z0..z1 로 올린 기둥"""
    lo = [bm.verts.new((x, y, z0)) for x, y in pts]
    hi = [bm.verts.new((x, y, z1)) for x, y in pts]
    fs = [bm.faces.new(list(reversed(lo))), bm.faces.new(hi)]
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        fs.append(bm.faces.new([lo[i], lo[j], hi[j], hi[i]]))
    for f in fs:
        f.material_index = mi
        for lp in f.loops:
            lp[uv].uv = (0.5, 0.5)

def finish(name, bm, mats):
    me = bpy.data.meshes.new(name); bm.normal_update(); bm.to_mesh(me); bm.free()
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(ob)

def export(name, tex=None):
    d = os.path.join(PKG, "Props", name); os.makedirs(d, exist_ok=True)
    bpy.ops.export_scene.fbx(filepath=os.path.join(d, name + ".fbx"), use_selection=False,
        object_types={'MESH'}, apply_unit_scale=True, apply_scale_options='FBX_SCALE_UNITS',
        global_scale=1.0, axis_forward='-Z', axis_up='Y', bake_space_transform=False,
        mesh_smooth_type='FACE', path_mode='COPY', embed_textures=True)
    if tex:
        import shutil; shutil.copy(tex, os.path.join(d, name + "_Diff.png"))
    print("FBX", name)

# ---------- 노면 글자: 이미지 → 흰 픽셀 사각형 메시 ----------
def text_image(lines, Wy, Lx, px, size_scale=1.0):
    """lines: 가까운 줄부터. 반환: 흑백 이미지 (위쪽 = 먼 쪽)"""
    W, H = int(round(Wy / px)), int(round(Lx / px))
    im = Image.new("L", (W, H), 0); d = ImageDraw.Draw(im)
    n = len(lines); band = H / n
    for i, s in enumerate(lines):                    # i=0 가장 가까운 줄 = 이미지 아래쪽
        cy = H - band * (i + 0.5)
        # 글자를 진행 방향으로 2.5배 늘린 모양: 작게 그려서 세로로 늘림
        f = font(int(W * 0.9 / max(4, len(s)) * size_scale))
        b = d.textbbox((0, 0), s, font=f)
        tw, th = b[2] - b[0], b[3] - b[1]
        tmp = Image.new("L", (tw + 4, th + 4), 0)
        ImageDraw.Draw(tmp).text((2 - b[0], 2 - b[1]), s, font=f, fill=255)
        sx = min(1.0, (W * 0.92) / tmp.width)
        sy = min(3.0, (band * 0.8) / tmp.height)
        tmp = tmp.resize((max(1, int(tmp.width * sx)), max(1, int(tmp.height * sy))), Image.BILINEAR)
        im.paste(tmp, (int((W - tmp.width) / 2), int(cy - tmp.height / 2)), tmp)
    return im.point(lambda v: 255 if v > 110 else 0)

def raster_mesh(bm, uv, mi, img, Wy, Lx, px, h):
    W, H = img.size; p = img.load()
    runs = {}
    for r in range(H):
        c = 0
        while c < W:
            if p[c, r]:
                c0 = c
                while c < W and p[c, r]:
                    c += 1
                runs.setdefault((c0, c), []).append(r)
            else:
                c += 1
    nq = 0
    for (c0, c1), rows in runs.items():                # 같은 열 구간의 연속 행을 하나로
        rows.sort(); s = rows[0]; prev = s
        for r in rows[1:] + [None]:
            if r is not None and r == prev + 1:
                prev = r; continue
            x1 = Lx / 2 - s * px; x0 = Lx / 2 - (prev + 1) * px        # 위쪽 행 = +X
            y1 = Wy / 2 - c0 * px; y0 = Wy / 2 - c1 * px               # 왼쪽 열 = +Y
            box(bm, uv, mi, x0, x1, y0, y1, 0.0, h); nq += 1
            if r is not None:
                s = prev = r
    return nq

def road_text(name, lines, Wy=3.0, Lx=6.0, px=0.02, h=0.006):
    reset()
    bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m = material("M_" + name, color=(0.92, 0.92, 0.90))
    img = text_image(lines, Wy, Lx, px)
    img.save(os.path.join(TEXDIR, name + "_preview.png"))
    nq = raster_mesh(bm, uv, 0, img, Wy, Lx, px, h)
    finish(name, bm, [m]); export(name); print(name, "boxes", nq)


# ================= v5 =================
YEL = (0.98, 0.80, 0.08)

def raster_prop(name, img, Wy, Lx, px, color, h=0.006):
    img = img.point(lambda v: 255 if v > 110 else 0); img.save(os.path.join(TEXDIR, name + "_preview.png"))
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m = material("M_" + name, color=color)
    nq = raster_mesh(bm, uv, 0, img, Wy, Lx, px, h); finish(name, bm, [m]); export(name); print(name, "boxes", nq)

def ctext(d, cx, cy, s, f, fill):
    b = d.textbbox((0, 0), s, font=f); d.text((cx - (b[0] + b[2]) / 2, cy - (b[1] + b[3]) / 2), s, font=f, fill=fill)

# 1) 어린이 승하차구역 노면: 노란 테두리 2.5 m(Y) x 10 m(X) + 노란 글자 2줄
def dropoff_mark():
    Wy, Lx, px = 2.5, 10.0, 0.02
    W, H = int(Wy / px), int(Lx / px)
    im = Image.new("L", (W, H), 0); d = ImageDraw.Draw(im)
    t = int(0.15 / px); d.rectangle([0, 0, W - 1, H - 1], outline=255, width=t)
    for i, s in enumerate(["어린이", "승하차구역"]):      # i=0 가까운 줄 = 아래
        f = font(int(W * 0.8 / max(4, len(s))))
        b = d.textbbox((0, 0), s, font=f); tw, th = b[2] - b[0], b[3] - b[1]
        tmp = Image.new("L", (tw + 4, th + 4), 0); ImageDraw.Draw(tmp).text((2 - b[0], 2 - b[1]), s, font=f, fill=255)
        tmp = tmp.resize((min(int(W * 0.8), tmp.width), int(tmp.height * 2.5)), Image.BILINEAR)
        cy = H * (0.62 - 0.24 * i)
        im.paste(tmp, ((W - tmp.width) // 2, int(cy - tmp.height / 2)), tmp)
    raster_prop("SchoolZoneDropoffMark", im, Wy, Lx, px, YEL)

# 3) 노란 발자국 한 쌍: 0.7 m(Y) x 0.6 m(X), 발끝 = +X (도로 쪽)
def footprints():
    Wy, Lx, px = 0.7, 0.6, 0.005
    W, H = int(Wy / px), int(Lx / px)
    im = Image.new("L", (W, H), 0); d = ImageDraw.Draw(im)
    for cx in (W * 0.28, W * 0.72):
        d.ellipse([cx - 22, H * 0.30, cx + 22, H * 0.78], fill=255)          # 발바닥
        d.ellipse([cx - 18, H * 0.80, cx + 18, H * 0.97], fill=255)          # 뒤꿈치
        for k, dx in enumerate((-17, -6, 5, 15)):                             # 발가락 (위쪽 = 앞)
            r = 8 - k
            d.ellipse([cx + dx - r, H * 0.10 + k * 3 - r, cx + dx + r, H * 0.10 + k * 3 + r], fill=255)
    raster_prop("SchoolZoneFootprints", im, Wy, Lx, px, YEL, h=0.004)

# 표지판 공통: 기둥 3.0 m + 판(앞면 +X 에 그림)
def board(name, tex, pw, ph, ptop=2.95):
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m_board = material("M_" + name, image=tex); m_post = material("M_" + name + "Post", color=(0.55, 0.55, 0.57))
    box(bm, uv, 1, -0.038, 0.038, -0.038, 0.038, 0.0, 3.0)
    box(bm, uv, 0, 0.04, 0.07, -pw / 2, pw / 2, ptop - ph, ptop, front_uv=True, side_mi=1)
    finish(name, bm, [m_board, m_post]); export(name, tex=tex)

def save_tex(name, im):
    p = os.path.join(TEXDIR, name + "_Diff.png"); im.save(p); return p

# 1b) 승하차구역 표지판 0.8 x 1.0 m
def dropoff_board():
    W, H = 512, 640
    im = Image.new("RGB", (W, H), (255, 205, 0)); d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(30, 30, 30), width=10)
    d.rectangle([40, 40, W - 40, 250], fill=(20, 60, 150))
    ctext(d, W / 2, 145, "P", font(170), (255, 255, 255))
    ctext(d, W / 2, 340, "어린이", font(96), (20, 20, 20))
    ctext(d, W / 2, 460, "승하차구역", font(88), (20, 20, 20))
    ctext(d, W / 2, 570, "정차 5분 이내", font(52), (20, 20, 20))
    board("SchoolZoneDropoffBoard", save_tex("SchoolZoneDropoffBoard", im), 0.8, 1.0)

# 2) 주정차 금지 표지판 0.8 x 1.4 m: 위 원형(파란 바탕 빨간 테두리 X) + 아래 글씨판
def nopark_board():
    W, H = 512, 896
    im = Image.new("RGB", (W, H), (245, 245, 245)); d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(40, 40, 40), width=6)
    cx, cy, R = W / 2, 250, 200
    d.ellipse([cx - R, cy - R, cx + R, cy + R], fill=(200, 20, 30))
    r = R - 34; d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(20, 70, 170))
    k = r * 0.68
    d.line([(cx - k, cy - k), (cx + k, cy + k)], fill=(200, 20, 30), width=34)
    d.line([(cx - k, cy + k), (cx + k, cy - k)], fill=(200, 20, 30), width=34)
    d.rectangle([30, 490, W - 30, 860], fill=(255, 255, 255), outline=(20, 20, 20), width=5)
    ctext(d, W / 2, 560, "어린이보호구역", font(60), (20, 20, 20))
    ctext(d, W / 2, 680, "주정차", font(100), (200, 20, 30))
    ctext(d, W / 2, 800, "금지", font(100), (200, 20, 30))
    board("SchoolZoneNoParkBoard", save_tex("SchoolZoneNoParkBoard", im), 0.8, 1.4)

# 4) 스쿨존 끝 표지판 0.8 x 1.0 m
def end_board():
    W, H = 512, 640
    im = Image.new("RGB", (W, H), (245, 245, 245)); d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(40, 40, 40), width=8)
    ctext(d, W / 2, 140, "어린이", font(100), (20, 20, 20))
    ctext(d, W / 2, 270, "보호구역", font(100), (20, 20, 20))
    d.rounded_rectangle([110, 360, W - 110, 590], radius=30, fill=(200, 20, 30))
    ctext(d, W / 2, 475, "끝", font(170), (255, 255, 255))
    board("SchoolZoneEndBoard", save_tex("SchoolZoneEndBoard", im), 0.8, 1.0)


# ================= v7 =================
import math
def ngon(n, r):
    return [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]

# 1) 과속경보 표지판: 기둥 3.4 m + 검은 전광판 1.2 x 0.9 m (현재속도 / 30 / km/h, LED 점 무늬)
def speedwarn():
    W, H = 640, 480
    txt = Image.new("L", (W, H), 0); d = ImageDraw.Draw(txt)
    ctext(d, W / 2, 245, "30", font(300), 255)
    dots = Image.new("L", (W, H), 0); dd = ImageDraw.Draw(dots)
    for y in range(4, H, 9):
        for x in range(4, W, 9):
            dd.ellipse([x - 3, y - 3, x + 3, y + 3], fill=255)
    from PIL import ImageChops
    led = ImageChops.multiply(txt, dots)
    im = Image.new("RGB", (W, H), (12, 12, 12)); im.paste((255, 170, 0), (0, 0), led)
    d2 = ImageDraw.Draw(im)
    d2.rectangle([0, 0, W - 1, H - 1], outline=(90, 90, 90), width=14)
    ctext(d2, W / 2, 55, "현재속도", font(54), (240, 240, 240))
    ctext(d2, W / 2, 430, "km/h   천천히", font(44), (240, 240, 240))
    tex = save_tex("SchoolZoneSpeedWarnBoard", im)
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m_p = material("M_SchoolZoneSpeedWarnBoard", image=tex); m_g = material("M_SchoolZoneSpeedWarnPost", color=(0.35, 0.36, 0.38))
    box(bm, uv, 1, -0.06, 0.06, -0.06, 0.06, 0.0, 3.4)
    box(bm, uv, 0, 0.06, 0.18, -0.6, 0.6, 2.45, 3.35, front_uv=True, side_mi=1)
    finish("SchoolZoneSpeedWarnBoard", bm, [m_p, m_g]); export("SchoolZoneSpeedWarnBoard", tex=tex)

# 2) 불법주정차 단속 CCTV: 기둥 4.5 m + 팔 + 카메라 + 노란 안내판(0.5 x 0.7 m, 앞면 +X)
def cctv():
    W, H = 320, 448
    im = Image.new("RGB", (W, H), (255, 205, 0)); d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(30, 30, 30), width=10)
    d.rectangle([30, 30, W - 30, 150], fill=(200, 20, 30))
    ctext(d, W / 2, 90, "CCTV", font(80), (255, 255, 255))
    ctext(d, W / 2, 210, "불법주정차", font(52), (20, 20, 20))
    ctext(d, W / 2, 290, "단속중", font(70), (20, 20, 20))
    ctext(d, W / 2, 380, "어린이보호구역", font(36), (20, 20, 20))
    tex = save_tex("SchoolZoneCctvPole", im)
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m_p = material("M_SchoolZoneCctvPlate", image=tex); m_g = material("M_SchoolZoneCctvPole", color=(0.55, 0.56, 0.58))
    m_c = material("M_SchoolZoneCctvCam", color=(0.12, 0.12, 0.13))
    prism(bm, uv, 1, ngon(12, 0.08), 0.0, 4.5)
    box(bm, uv, 1, -0.04, 1.2, -0.04, 0.04, 4.35, 4.45)                  # 팔 (+X, 도로 쪽)
    box(bm, uv, 2, 0.9, 1.4, -0.12, 0.12, 4.05, 4.35)                    # 카메라 함
    box(bm, uv, 0, 0.08, 0.11, -0.25, 0.25, 1.9, 2.6, front_uv=True, side_mi=1)
    finish("SchoolZoneCctvPole", bm, [m_p, m_g, m_c]); export("SchoolZoneCctvPole", tex=tex)

# 3) 볼라드: 지름 0.2 m, 높이 0.85 m, 회색 + 노란 띠 2줄
def bollard():
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m_g = material("M_SchoolZoneBollard", color=(0.45, 0.46, 0.48)); m_y = material("M_SchoolZoneBollardBand", color=(0.98, 0.80, 0.08))
    prism(bm, uv, 0, ngon(16, 0.10), 0.0, 0.60)
    prism(bm, uv, 1, ngon(16, 0.102), 0.60, 0.68)
    prism(bm, uv, 0, ngon(16, 0.10), 0.68, 0.74)
    prism(bm, uv, 1, ngon(16, 0.102), 0.74, 0.80)
    prism(bm, uv, 0, ngon(16, 0.09), 0.80, 0.85)
    finish("SchoolZoneBollard", bm, [m_g, m_y]); export("SchoolZoneBollard")

# 4) 화단: 1.6 m(X) x 0.6 m, 높이 0.45 m + 초록 덤불 3개
def planter():
    reset(); bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
    m_c = material("M_SchoolZonePlanterBox", color=(0.62, 0.60, 0.56)); m_s = material("M_SchoolZonePlanterSoil", color=(0.25, 0.17, 0.10))
    m_g = material("M_SchoolZonePlanterGreen", color=(0.18, 0.45, 0.16))
    box(bm, uv, 0, -0.8, 0.8, -0.3, 0.3, 0.0, 0.45)
    box(bm, uv, 1, -0.74, 0.74, -0.24, 0.24, 0.45, 0.46)
    for x in (-0.5, 0.0, 0.5):
        prism(bm, uv, 2, ngon(10, 0.22), 0.46, 0.75)
        for v in bm.verts[-20:]:
            v.co.x += x
    finish("SchoolZonePlanter", bm, [m_c, m_s, m_g]); export("SchoolZonePlanter")

speedwarn(); cctv(); bollard(); planter()
print("FBX7_OK")
