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

road_text("SchoolZoneStartMark", ["어린이보호구역", "시작"])
road_text("SchoolZoneEndMark", ["어린이보호구역", "끝"])
road_text("SchoolZoneSlowMark", ["천천히"], Lx=3.0)
road_text("SchoolZoneSpeedMark", ["30"], Lx=3.0)

# ---------- 노란 횡단보도 (차로 한 칸): 막대 4개 0.45 m, X 3.0 m ----------
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_y = material("M_SchoolZoneYellowCrosswalk", color=(0.98, 0.78, 0.05))
for k in range(4):
    yc = -1.35 + k * 0.9
    box(bm, uv, 0, -1.5, 1.5, yc - 0.225, yc + 0.225, 0.0, 0.006)
finish("SchoolZoneYellowCrosswalk", bm, [m_y]); export("SchoolZoneYellowCrosswalk")

# ---------- 옐로카펫: 뒤 삼각 패널(높이 2.2 m, 밑변 3 m) + 바닥 삼각(앞으로 1.8 m) ----------
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_c = material("M_SchoolZoneYellowCarpet", color=(0.98, 0.80, 0.08))
# 패널: XZ 삼각형을 Y 방향으로 두께 줌 → 회전시켜 만들기 귀찮으니 직접 꼭짓점
t = 0.05
pv = [(-t, -1.5, 0.0), (-t, 1.5, 0.0), (-t, 0.0, 2.2), (0.0, -1.5, 0.0), (0.0, 1.5, 0.0), (0.0, 0.0, 2.2)]
V = [bm.verts.new(p) for p in pv]
for idx in ([0, 2, 1], [3, 4, 5], [0, 1, 4, 3], [1, 2, 5, 4], [2, 0, 3, 5]):
    f = bm.faces.new([V[i] for i in idx]); f.material_index = 0
    for lp in f.loops:
        lp[uv].uv = (0.5, 0.5)
prism(bm, uv, 0, [(0.0, -1.5), (1.8, 0.0), (0.0, 1.5)], 0.0, 0.01)
finish("SchoolZoneYellowCarpet", bm, [m_c]); export("SchoolZoneYellowCarpet")

# ---------- 학교 담장 한 칸: 2.0 m(X), 벽돌 하단 0.6 m + 초록 철망 1.8 m ----------
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_b = material("M_SchoolZoneWallBrick", color=(0.55, 0.25, 0.18))
m_g = material("M_SchoolZoneWallMesh", color=(0.15, 0.45, 0.22))
box(bm, uv, 0, -1.0, 1.0, -0.12, 0.12, 0.0, 0.6)
for x in (-1.0, 0.95):
    box(bm, uv, 1, x, x + 0.05, -0.025, 0.025, 0.6, 1.8)
for z in (0.62, 1.2, 1.75):
    box(bm, uv, 1, -1.0, 1.0, -0.015, 0.015, z, z + 0.04)
for i in range(19):
    x = -0.95 + (i + 0.5) * 1.9 / 19 - 0.008
    box(bm, uv, 1, x, x + 0.016, -0.008, 0.008, 0.6, 1.78)
finish("SchoolZoneWall", bm, [m_b, m_g]); export("SchoolZoneWall")

# ---------- 학교 정문: 기둥 2개(0.6x0.6x2.6), 사이 5 m, 왼쪽 기둥 앞(+X)에 교명판 ----------
NAME = "카를라초등학교"
W, H = 160, 640
im = Image.new("RGB", (W, H), (245, 240, 225)); d = ImageDraw.Draw(im)
d.rectangle([0, 0, W - 1, H - 1], outline=(60, 45, 30), width=8)
f = font(70); step = (H - 60) / len(NAME)
for i, ch in enumerate(NAME):
    b = d.textbbox((0, 0), ch, font=f)
    d.text((W / 2 - (b[0] + b[2]) / 2, 30 + step * (i + 0.5) - (b[1] + b[3]) / 2), ch, font=f, fill=(30, 30, 30))
plate = os.path.join(TEXDIR, "SchoolZoneGate_Diff.png"); im.save(plate)
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_plate = material("M_SchoolZoneGatePlate", image=plate)
m_pil = material("M_SchoolZoneGatePillar", color=(0.62, 0.60, 0.56))
for yc in (2.8, -2.8):
    box(bm, uv, 1, -0.3, 0.3, yc - 0.3, yc + 0.3, 0.0, 2.6)
    box(bm, uv, 1, -0.38, 0.38, yc - 0.38, yc + 0.38, 2.6, 2.75)
box(bm, uv, 0, 0.3, 0.33, 2.8 - 0.2, 2.8 + 0.2, 0.6, 2.2, front_uv=True, side_mi=1)   # 판: 0.4 x 1.6
finish("SchoolZoneGate", bm, [m_plate, m_pil]); export("SchoolZoneGate", tex=plate)

for n in ["SchoolZoneStartMark", "SchoolZoneEndMark", "SchoolZoneSlowMark", "SchoolZoneSpeedMark"]:
    pass
print("FBX2_OK")
