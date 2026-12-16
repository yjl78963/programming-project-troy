"""Blender 배치 스크립트: 스쿨존 소품 FBX 3개 생성
사용: blender -b --factory-startup -P make_props.py -- <텍스처폴더> <SchoolZone 패키지 폴더>
단위 m, 원점 = 바닥 중심, +X = 앞(표지 그림이 보이는 쪽)."""
import os, sys
import bpy, bmesh

argv = sys.argv[sys.argv.index("--") + 1:]
TEX, PKG = os.path.abspath(argv[0]), os.path.abspath(argv[1])

def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.unit_settings.system = 'METRIC'
    s.unit_settings.scale_length = 1.0

def material(name, color=None, image=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    bsdf = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
    bsdf.inputs['Roughness'].default_value = 0.7
    if image:
        t = nt.nodes.new('ShaderNodeTexImage')
        t.image = bpy.data.images.load(os.path.join(TEX, image))
        nt.links.new(t.outputs['Color'], bsdf.inputs['Base Color'])
    else:
        bsdf.inputs['Base Color'].default_value = (*color, 1.0)
    return m

def box(bm, uv, mi, x0, x1, y0, y1, z0, z1, front_uv=False, side_mi=None):
    """축 정렬 상자. front_uv=True 면 +X 면에 텍스처 전체(0..1)를, 나머지 면은 (0.01,0.01) 한 점."""
    P = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    v = [bm.verts.new(p) for p in P]
    faces = {
        '-Z': [0, 3, 2, 1], '+Z': [4, 5, 6, 7],
        '-Y': [0, 1, 5, 4], '+Y': [2, 3, 7, 6],
        '-X': [3, 0, 4, 7], '+X': [1, 2, 6, 5],
    }
    for k, idx in faces.items():
        f = bm.faces.new([v[i] for i in idx])
        f.material_index = mi if (side_mi is None or k == '+X') else side_mi
        for loop in f.loops:
            x, y, z = loop.vert.co
            if front_uv and k == '+X':
                # +X 쪽에서 판을 바라보면 오른쪽이 +Y
                u = (y - y0) / (y1 - y0)
                loop[uv].uv = (u, (z - z0) / (z1 - z0))
            else:
                loop[uv].uv = (0.01, 0.01)

def finish(name, bm, mats):
    me = bpy.data.meshes.new(name)
    bm.normal_update()
    bm.to_mesh(me); bm.free()
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob

def export(name):
    d = os.path.join(PKG, "Props", name)
    os.makedirs(d, exist_ok=True)
    bpy.ops.export_scene.fbx(
        filepath=os.path.join(d, name + ".fbx"),
        use_selection=False, object_types={'MESH'},
        apply_unit_scale=True, apply_scale_options='FBX_SCALE_UNITS', global_scale=1.0,
        axis_forward='-Z', axis_up='Y', bake_space_transform=False,
        mesh_smooth_type='FACE', use_mesh_modifiers=True,
        path_mode='COPY', embed_textures=True)
    # 텍스처 PNG 도 FBX 옆에 복사 (<Prop>_Diff.png)
    src = os.path.join(TEX, name + "_Diff.png")
    if os.path.exists(src):
        import shutil; shutil.copy(src, d)
    print("FBX", name)

# 1) 표지판: 기둥(지름 7.6cm, 높이 3.0m) + 판(0.8 x 1.4 m, 두께 3cm, 아래끝 1.55m)
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_board = material("M_SchoolZoneBoard", image="SchoolZoneBoard_Diff.png")
m_post = material("M_SchoolZoneBoardPost", color=(0.55, 0.55, 0.57))
box(bm, uv, 1, -0.038, 0.038, -0.038, 0.038, 0.0, 3.0)
box(bm, uv, 0, 0.04, 0.07, -0.40, 0.40, 1.55, 2.95, front_uv=True, side_mi=1)
finish("SchoolZoneBoard", bm, [m_board, m_post])
export("SchoolZoneBoard")

# 2) 노란 보행자 방호울타리 한 칸: 길이 2.0 m(X 방향), 높이 1.0 m
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_f = material("M_SchoolZoneFence", image="SchoolZoneFence_Diff.png")
L, Hh, t = 2.0, 1.0, 0.025
for x in (-L / 2, L / 2 - 0.06):                       # 양 끝 기둥 6x6cm
    box(bm, uv, 0, x, x + 0.06, -0.03, 0.03, 0.0, Hh)
for z in (0.25, Hh - 0.06):                              # 아래/위 가로대
    box(bm, uv, 0, -L / 2, L / 2, -0.02, 0.02, z, z + 0.05)
n = 15                                                   # 세로 살
for i in range(n):
    x = -L / 2 + 0.06 + (i + 0.5) * (L - 0.12) / n - t / 2
    box(bm, uv, 0, x, x + t, -0.0125, 0.0125, 0.30, Hh - 0.06)
finish("SchoolZoneFence", bm, [m_f])
export("SchoolZoneFence")

# 3) 빨간 노면 패치: X 8 m(진행 방향) x Y 3.5 m, 높이 8 mm 의 단면 판(윗면만)
reset()
bm = bmesh.new(); uv = bm.loops.layers.uv.new("UVMap")
m_p = material("M_SchoolZoneRedPatch", image="SchoolZoneRedPatch_Diff.png")
Lx, Wy, h = 8.0, 3.5, 0.008
vs = [bm.verts.new(p) for p in [(-Lx/2, -Wy/2, h), (Lx/2, -Wy/2, h), (Lx/2, Wy/2, h), (-Lx/2, Wy/2, h)]]
f = bm.faces.new(vs)
for loop in f.loops:
    x, y, _ = loop.vert.co
    # 이미지 위쪽(v=1) = +X, 이미지 왼쪽(u=0) = 운전자 왼쪽(+Y)
    loop[uv].uv = ((Wy/2 - y) / Wy, (x + Lx/2) / Lx)
finish("SchoolZoneRedPatch", bm, [m_p])
export("SchoolZoneRedPatch")
print("FBX_OK")
