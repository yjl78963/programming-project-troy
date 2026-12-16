#!/usr/bin/env python3
"""스쿨존 소품 스폰 + 카메라 사진 확인 (컨테이너에서 실행, 서버는 호스트)"""
import socket, struct, sys, time
import carla

def host_gateway():
    with open("/proc/net/route") as f:
        for line in f.readlines()[1:]:
            p = line.split()
            if p[1] == "00000000":
                return socket.inet_ntoa(struct.pack("<L", int(p[2], 16)))
    return "127.0.0.1"

HOST = sys.argv[1] if len(sys.argv) > 1 else host_gateway()
OUT = "/home/builder/work"
print("server:", HOST)
cli = carla.Client(HOST, 2000)
cli.set_timeout(30.0)
world = cli.get_world()
print("map:", world.get_map().name)

bpl = world.get_blueprint_library()
ids = sorted(b.id for b in bpl.filter("static.prop.*") if "school" in b.id)
print("SCHOOL_BPS:", ids)
need = ["static.prop.schoolzoneboard", "static.prop.schoolzonefence", "static.prop.schoolzoneredpatch"]
miss = [n for n in need if n not in ids]
if miss:
    print("BP_MISSING:", miss)
    sys.exit(1)

sp = world.get_map().get_spawn_points()[0]
f, r = sp.get_forward_vector(), sp.get_right_vector()
yaw = sp.rotation.yaw

def ground(loc):
    lp = world.ground_projection(carla.Location(loc.x, loc.y, loc.z + 2.0), 20.0)
    return lp.location if lp else loc

def at(d_fwd, d_right):
    l = sp.location + f * d_fwd + r * d_right
    return ground(l)

actors = []
def spawn(bp_id, loc, y, dz=0.03):
    a, h = None, dz
    for h in (dz, 0.10, 0.30):
        a = world.try_spawn_actor(bpl.find(bp_id), carla.Transform(loc + carla.Location(z=h), carla.Rotation(yaw=y)))
        if a:
            break
    print("spawn", bp_id, ("OK dz=%.2f" % h) if a else "FAIL", loc)
    if a:
        actors.append(a)

spawn("static.prop.schoolzoneredpatch", at(14, 0), yaw, dz=0.01)          # 차로 위, 진행 방향 따라
spawn("static.prop.schoolzoneboard", at(20, 3.2), yaw + 180)      # 오른쪽 길가, 그림이 다가오는 차 쪽
for k in range(4):                                                # 오른쪽 길가 펜스 4칸(8 m)
    spawn("static.prop.schoolzonefence", at(8 + 2.0 * k, 3.0), yaw)

cams = []
def cam(name, tf):
    bp = bpl.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", "1280")
    bp.set_attribute("image_size_y", "720")
    bp.set_attribute("fov", "90")
    c = world.spawn_actor(bp, tf)
    got = {}
    c.listen(lambda img: got.setdefault("img", img))
    cams.append((name, c, got))

base = sp.location
cam("driver", carla.Transform(base + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-5)))
side = base + f * 10 - r * 4 + carla.Location(z=4.0)
cam("side", carla.Transform(side, carla.Rotation(yaw=yaw + 35, pitch=-15)))

time.sleep(4.0)
ok = 0
for name, c, got in cams:
    for _ in range(40):
        if "img" in got:
            break
        time.sleep(0.25)
    if "img" in got:
        p = "%s/sz_test_%s.png" % (OUT, name)
        got["img"].save_to_disk(p)
        print("saved", p)
        ok += 1
    c.stop()

for _, c, _ in cams:
    c.destroy()
for a in actors:
    a.destroy()
print("SZ_TEST_OK" if ok == len(cams) and len(actors) == 6 else "SZ_TEST_PARTIAL")
