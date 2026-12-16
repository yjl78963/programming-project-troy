#!/usr/bin/env python3
"""스쿨존 v3 소품 11종 스폰 + 사진 3장 (컨테이너에서 실행, 서버는 호스트)
노면 글자는 yaw = 차로 yaw 로 놓고 찍는다 → 사진에서 뒤집혔으면 규칙은 차로 yaw + 180."""
import math, socket, struct, sys, time
import carla

def gw():
    for line in open("/proc/net/route").readlines()[1:]:
        p = line.split()
        if p[1] == "00000000":
            return socket.inet_ntoa(struct.pack("<L", int(p[2], 16)))

OUT = "/home/builder/work"
cli = carla.Client(gw(), 2000); cli.set_timeout(30.0)
world = cli.get_world(); amap = world.get_map(); bpl = world.get_blueprint_library()
ids = sorted(b.id for b in bpl.filter("static.prop.schoolzone*"))
print("SCHOOL_BPS(%d):" % len(ids), ids)

# 60 m 앞까지 같은 도로로 곧게 이어지는 스폰 지점 고르기
sp = None
for cand in amap.get_spawn_points():
    wp = amap.get_waypoint(cand.location)
    ahead = wp.next(60.0)
    if ahead and ahead[0].road_id == wp.road_id and \
       abs(((ahead[0].transform.rotation.yaw - wp.transform.rotation.yaw) + 180) % 360 - 180) < 3:
        sp = wp.transform; break
if sp is None:
    sp = amap.get_spawn_points()[0]
print("start:", sp.location, "yaw", round(sp.rotation.yaw, 1))
f, r, yaw = sp.get_forward_vector(), sp.get_right_vector(), sp.rotation.yaw

def ground(l):
    lp = world.ground_projection(carla.Location(l.x, l.y, l.z + 2.0), 20.0)
    return lp.location if lp else l

actors, fails = [], []
def spawn(name, d_fwd, d_right, y, dz=0.03):
    loc = ground(sp.location + f * d_fwd + r * d_right)
    a = None
    for h in (dz, 0.10, 0.30):
        a = world.try_spawn_actor(bpl.find("static.prop." + name),
                                  carla.Transform(loc + carla.Location(z=h), carla.Rotation(yaw=y)))
        if a:
            break
    print("spawn %-28s %s" % (name, ("OK dz=%.2f" % h) if a else "FAIL"))
    (actors if a else fails).append(a or name)

# 차로 위 (노면 글자는 yaw = 차로 yaw 로 시험)
spawn("schoolzonestartmark", 8, 0, yaw, 0.01)
spawn("schoolzoneslowmark", 16, 0, yaw, 0.01)
spawn("schoolzonespeedmark", 21, 0, yaw, 0.01)
spawn("schoolzoneyellowcrosswalk", 27, 0, yaw, 0.01)
spawn("schoolzoneredpatch", 35, 0, yaw + 180, 0.01)        # 연구실에서 확인된 규칙
spawn("schoolzoneendmark", 45, 0, yaw, 0.01)
# 오른쪽 길가 (앞면 +X 가 도로 쪽 = yaw - 90)
side = 5.5
spawn("schoolzoneyellowcarpet", 27, side, yaw - 90)
spawn("schoolzoneboard", 12, side - 1.5, yaw + 180)
for k in range(3):
    spawn("schoolzonefence", 14 + 2 * k, side - 1.0, yaw)
for k in range(4):
    spawn("schoolzonewall", 32 + 2 * k, side + 1.0, yaw)
spawn("schoolzonegate", 44, side + 1.0, yaw - 90)

cams = []
def cam(name, tf, fov="90"):
    bp = bpl.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", "1280"); bp.set_attribute("image_size_y", "720"); bp.set_attribute("fov", fov)
    c = world.spawn_actor(bp, tf); got = {}
    c.listen(lambda img: got.setdefault("img", img)); cams.append((name, c, got))

base = sp.location
cam("driver", carla.Transform(base + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-6)))
cam("top", carla.Transform(base + f * 25 + carla.Location(z=38), carla.Rotation(yaw=yaw, pitch=-90)))
cam("side", carla.Transform(base + f * 18 - r * 6 + carla.Location(z=5), carla.Rotation(yaw=yaw + 40, pitch=-18)))
time.sleep(4.0)
ok = 0
for name, c, got in cams:
    for _ in range(40):
        if "img" in got:
            break
        time.sleep(0.25)
    if "img" in got:
        got["img"].save_to_disk("%s/sz3_%s.png" % (OUT, name)); print("saved sz3_%s.png" % name); ok += 1
    c.stop()
for _, c, _ in cams:
    c.destroy()
for a in actors:
    a.destroy()
print("FAILS:", fails)
print("SZ3_OK" if ok == 3 and not fails else "SZ3_PARTIAL")
