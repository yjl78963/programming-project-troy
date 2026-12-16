#!/usr/bin/env python3
"""v7 확인: 과속경보 표지판, 단속 CCTV, 볼라드, 화단 (컨테이너에서 실행, 서버는 호스트)"""
import socket, struct, time
import carla

def gw():
    for line in open("/proc/net/route").readlines()[1:]:
        p = line.split()
        if p[1] == "00000000":
            return socket.inet_ntoa(struct.pack("<L", int(p[2], 16)))

OUT = "/home/builder/work"
cli = carla.Client(gw(), 2000); cli.set_timeout(30.0)
world = cli.get_world(); amap = world.get_map(); bpl = world.get_blueprint_library()
print("SCHOOL_BPS(%d)" % len(bpl.filter("static.prop.schoolzone*")))
DRV = carla.LaneType.Driving

pick = None
for cand in amap.get_spawn_points():
    wp = amap.get_waypoint(cand.location); ahead = wp.next(50.0)
    if not ahead or ahead[0].road_id != wp.road_id:
        continue
    if abs(((ahead[0].transform.rotation.yaw - wp.transform.rotation.yaw) + 180) % 360 - 180) > 3:
        continue
    r = wp
    while r.get_right_lane() and r.get_right_lane().lane_type == DRV and r.get_right_lane().lane_id * wp.lane_id > 0:
        r = r.get_right_lane()
    pick = r; break
outer = pick.transform
f, rv, yaw = outer.get_forward_vector(), outer.get_right_vector(), outer.rotation.yaw
o, hw = outer.location, pick.lane_width / 2

def ground(l):
    lp = world.ground_projection(carla.Location(l.x, l.y, l.z + 2.0), 20.0)
    return lp.location if lp else l

actors, fails = [], []
def spawn(name, loc, y, dz=0.03):
    loc = ground(loc); a = None
    for h in (dz, dz + 0.05, 0.30):
        a = world.try_spawn_actor(bpl.find("static.prop." + name), carla.Transform(loc + carla.Location(z=h), carla.Rotation(yaw=y)))
        if a:
            break
    print("spawn %-26s %s" % (name, ("OK dz=%.2f" % h) if a else "FAIL"))
    (actors if a else fails).append(a or name)

spawn("schoolzonespeedwarnboard", o + f * 12 + rv * (hw + 1.2), yaw + 180)     # 다가오는 차를 봄
for k in range(6):                                                              # 연석 따라 볼라드
    spawn("schoolzonebollard", o + f * (20 + 0.9 * k) + rv * (hw + 0.45), yaw)
spawn("schoolzoneplanter", o + f * 28 + rv * (hw + 1.2), yaw)
spawn("schoolzonecctvpole", o + f * 34 + rv * (hw + 1.3), yaw - 90)            # 팔·카메라가 도로 쪽
spawn("schoolzonenoparkboard", o + f * 31 + rv * (hw + 1.0), yaw + 180)

cams = []
def cam(name, tf):
    bp = bpl.find("sensor.camera.rgb"); bp.set_attribute("image_size_x", "1280"); bp.set_attribute("image_size_y", "720")
    c = world.spawn_actor(bp, tf); got = {}; c.listen(lambda img: got.setdefault("img", img)); cams.append((name, c, got))
cam("driver", carla.Transform(o + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-4)))
cam("side", carla.Transform(o + f * 16 - rv * 3 + carla.Location(z=2.5), carla.Rotation(yaw=yaw + 30, pitch=-8)))
time.sleep(4.0)
ok = 0
for name, c, got in cams:
    for _ in range(40):
        if "img" in got:
            break
        time.sleep(0.25)
    if "img" in got:
        got["img"].save_to_disk("%s/sz7_%s.png" % (OUT, name)); print("saved sz7_%s.png" % name); ok += 1
    c.stop()
for _, c, _ in cams:
    c.destroy()
for a in actors:
    a.destroy()
print("FAILS:", fails); print("SZ7_OK" if ok == 2 and not fails else "SZ7_PARTIAL")
