#!/usr/bin/env python3
"""v4 확인: 빨간 바탕 이어 붙이기 + 그 위 글자/원30 (컨테이너에서 실행)"""
import socket, struct, time
import carla

def gw():
    for line in open("/proc/net/route").readlines()[1:]:
        p = line.split()
        if p[1] == "00000000":
            return socket.inet_ntoa(struct.pack("<L", int(p[2], 16)))

cli = carla.Client(gw(), 2000); cli.set_timeout(30.0)
world = cli.get_world(); amap = world.get_map(); bpl = world.get_blueprint_library()
ids = sorted(b.id for b in bpl.filter("static.prop.schoolzone*"))
print("SCHOOL_BPS(%d)" % len(ids))
sp = None
for cand in amap.get_spawn_points():
    wp = amap.get_waypoint(cand.location); ahead = wp.next(60.0)
    if ahead and ahead[0].road_id == wp.road_id and \
       abs(((ahead[0].transform.rotation.yaw - wp.transform.rotation.yaw) + 180) % 360 - 180) < 3:
        sp = wp.transform; break
sp = sp or amap.get_spawn_points()[0]
f, yaw = sp.get_forward_vector(), sp.rotation.yaw

def ground(l):
    lp = world.ground_projection(carla.Location(l.x, l.y, l.z + 2.0), 20.0)
    return lp.location if lp else l

actors, fails = [], []
def spawn(name, d, y, dz):
    loc = ground(sp.location + f * d); a = None
    for h in (dz, dz + 0.05):
        a = world.try_spawn_actor(bpl.find("static.prop." + name), carla.Transform(loc + carla.Location(z=h), carla.Rotation(yaw=y)))
        if a:
            break
    print("spawn %-24s d=%4.0f %s" % (name, d, ("OK dz=%.2f" % h) if a else "FAIL"))
    (actors if a else fails).append(a or name)

for k in range(4):                                   # 10 m 바탕 4장 = 40 m
    spawn("schoolzoneredbase", 10 + 10 * k, yaw, 0.01)
spawn("schoolzonespeedcircle", 8, yaw, 0.02)        # 빨간 바탕 위 글자는 +2 cm
spawn("schoolzonestartmark", 15, yaw, 0.02)
spawn("schoolzoneslowmark", 30, yaw, 0.02)

bp = bpl.find("sensor.camera.rgb"); bp.set_attribute("image_size_x", "1280"); bp.set_attribute("image_size_y", "720")
c = world.spawn_actor(bp, carla.Transform(sp.location + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-6)))
got = {}; c.listen(lambda img: got.setdefault("img", img)); time.sleep(4.0)
for _ in range(40):
    if "img" in got:
        break
    time.sleep(0.25)
if "img" in got:
    got["img"].save_to_disk("/home/builder/work/sz4_driver.png"); print("saved sz4_driver.png")
c.stop(); c.destroy()
for a in actors:
    a.destroy()
print("FAILS:", fails); print("SZ4_OK" if "img" in got and not fails else "SZ4_PARTIAL")
