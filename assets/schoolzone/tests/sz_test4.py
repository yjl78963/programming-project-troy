#!/usr/bin/env python3
"""v5 확인 + 반대 차로 꾸미기 예시 (컨테이너에서 실행, 서버는 호스트)
자차 차로: 빨간 바탕 4장 + 원30 + 시작 표시 / 반대 차로: 같은 구성, yaw +180 (마주 오는 차 기준)
오른쪽 길가: 승하차구역 노면+표지판, 주정차 금지, 끝 표지판, 노란 발자국"""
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

# 곧은 도로 + 바로 왼쪽에 반대 방향 차로가 있는 스폰 지점
wp0 = opp = None
for cand in amap.get_spawn_points():
    wp = amap.get_waypoint(cand.location); ahead = wp.next(50.0)
    if not ahead or ahead[0].road_id != wp.road_id:
        continue
    if abs(((ahead[0].transform.rotation.yaw - wp.transform.rotation.yaw) + 180) % 360 - 180) > 3:
        continue
    left = wp.get_left_lane()
    if left and left.lane_type == carla.LaneType.Driving and left.lane_id * wp.lane_id < 0:
        wp0, opp = wp, left; break
if wp0 is None:
    print("NO_TWO_WAY_ROAD_FOUND"); raise SystemExit(1)
sp = wp0.transform
f, r, yaw = sp.get_forward_vector(), sp.get_right_vector(), sp.rotation.yaw
lane_off = opp.transform.location - sp.location            # 반대 차로 중심까지
print("ego lane", wp0.lane_id, "opp lane", opp.lane_id, "width", round(wp0.lane_width, 2))

def ground(l):
    lp = world.ground_projection(carla.Location(l.x, l.y, l.z + 2.0), 20.0)
    return lp.location if lp else l

actors, fails = [], []
def spawn(name, loc, y, dz):
    loc = ground(loc); a = None
    for h in (dz, dz + 0.05, 0.30):
        a = world.try_spawn_actor(bpl.find("static.prop." + name), carla.Transform(loc + carla.Location(z=h), carla.Rotation(yaw=y)))
        if a:
            break
    print("spawn %-26s %s" % (name, ("OK dz=%.2f" % h) if a else "FAIL"))
    (actors if a else fails).append(a or name)

L = sp.location
for k in range(4):                                         # 자차 차로 40 m
    spawn("schoolzoneredbase", L + f * (10 + 10 * k), yaw, 0.01)
    spawn("schoolzoneredbase", L + lane_off + f * (10 + 10 * k), yaw + 180, 0.01)   # 반대 차로 40 m
spawn("schoolzonespeedcircle", L + f * 8, yaw, 0.02)
spawn("schoolzonestartmark", L + f * 15, yaw, 0.02)
spawn("schoolzonespeedcircle", L + lane_off + f * 42, yaw + 180, 0.02)              # 반대 차로 입구 = 먼 쪽
spawn("schoolzonestartmark", L + lane_off + f * 35, yaw + 180, 0.02)
# 오른쪽 길가
cw = wp0.lane_width / 2
spawn("schoolzonedropoffmark", L + f * 30 + r * (cw - 1.25), yaw, 0.03)            # 차로 오른쪽 가장자리
spawn("schoolzonedropoffboard", L + f * 26 + r * (cw + 1.0), yaw + 180, 0.03)
spawn("schoolzonenoparkboard", L + f * 18 + r * (cw + 1.0), yaw + 180, 0.03)
spawn("schoolzoneendboard", L + f * 48 + r * (cw + 1.0), yaw + 180, 0.03)
spawn("schoolzonefootprints", L + f * 12 + r * (cw + 0.8), yaw - 90, 0.02)        # 발끝이 도로 쪽

cams = []
def cam(name, tf):
    bp = bpl.find("sensor.camera.rgb"); bp.set_attribute("image_size_x", "1280"); bp.set_attribute("image_size_y", "720")
    c = world.spawn_actor(bp, tf); got = {}; c.listen(lambda img: got.setdefault("img", img)); cams.append((name, c, got))
cam("driver", carla.Transform(L + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-6)))
cam("top", carla.Transform(L + f * 28 + lane_off * 0.5 + carla.Location(z=40), carla.Rotation(yaw=yaw, pitch=-90)))
cam("opp", carla.Transform(L + lane_off + f * 55 + carla.Location(z=1.8), carla.Rotation(yaw=yaw + 180, pitch=-6)))
time.sleep(4.0)
ok = 0
for name, c, got in cams:
    for _ in range(40):
        if "img" in got:
            break
        time.sleep(0.25)
    if "img" in got:
        got["img"].save_to_disk("%s/sz5_%s.png" % (OUT, name)); print("saved sz5_%s.png" % name); ok += 1
    c.stop()
for _, c, _ in cams:
    c.destroy()
for a in actors:
    a.destroy()
print("FAILS:", fails); print("SZ5_OK" if ok == 3 and not fails else "SZ5_PARTIAL")
