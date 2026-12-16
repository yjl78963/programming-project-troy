#!/usr/bin/env python3
"""v6 확인: 편도 2차로 이상 도로에서 '모든 차로' 빨간 포장(차선은 보이게) + 방향별 시작/끝 + 바깥 차로 승하차구역
구역 길이 40 m. 우리 방향: 가까운 쪽 = 시작, 먼 쪽 = 끝 / 반대 방향: 먼 쪽 = 시작, 가까운 쪽 = 끝"""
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

def lanes_of(wp):
    """wp 와 같은 방향 차로들(바깥→안쪽) 과 반대 방향 차로들(안쪽→바깥)"""
    r = wp
    while r.get_right_lane() and r.get_right_lane().lane_type == DRV and r.get_right_lane().lane_id * wp.lane_id > 0:
        r = r.get_right_lane()
    same = [r]
    while same[-1].get_left_lane() and same[-1].get_left_lane().lane_type == DRV and same[-1].get_left_lane().lane_id * wp.lane_id > 0:
        same.append(same[-1].get_left_lane())
    opp = []
    l = same[-1].get_left_lane()
    if l and l.lane_type == DRV and l.lane_id * wp.lane_id < 0:
        opp.append(l)
        while opp[-1].get_right_lane() and opp[-1].get_right_lane().lane_type == DRV and opp[-1].get_right_lane().lane_id * l.lane_id > 0:
            opp.append(opp[-1].get_right_lane())
    return same, opp

pick = None
for cand in amap.get_spawn_points():
    wp = amap.get_waypoint(cand.location); ahead = wp.next(50.0)
    if not ahead or ahead[0].road_id != wp.road_id:
        continue
    if abs(((ahead[0].transform.rotation.yaw - wp.transform.rotation.yaw) + 180) % 360 - 180) > 3:
        continue
    same, opp = lanes_of(wp)
    if len(same) >= 2 and len(opp) >= 2:
        pick = (same, opp); break
if not pick:
    print("NO_MULTILANE_ROAD"); raise SystemExit(1)
same, opp = pick
base = same[0].transform                      # 바깥(오른쪽) 차로
f, r, yaw = base.get_forward_vector(), base.get_right_vector(), base.rotation.yaw
print("same lanes", [w.lane_id for w in same], "opp lanes", [w.lane_id for w in opp], "width", round(same[0].lane_width, 2))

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
    (actors if a else fails).append(a or name)

for w in same:                                  # 우리 방향 모든 차로
    c = w.transform.location
    for k in range(4):
        spawn("schoolzoneredlane", c + f * (10 + 10 * k), yaw, 0.01)
    spawn("schoolzonespeedcircle", c + f * 8, yaw, 0.02)
    spawn("schoolzonestartmark", c + f * 15, yaw, 0.02)
    spawn("schoolzoneendmark", c + f * 42, yaw, 0.02)
for w in opp:                                   # 반대 방향 모든 차로 (마주 오는 차 기준)
    c = w.transform.location
    for k in range(4):
        spawn("schoolzoneredlane", c + f * (10 + 10 * k), yaw + 180, 0.01)
    spawn("schoolzonespeedcircle", c + f * 42, yaw + 180, 0.02)
    spawn("schoolzonestartmark", c + f * 35, yaw + 180, 0.02)
    spawn("schoolzoneendmark", c + f * 8, yaw + 180, 0.02)
# 바깥 차로 오른쪽 가장자리 = 승하차구역, 그 옆 인도 = 표지판·발자국
o = same[0].transform.location; hw = same[0].lane_width / 2
spawn("schoolzonedropoffmark", o + f * 28 + r * (hw - 1.35), yaw, 0.03)
spawn("schoolzonedropoffboard", o + f * 24 + r * (hw + 1.0), yaw + 180, 0.03)
spawn("schoolzonenoparkboard", o + f * 16 + r * (hw + 1.0), yaw + 180, 0.03)
spawn("schoolzoneboard", o + f * 6 + r * (hw + 1.0), yaw + 180, 0.03)
spawn("schoolzoneendboard", o + f * 46 + r * (hw + 1.0), yaw + 180, 0.03)
spawn("schoolzonefootprints", o + f * 12 + r * (hw + 0.8), yaw - 90, 0.02)
print("spawned", len(actors), "fails", fails)

cams = []
def cam(name, tf):
    bp = bpl.find("sensor.camera.rgb"); bp.set_attribute("image_size_x", "1280"); bp.set_attribute("image_size_y", "720")
    c = world.spawn_actor(bp, tf); got = {}; c.listen(lambda img: got.setdefault("img", img)); cams.append((name, c, got))
mid = (same[0].transform.location + opp[-1].transform.location) * 0.5
cam("driver", carla.Transform(same[0].transform.location + carla.Location(z=1.8), carla.Rotation(yaw=yaw, pitch=-6)))
cam("top", carla.Transform(mid + f * 25 + carla.Location(z=45), carla.Rotation(yaw=yaw, pitch=-90)))
cam("opp", carla.Transform(opp[-1].transform.location + f * 55 + carla.Location(z=1.8), carla.Rotation(yaw=yaw + 180, pitch=-6)))
time.sleep(4.0)
ok = 0
for name, c, got in cams:
    for _ in range(40):
        if "img" in got:
            break
        time.sleep(0.25)
    if "img" in got:
        got["img"].save_to_disk("%s/sz6_%s.png" % (OUT, name)); print("saved sz6_%s.png" % name); ok += 1
    c.stop()
for _, c, _ in cams:
    c.destroy()
for a in actors:
    a.destroy()
print("SZ6_OK" if ok == 3 and not fails else "SZ6_PARTIAL")
