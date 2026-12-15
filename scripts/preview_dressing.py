#!/usr/bin/env python3
"""Pictures of a scenario's school dressing before driving it (Kim Jaewon 12/15).

Builds the route as the bridge does, places the scenario's `school_dressing` (props + children)
and its event vehicles, and saves camera pictures along the route: a driver's view (2 m behind and
1.7 m above the route point, looking ahead) and a chase view (8 m behind, 5 m up). Children walk for
a few seconds first so they are seen moving apart. Everything is destroyed at the end.

    python3 scripts/preview_dressing.py scenarios/lap_town10_school.yaml OUTDIR [s1 s2 ...]
CARLA must be running.
"""
import os
import queue
import sys

import carla
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pp_bridge'))
from pp_bridge.dressing import SchoolDressing  # noqa: E402
from pp_bridge.route import Route  # noqa: E402
from pp_bridge.scenario import MultiScene, ParkedCrossing  # noqa: E402


class Log:
    def info(self, m):
        print(m, flush=True)
    warn = warning = error = info


def main():
    scn = yaml.safe_load(open(sys.argv[1]))
    out = sys.argv[2]
    os.makedirs(out, exist_ok=True)
    marks = [float(x) for x in sys.argv[3:]] or [5.0, 30.0, 150.0, 195.0, 215.0, 260.0, 330.0]
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != scn['town']:
        world = client.load_world(scn['town'])
    orig = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode = True
    s.fixed_delta_seconds = 0.05
    world.apply_settings(s)
    cams, scene, dress = [], None, None
    try:
        cmap = world.get_map()
        rc = scn['route']
        route = Route(carla, cmap, cmap.get_spawn_points()[rc['start_spawn_index']].location,
                      float(rc['length']), rc.get('step', 2.0), lane_shift=int(rc.get('lane_shift', 0)),
                      turns=rc.get('turns'))
        log = Log()
        if scn.get('events'):
            scene = MultiScene(carla, world, route, scn, log)
        elif scn.get('occluder'):
            scene = ParkedCrossing(carla, world, route, scn, log)
        if scene:
            scene.spawn()
        dress = SchoolDressing(carla, world, route, scn.get('school_dressing'), log)
        dress.spawn()
        for f in range(60):       # 3 s: children start walking
            world.tick()
            dress.update(world.get_snapshot().frame, 0.05)
        lib = world.get_blueprint_library()
        bp = lib.find('sensor.camera.rgb')
        bp.set_attribute('image_size_x', '1280')
        bp.set_attribute('image_size_y', '720')
        bp.set_attribute('fov', '90')
        q = queue.Queue()
        for sm in marks:
            wp = route.waypoint_at(sm)
            tf = wp.transform
            fwd = tf.get_forward_vector()
            for name, back, up, pitch in (('driver', 2.0, 1.7, -3.0), ('chase', 8.0, 5.0, -18.0)):
                loc = carla.Location(x=tf.location.x - fwd.x * back, y=tf.location.y - fwd.y * back,
                                     z=tf.location.z + up)
                cam = world.spawn_actor(bp, carla.Transform(loc, carla.Rotation(pitch=pitch, yaw=tf.rotation.yaw)))
                cams.append(cam)
                cam.listen(q.put)
                for _ in range(3):
                    world.tick()
                    dress.update(world.get_snapshot().frame, 0.05)
                img = None
                while not q.empty():
                    img = q.get()
                if img is not None:
                    path = os.path.join(out, f's{sm:05.1f}_{name}.png')
                    img.save_to_disk(path)
                    print('saved', path, flush=True)
                cam.stop()
                cam.destroy()
                cams.remove(cam)
        print(f'PREVIEW_OK {len(dress.props)} props {len(dress.kids)} children', flush=True)
    finally:
        for c in cams:
            c.destroy()
        if dress:
            dress.destroy()
        if scene:
            scene.destroy()
        world.apply_settings(orig)


if __name__ == '__main__':
    main()
