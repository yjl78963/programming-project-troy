#!/usr/bin/env python3
"""CARLA 0.9.15 동기 모드 틱 테스트 (프로그래밍 프로젝트 · 1일차)

확인하는 것
  1) 클라이언트-서버 버전 일치
  2) 동기 모드 + fixed_delta_seconds = 0.05 s 로 world.tick() 이 도는지
  3) 카메라(1280x720, FOV 90)·LiDAR(32ch, 50 m, 20 Hz) 데이터가
     매 틱 같은 frame 번호로 도착하는지 (락스텝 확인, 대기 타임아웃 1 s)
  4) 실시간 대비 시뮬레이션 속도(RTF)

사용법
  ./CarlaUE4.sh 를 먼저 띄운 뒤
  python3 sync_tick_test.py                # 기본 400틱(시뮬 20 s)
  python3 sync_tick_test.py --no-sensors   # 센서 없이 순수 틱 속도만
  python3 sync_tick_test.py --town Town03
"""
import argparse
import queue
import time

import carla

DT = 0.05            # 동기 모드 고정 Δt [s]
SENSOR_TIMEOUT = 1.0  # 센서 대기 타임아웃 [s] (합의된 락스텝 타임아웃과 동일)


def make_camera(world, bp_lib, parent):
    bp = bp_lib.find('sensor.camera.rgb')
    bp.set_attribute('image_size_x', '1280')
    bp.set_attribute('image_size_y', '720')
    bp.set_attribute('fov', '90')
    bp.set_attribute('sensor_tick', '0.0')  # 매 틱
    # 차량 중심(base_link) 기준 앞쪽 1.5 m, 높이 1.6 m — 임시값, 합의서 기준으로 맞출 것
    tf = carla.Transform(carla.Location(x=1.5, z=1.6))
    return world.spawn_actor(bp, tf, attach_to=parent)


def make_lidar(world, bp_lib, parent):
    bp = bp_lib.find('sensor.lidar.ray_cast')
    bp.set_attribute('channels', '32')
    bp.set_attribute('range', '50')
    # Δt 0.05 s 에서 rotation_frequency 20 Hz → 틱 1번에 정확히 1회전
    bp.set_attribute('rotation_frequency', str(1.0 / DT))
    bp.set_attribute('points_per_second', '640000')  # 32ch × 20 Hz × 1000 pts
    bp.set_attribute('upper_fov', '10')
    bp.set_attribute('lower_fov', '-30')
    bp.set_attribute('sensor_tick', '0.0')
    tf = carla.Transform(carla.Location(x=0.0, z=2.0))
    return world.spawn_actor(bp, tf, attach_to=parent)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=2000)
    ap.add_argument('--tm-port', type=int, default=8000)
    ap.add_argument('--town', default=None, help='예: Town03 (생략 시 현재 맵 유지)')
    ap.add_argument('--ticks', type=int, default=400)
    ap.add_argument('--no-sensors', action='store_true')
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)  # 맵 로딩 대비 넉넉히
    print(f'[info] client {client.get_client_version()} / server {client.get_server_version()}')

    world = client.load_world(args.town) if args.town else client.get_world()
    print(f'[info] map = {world.get_map().name}')

    original_settings = world.get_settings()
    tm = client.get_trafficmanager(args.tm_port)
    sensors, actors = [], []

    try:
        # ── 동기 모드 설정 ─────────────────────────────
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        # 물리 서브스텝: 0.05 s ≤ 0.01 × 10 이어야 함 (기본값 그대로 충족)
        settings.substepping = True
        settings.max_substep_delta_time = 0.01
        settings.max_substeps = 10
        world.apply_settings(settings)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(0)   # 재현성
        world.tick()

        # ── ego 차량 ──────────────────────────────────
        bp_lib = world.get_blueprint_library()
        ego_bp = bp_lib.find('vehicle.lincoln.mkz_2020')
        ego_bp.set_attribute('role_name', 'ego_vehicle')  # carla-ros-bridge 기본 이름
        spawn = world.get_map().get_spawn_points()[0]
        ego = world.spawn_actor(ego_bp, spawn)
        actors.append(ego)
        world.tick()
        ego.set_autopilot(True, tm.get_port())

        # ── 센서 ──────────────────────────────────────
        queues = {}
        if not args.no_sensors:
            for name, maker in (('camera', make_camera), ('lidar', make_lidar)):
                s = maker(world, bp_lib, ego)
                q = queue.Queue()
                s.listen(q.put)
                sensors.append(s)
                queues[name] = q

        spectator = world.get_spectator()

        # ── 틱 루프 ──────────────────────────────────
        missed = 0
        t0 = time.perf_counter()
        sim0 = world.get_snapshot().timestamp.elapsed_seconds

        for i in range(args.ticks):
            frame = world.tick()

            # 락스텝 확인: 이번 frame 의 센서 데이터가 1 s 안에 와야 함
            got = {}
            for name, q in queues.items():
                try:
                    while True:
                        data = q.get(timeout=SENSOR_TIMEOUT)
                        if data.frame == frame:
                            got[name] = data
                            break
                        # 이전 frame 잔여 데이터는 버림
                except queue.Empty:
                    missed += 1
                    print(f'[warn] frame {frame}: {name} {SENSOR_TIMEOUT}s 타임아웃 '
                          f'(실 시스템이라면 여기서 최대 제동)')

            # 관전 카메라를 차 뒤로
            tf = ego.get_transform()
            back = tf.location - tf.get_forward_vector() * 8 + carla.Location(z=4)
            spectator.set_transform(carla.Transform(back, carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))

            if i % 20 == 0:
                v = ego.get_velocity()
                speed = 3.6 * (v.x ** 2 + v.y ** 2 + v.z ** 2) ** 0.5
                snap = world.get_snapshot()
                extra = ''
                if 'lidar' in got:
                    extra += f' lidar_pts={len(got["lidar"])}'
                if 'camera' in got:
                    extra += f' img={got["camera"].width}x{got["camera"].height}'
                print(f'tick {i:4d} frame {frame} sim_t={snap.timestamp.elapsed_seconds - sim0:6.2f}s '
                      f'speed={speed:5.1f} km/h{extra}')

        wall = time.perf_counter() - t0
        sim = world.get_snapshot().timestamp.elapsed_seconds - sim0
        print('\n===== 결과 =====')
        print(f'ticks        : {args.ticks}')
        print(f'sim time     : {sim:.2f} s (기대값 {args.ticks * DT:.2f} s)')
        print(f'wall time    : {wall:.2f} s')
        print(f'ticks/s      : {args.ticks / wall:.1f}  (20 이상이면 실시간 이상)')
        print(f'RTF          : {sim / wall:.2f}x')
        print(f'sensor misses: {missed}')

    finally:
        # 동기 모드를 안 풀고 죽으면 서버가 멈춘 것처럼 보이므로 반드시 복구
        for s in sensors:
            s.stop()
            s.destroy()
        for a in actors:
            a.set_autopilot(False, tm.get_port())
        world.tick()
        for a in actors:
            a.destroy()
        world.tick()
        tm.set_synchronous_mode(False)
        world.apply_settings(original_settings)
        print('[info] 설정 복구 및 액터 정리 완료')


if __name__ == '__main__':
    main()
