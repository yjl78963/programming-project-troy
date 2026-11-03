# 환경 구축 기록 (연구실 PC)

검증한 명령만 적는다. 2026-11-02 김재원.

## 사양
- Ubuntu 22.04, RTX 2080 Ti (11 GB), NVIDIA 드라이버 595 (open)
- CARLA 0.9.15 (바이너리, Docker 미사용), ROS 2 Humble, Python 3.10

## 설치
```bash
# GPU 드라이버
sudo apt install -y nvidia-driver-595-open && sudo reboot

# CARLA 0.9.15 (~8 GB)
mkdir -p ~/carla && cd ~/carla
wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.15.tar.gz
tar -xzf CARLA_0.9.15.tar.gz && rm CARLA_0.9.15.tar.gz
sudo apt install -y libomp5 libvulkan1 vulkan-tools python3-pip
pip3 install --user carla==0.9.15 "numpy<2"

# ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-rosbag2-storage-mcap
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```
- LocalPlanner는 `~/carla/PythonAPI/carla/agents`를 쓴다 (bridge 파라미터 `carla_pythonapi`).
- `numpy<2` 고정: apt의 cv_bridge 등이 numpy 1.x 기준.

## 빌드·실행
```bash
cd ~/programming-project-troy
colcon build --symlink-install
source install/setup.bash

# 터미널 1
cd ~/carla && ./CarlaUE4.sh -quality-level=Low -prefernvidia
# 터미널 2 (저장소 루트에서)
ros2 launch pp_bringup s2.launch.py
```

## 측정 기준선 (2026-11-02, Town10HD_Opt)
| 조건 | ticks/s | 비고 |
| --- | --- | --- |
| 센서 없음, Low | 229.8 | `scripts/sync_tick_test.py --no-sensors` |
| 카메라+LiDAR, Low | 59.2 | 센서 누락 0 |
| 브리지 v0, realtime | 20.0 | rosbag 67 s, 토픽별 메시지 수 일치 |
| Epic, VRAM | — | CARLA 약 6.1 GB / 11 GB |

## 주의
- rclpy에서 `uint8[]` 필드에 `bytes`를 넣으면 매우 느리다 → `array.array('B')`로 넣는다 (2.9 → 20 ticks/s).
- 동기 모드 클라이언트가 비정상 종료되면 서버가 멈춘 것처럼 보인다 → `pkill -f CarlaUE4` 후 재시작.
- 오토파일럿 차량은 끄고(set_autopilot False) 한 틱 진행한 뒤 destroy 해야 종료 시 abort가 안 난다.
