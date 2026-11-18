# S1 원본 CSV 정지 분석 — 중단 시점 기록

Drive `share_20261111_csv.tar.gz`에서 `closed_s1_prop_cb1.csv` 원문689행(tick3959..4647)을 직접 읽었다. 원본 archive는 `/home/jaey/pp_notes/closeout_20261118/share_20261111_csv.tar.gz`, Drive ID는 `1Tatm9WT-O6Vot_PYW8TcTXqzO7JU83eN`이다. archive/member SHA256은 `results/closeout_20261118/s1_stop_audit.json`에 저장했다.

- tick4460, route_s202.19m, ego7.553m/s에서 `LIDAR_CORRIDOR_BLOCKED`, n_occ1, Zone 요청0이 처음 나타난다. 당시 Risk 상한은13.278m/s이며 target은 source=zone,0이다.
- corridor blocked는178행이고, 마지막 target 미기록1행을 제외한177행 모두 Zone이 목표0을 선택한다. tick4518, route_s212.26m에서 속도0.010m/s가 관측된다. latch 이유 기록은0이며 health_ok는 모든 행에서1이다. CSV 수준의 직접 정지 원인은 Zone의 corridor blocked 요청으로 좁혀졌다.
- UNKNOWN_STOP은 시작4틱과 운행 중4372,4377..4378,4433의 총8틱이다. 운행 중4틱도 Zone/Risk 상한0이며 누락 latch와 구분된다.
- 학교구역175틱, 최고29.4192km/h, 30km/h 초과0틱. 마지막 tick4647에는 target이 없으며 보간하거나 이전 값을 채우지 않았다. route_finished는 CSV만으로 확인하지 못했다.

실제 장애물인지, 끝 경로의 투영/후보 클러스터 문제인지는 이 CSV에 cloud·TF·route·후보 ID/geometry가 없어 확정할 수 없다. tick4457..4522 및 UNKNOWN_STOP 전후의 same-run `/ego/lidar/points`, `/tf`, `/tf_static`, `/ego/state`, `/map/route`, `/map/zones`, occluder_status·ZoneInfo와 실제 경로/geometry를 확보해야 한다. 정지를 없애기 위해 UNKNOWN을 자유 주행으로 바꾸는 수정은 하지 않았다.

재현: `python3 scripts/audit_integration_stop_csv.py --archive /home/jaey/pp_notes/closeout_20261118/share_20261111_csv.tar.gz --member closed_s1_prop_cb1.csv --output <새 결과.json>`.

계측 주의: CSV의 latency_ms는 control `b9975a4`의 integ_watch에서 같은 관측 프로세스의 target callback 시각−ego callback 시각으로 만든 값이다.688행 중 음수1개도 존재하며 node 처리시간으로 바꿔 쓰지 않았다. ego/보행자 중심 거리도 전면 범퍼 여유로 대체하지 않았다. front_clearance_m 및 processing_ns는 출처가 없어 UNKNOWN이다.
