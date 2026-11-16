# 커밋 번호 대응표 (2026-11-16 이력 정리)

2026-11-16에 저장소 이력을 정리하면서 main, feat/jaewon-bridge, feat/jaewon-control, feat/yongjae-prototype-checkpoint의 커밋 번호가 모두 바뀌었다. 파일 내용과 커밋 날짜는 그대로다. 문서·스크립트·기록에 적힌 예전 번호는 아래 표로 찾는다.

| 예전 번호 | 새 번호 | 작성자 | 날짜 | 제목 |
| --- | --- | --- | --- | --- |
| `bf9ee45` | `cd344d8` | yjl78963 | 2026-09-28 | Initial commit |
| `ea6db11` | `da10f40` | yjl78963 | 2026-09-29 | Create pp_guide.txt |
| `4b0f5f2` | `8091803` | yjl78963 | 2026-10-04 | Add files via upload |
| `103bc8d` | `c4d3e22` | kkjjww62 | 2026-11-02 | Merge pull request #1 from yjl78963/docs/readme-update |
| `340ac16` | `7ca9584` | kkjjww62 | 2026-11-02 | 현재 계획 기준으로 재작성 |
| `0149fda` | `2f3ea03` | 김재원 | 2026-11-03 | Auto-labeling: export YOLO dataset from bags (GT visible_bbox, person only) |
| `154d1b3` | `62ee6a5` | 김재원 | 2026-11-03 | Detector fine-tuning tools: COCO-id labels, dark-box filter, mean fill, FP dump, conf sweep; 6 more collection scenes |
| `4b6ca85` | `8215ab3` | kkjjww62 | 2026-11-03 | Merge pull request #2 from yjl78963/feat/jaewon-bridge |
| `57264c2` | `1685f0e` | 김재원 | 2026-11-03 | Data-collection scenes: background traffic (traffic.py), C1 YAMLs, batch DETECT option |
| `80ac6a0` | `59b1982` | 김재원 | 2026-11-03 | Add S5 (night/rain weather) and S6 (van/bus in adjacent lane) scenarios |
| `9812233` | `1f62779` | 김재원 | 2026-11-03 | Remove accidentally committed YOLO val outputs; ignore runs/ |
| `9a5bd7e` | `c784a4d` | 김재원 | 2026-11-03 | pp_detection: YOLO detector (yolo11n, FP16, 1280), small/contained box filters, detection probe |
| `b706473` | `06b103b` | 김재원 | 2026-11-03 | pp_detection: YOLO detector (yolo11n, FP16, 1280), detection probe with LiDAR visibility |
| `b924376` | `296bfe7` | 김재원 | 2026-11-03 | eval_detector: zone FP (foot point within 30 m and 3.5 m of lane center) |
| `c1a705a` | `28fc658` | 김재원 | 2026-11-03 | F1/F3 fault injection (/sim/fault), GT visibility (instance segmentation) in Actor, probe with GT |
| `ddf7816` | `84f5c78` | 김재원 | 2026-11-03 | pp_msgs, pp_bridge v1 (lockstep, LocalPlanner), pp_bringup, S2 scenarios, scripts, RViz config |
| `e7de983` | `13ad34a` | 김재원 | 2026-11-03 | GT projection matching (/sim/gt/segments), multi-class auto-labeling, batch recording |
| `f323600` | `faf2b46` | 김재원 | 2026-11-03 | Bridge start delay, latched event QoS; probe: GT matching, recall by visibility, FP split |
| `f859028` | `5b24f6e` | 김재원 | 2026-11-03 | Add /sim/events (SimEvent): scenario_start, pedestrian_trigger, collision, route_finished |
| `1b834f2` | `f1cdce9` | 김재원 | 2026-11-04 | docs: make docs/interface_agreement.md the canonical agreement |
| `ebd2fa7` | `35db263` | 김재원 | 2026-11-04 | docs: add interface agreement snapshot (11/04) |
| `04fd065` | `c2a85b8` | 김재원 | 2026-11-05 | controller: throttle/brake rate limits, anti-windup, softer end of stop; control_metrics --series |
| `1303cb5` | `7dd1c06` | 김재원 | 2026-11-05 | calib_longitudinal.py: measure CARLA ego accel for fixed throttle/brake; revert no-throttle-while-slowing |
| `1a2d1f1` | `a312b85` | 김재원 | 2026-11-05 | record_bag: include /control/* in dev topics (controller metrics) |
| `24f69ce` | `698fc74` | 김재원 | 2026-11-05 | controller: integrate speed error only while cruising, kp_a 1.5 |
| `2594218` | `659bb0e` | 김재원 | 2026-11-05 | Merge branch 'main' into feat/jaewon-control |
| `27965ee` | `54cd86b` | 김재원 | 2026-11-05 | Merge branch 'main' into feat/jaewon-control |
| `3332b48` | `ab91dee` | 김재원 | 2026-11-05 | docs: fix 32ch hit counts (pedestrian-ahead ticks only) |
| `38d9e39` | `1ce2f5f` | 김재원 | 2026-11-05 | scripts: add lidar_hits.py (LiDAR points on the pedestrian per tick, CSV) |
| `41e01aa` | `b23c263` | 김재원 | 2026-11-05 | controller: stop at the end of the route (speed cap from remaining distance) |
| `464c8d5` | `d827634` | 김재원 | 2026-11-05 | Merge branch 'main' into feat/jaewon-control |
| `489cee1` | `af07591` | 김재원 | 2026-11-05 | gt_timeline.py: per-pedestrian visibility timeline from a bag (hidden before trigger?, CSV) |
| `4ae983d` | `5f8dfbc` | 김재원 | 2026-11-05 | Merge main (README) |
| `5637440` | `005956d` | 김재원 | 2026-11-05 | controller: longitudinal output from the measured CARLA map (engine braking, brake only to finish stops) |
| `56574d6` | `9981be8` | 김재원 | 2026-11-05 | docs: correct 800x600 child pixel height to ~15 px |
| `589bf34` | `3b4ae77` | 김재원 | 2026-11-05 | Merge branch 'main' into feat/jaewon-control |
| `887252a` | `a80cde3` | 이용재 | 2026-11-05 | docs: distinguish historical execution and user-reported evidence |
| `8ed6376` | `1485cd7` | 김재원 | 2026-11-05 | traffic: wait for navigation mesh before placing walkers; collect_and_train: SCENES, VAL |
| `9489b77` | `862743b` | 김재원 | 2026-11-05 | controller: no throttle while slowing down, profile follows faster-than-planned deceleration |
| `953a0e0` | `eb48807` | 김재원 | 2026-11-05 | Own controller (Stanley + jerk-limited profile + PID) behind controller:=own; stub profiles; ctl_route; tune/metrics scripts |
| `986c3dc` | `c402601` | 김재원 | 2026-11-05 | docs: add CARLA bag handoff notes for the 11/05 recordings |
| `9964a02` | `ac6dcfa` | 김재원 | 2026-11-05 | control_metrics: accel/jerk also from d(speed)/dt, peak times |
| `99f3ba7` | `b45ea38` | 이용재 | 2026-11-05 | test: add synthetic ROS bag and MCAP reproducibility checks |
| `a13a485` | `0a9b2ff` | 김재원 | 2026-11-05 | detector: C2 collection scenes + unattended collect-and-train script |
| `a9d34d7` | `33863dc` | 이용재 | 2026-11-05 | docs: document prototype reproduction scope and interface gaps |
| `b176c21` | `b6905b7` | 김재원 | 2026-11-05 | S7 consecutive pedestrians: pedestrians list with after_previous / min_ego_speed triggers |
| `b3a2a26` | `ebb0d8f` | 김재원 | 2026-11-05 | 합의서: ROS 네트워크 설정 제안 (ROS_LOCALHOST_ONLY=1 혼자, ROS_DOMAIN_ID=42 두 기기 연결) |
| `be0ed37` | `61ff7f4` | 김재원 | 2026-11-05 | S7: second child waits out of sight and enters the first child's hidden spot |
| `beac9da` | `3e645ee` | 김재원 | 2026-11-05 | config: LiDAR 32 -> 64 channels (1.28M points/s) |
| `de55cd4` | `79be5f4` | 이용재 | 2026-11-05 | feat: share tracking planning safety and evaluation prototypes |
| `efd3a5d` | `57f0412` | 김재원 | 2026-11-05 | scripts: lidar_hits summary counts only ticks with the pedestrian ahead |
| `f16e9ee` | `0001476` | 김재원 | 2026-11-05 | scenarios: S2 on R2 (Town01, van intrusion 0.3 m) and R1 (Town02, intrusion 0.6 m) |
| `f27dba3` | `affaee5` | 김재원 | 2026-11-05 | README: status, legal premise, 27조 rule, own controller, S5-S7 required, S6 van/bus, LiDAR 64ch, verified run commands, 11/04 roles, interim detection results |
| `114a1fb` | `9103faa` | 김재원 | 2026-11-06 | record_batch.sh: CARLA_RESTART=town/always starts/restarts CARLA itself |
| `158b565` | `9174b55` | 김재원 | 2026-11-06 | detection: default model c3 (carla_c3_v1.pt) at conf 0.6 |
| `1757fc1` | `6d222fb` | 김재원 | 2026-11-06 | R2: fixed van (physics false, spawn_dz 0.05) like R1 |
| `2f7f14f` | `497cd4d` | 김재원 | 2026-11-06 | gt_timeline: reference contact timing = measured +0.60 s (Town10 S2 d8m) |
| `48a08bd` | `2de04d9` | 김재원 | 2026-11-06 | R1/R2 triggers 9.5/9.0 m to match the Town10 S2 contact timing; gt_timeline contact timing |
| `70bdc91` | `1b7ab55` | 김재원 | 2026-11-06 | R1/R2: explicit clear weather matching the Town10 S2 evaluation runs |
| `897623e` | `f9b021f` | 김재원 | 2026-11-06 | R1: ego driving-line offset (route.ego_offset), clearance log, max_ticks in all scenarios |
| `9ebb1e0` | `b99c21c` | 김재원 | 2026-11-06 | bench_detector.py: latency of .pt / TensorRT .engine models on the same images |
| `e9bf2f8` | `4426bba` | 김재원 | 2026-11-06 | R1: fixed van (physics false), drift split along/toward ego lane, clearance after settle |
| `653b689` | `c114fe3` | 김재원 | 2026-11-07 | integration: integ.launch.py (bag / carla) + pp_integration providers and integ_watch |
| `a1275a1` | `ce00129` | 김재원 | 2026-11-07 | integ_watch: idle check on the steady clock (sim clock stops when the bag ends) |
| `acb285f` | `a658f17` | 이용재 | 2026-11-07 | docs: record D44 completion and November 8 integration handoff |
| `03dd00b` | `dd0d690` | 김재원 | 2026-11-08 | pp_msgs: Object.velocity_unknown (proposal 11/08); agreement: field + open question with default |
| `083ce8a` | `5d00f66` | 이용재 | 2026-11-08 | feat: verify D48 and prepare offline C3 detection cache export |
| `09e1d2f` | `72c6a84` | 김재원 | 2026-11-08 | integ.launch: conf arg (detector confidence override, empty = detection.yaml) |
| `1535b89` | `c87a61a` | 김재원 | 2026-11-08 | eval_detector: pedestrian segments from /sim/gt/segments count as walker boxes (GT matching gaps) |
| `182845e` | `e692f7d` | 이용재 | 2026-11-08 | feat: verify D45 and prepare P0 context integration trial |
| `1ac86f3` | `bf02111` | 김재원 | 2026-11-08 | bridge: extend route_s beyond the route ends; docs: integration rehearsal how-to |
| `1da8187` | `ccfc2fe` | 이용재 | 2026-11-08 | feat: verify D47 and prepare reviewed C3 CPU sample check |
| `3edd5b8` | `04109ca` | 김재원 | 2026-11-08 | scripts/plot_report_figures.py: mid-term figures (detector trade-off, TensorRT, control, 64ch delay) from the report-note numbers |
| `746f378` | `32dceb6` | 김재원 | 2026-11-08 | pp_integration: feet provider (box bottom within 2 px of image bottom = feet hidden), tracker state in fusion_status; integ_watch per-walker GT; scripts/velocity_delay.py |
| `74d0b64` | `e334ddb` | 김재원 | 2026-11-08 | agreement: network section carried over from main, integration run/QoS proposal, provider assumptions, route_s extension, bridge/detection parameter record; rehearsal guide: feet provider, velocity_delay |
| `790f8fe` | `04b53a1` | 김재원 | 2026-11-08 | plot_report_figures: note that c1's higher points all have zone FPs (selection rule 1) |
| `7ff4fa4` | `06ed1d5` | 김재원 | 2026-11-08 | docs: rehearsal result bundle location |
| `80618a0` | `8a76311` | 김재원 | 2026-11-08 | Closed loop with PR #3 P0 trial modules: integ.launch p0_trial, bridge realtime_rate, start_delay arg |
| `83cc3e4` | `8e169f7` | 김재원 | 2026-11-08 | scripts/make_demo_video.py: side-by-side demo video of two closed-loop recordings, aligned on the pedestrian trigger |
| `88d7680` | `5c8c5d5` | 김재원 | 2026-11-08 | docs: rehearsal results under pp_share/pp_runs/integ (same layout as ~/pp_runs) |
| `8f51d05` | `d11b413` | 김재원 | 2026-11-08 | scenarios: S2 speed stress variant (zone limit 50 km/h, occluder at 80 m for run-up) |
| `98e963a` | `286c86a` | 이용재 | 2026-11-08 | fix: accept reviewed comment-only laptop P0 sources |
| `9921493` | `de457b3` | 김재원 | 2026-11-08 | scenarios: remove s2_general_v50 (replaced by a planned 50 -> school-zone 30 entry scenario on a longer road) |
| `9ed46ab` | `7f0d71a` | 이용재 | 2026-11-08 | feat: prepare opt-in startup and ego-speed ROS trials |
| `af4ceda` | `14fd07c` | 이용재 | 2026-11-08 | docs: verify laptop Supervisor P0 pass and queue Risk check |
| `b3dfc8a` | `1404d3e` | 이용재 | 2026-11-08 | feat: prepare AEB speed correction and bounded presentation trials |
| `b8c19bc` | `1037479` | 이용재 | 2026-11-08 | feat: verify D49 and prepare a single C3 replay input bag |
| `c1ceb93` | `f5e3263` | 김재원 | 2026-11-08 | plot_report_figures: read the raw CSVs (sweep_road, bench_trt, control_metrics, ctl_series, lidar32/64, c3 results), add control time series, LiDAR hits, c3 training curve |
| `c4b2fed` | `c2b440b` | 이용재 | 2026-11-08 | feat: verify D46 and prepare P0 core launch preflight |
| `dd54b0c` | `b6c4bb4` | 김재원 | 2026-11-08 | eval_detector: score every walker (S7 two children), per-walker first visible -> first detection |
| `e61fe04` | `1427594` | 김재원 | 2026-11-08 | scenarios: S2 timing variant, trigger 4.5 m (fixed-slow baseline meets the child) |
| `ebb9a3c` | `0a91755` | 김재원 | 2026-11-08 | pp_integration: risk_status reliable/keep-last 5 (agreement QoS); note integ_watch QoS is observation-only |
| `f0494eb` | `aa6f5fa` | 김재원 | 2026-11-08 | pp_integration: right_lanes provider (S6 inner lane) + risk_evaluator_ctx_p0 (our providers + PR #3 speed tolerance) |
| `f386cde` | `926c037` | 김재원 | 2026-11-08 | scenarios: v50 variant is a GENERAL 50 km/h road section (outside a school zone), renamed s2_general_v50 |
| `f678b67` | `06e3a75` | 이용재 | 2026-11-08 | docs: verify Risk P0 pass and prepare integration proposal reply |
| `f7f2ddb` | `23adf3d` | 김재원 | 2026-11-08 | integration: per-tick fusion/risk outcome topics, Fast DDS SHM profile on by default |
| `043e3de` | `faa74cd` | 이용재 | 2026-11-09 | feat: prepare isolated integration checks on the current laptop |
| `0619473` | `4b2537f` | 김재원 | 2026-11-09 | scenarios: add S3 occlusion only (S2 layout, pedestrian disabled) |
| `09a53bc` | `2aa8cb2` | 이용재 | 2026-11-09 | feat: verify laptop integration result and prepare CARLA environment collection |
| `1d2577d` | `3dc81fb` | 이용재 | 2026-11-09 | docs: verify laptop AEB results and clarify research lab handoff |
| `228a419` | `31d166a` | 이용재 | 2026-11-09 | docs: verify GPU result and retain server setup as deferred work |
| `364fb34` | `6b884f9` | 이용재 | 2026-11-09 | docs: verify Nov 10 repository state and pin priority A execution |
| `3af28d9` | `483d801` | 김재원 | 2026-11-09 | scenarios: S1 max_ticks 2400 so the fixed-slow baseline can finish |
| `4bd1995` | `83bd77e` | 이용재 | 2026-11-09 | fix: add opt-in bounded Supervisor response-loss recovery |
| `6229322` | `b74bff2` | 김재원 | 2026-11-09 | scenarios: add S2 timing variant with 14 m trigger (30 km/h baseline timing) |
| `ba12bd6` | `165599d` | 김재원 | 2026-11-09 | scenarios: add S1 school zone entry/exit on R2 (50 -> 30 -> 50 km/h) |
| `bc99bec` | `fb0bead` | 이용재 | 2026-11-09 | feat: prepare isolated CUDA environment for laptop AEB integration |
| `c248416` | `fb20dcb` | 이용재 | 2026-11-09 | feat: prioritize AEB readiness checks and prepare lab validation runbook |
| `d08ad58` | `de2cf75` | 이용재 | 2026-11-09 | fix: apply straight-road AEB yaw profile from integration feedback |
| `0ad99da` | `dc99ea0` | 이용재 | 2026-11-10 | docs: publish standalone AEB recording analysis handoff |
| `1c76b10` | `b60e7d4` | 이용재 | 2026-11-10 | docs: publish downloadable response-grace handoff zip |
| `37bd81f` | `ae85584` | 이용재 | 2026-11-10 | feat: add opt-in occlusion creep and stationary LiDAR occluder trials |
| `3eceb52` | `b4a0b19` | 이용재 | 2026-11-10 | docs: reflect new control and 11 live reports in the creep LiDAR handoff |
| `42f5b1c` | `5b8fa4b` | 이용재 | 2026-11-10 | feat: prepare read-only AEB input export and stricter recorded cause audit |
| `490797a` | `d6c8dc3` | 이용재 | 2026-11-10 | fix: preserve uncertain objects across brief empty detections during braking |
| `4d3e05d` | `be391db` | 이용재 | 2026-11-10 | docs: include sensor road geometry and actual trial flags in freeze template |
| `4d5e6eb` | `50d71da` | 김재원 | 2026-11-10 | control: hard ceiling for low bounds (creep restart overshoot) |
| `537ebc6` | `c5d24a3` | 이용재 | 2026-11-10 | fix: prepare opt-in recovery for sparse LiDAR and partial Fusion observations |
| `5db74b4` | `dcf2aeb` | 이용재 | 2026-11-10 | docs: verify user response-grace pass and prepare team live retest handoff |
| `730b746` | `b9f551f` | 김재원 | 2026-11-10 | control: widen the low-bound guard (CARLA creep run 4d5e6eb) |
| `8c94f0f` | `9a5255c` | 이용재 | 2026-11-10 | docs: map PR requests to today's execution owners and commands |
| `919e121` | `4bc988d` | 이용재 | 2026-11-10 | docs: publish tested LiDAR and AEB recovery handoff for latest PR feedback |
| `a080bcb` | `4d39166` | 이용재 | 2026-11-10 | docs: record cumulative work report and evidence through Nov 10 |
| `b552060` | `d8b8f94` | 이용재 | 2026-11-10 | docs: publish shared Nov 12 handoff and prepare remaining presentation work |
| `bdc1061` | `e686c81` | 이용재 | 2026-11-10 | fix: retain elapsed track age during unconfirmed position holds |
| `bf12c9e` | `33fda5f` | 김재원 | 2026-11-10 | control: track the target speed from below (cap margin) |
| `c322bd0` | `b9975a4` | 김재원 | 2026-11-10 | control: limit the hard ceiling to crawl bounds (<= 1.0 m/s) |
| `e2787e6` | `6629ef1` | 김재원 | 2026-11-10 | control: low-speed cap margin so the 1.0 m/s creep bound is tracked from below |
| `52be8f5` | `8dfad15` | 김재원 | 2026-11-11 | docs: presentation brief - detector numbers match the 8-recording sweep (threshold 0.7) |
| `6ce1a59` | `ca9982b` | 김재원 | 2026-11-11 | docs: closed-loop result figures for 11/12 (final cb15635 data) + brief figure list |
| `83e3b0f` | `8fa6ac1` | 김재원 | 2026-11-11 | scripts: make_demo_video --align-s for runs without a child (S3) |
| `8d7d3d0` | `0a16a6a` | 이용재 | 2026-11-11 | feat: verify same-run sensor replay inputs and prepare AEB14 capture |
| `ad66ec8` | `b18fcd9` | 이용재 | 2026-11-11 | Replay new full-sensor CARLA bags with frozen fe5 decisions |
| `ba0e315` | `37f4c79` | 김재원 | 2026-11-11 | docs: presentation brief - fill final cb15635 results (S2 8 m, R1, R2, S1, videos) |
| `cb15635` | `e4673b7` | 이용재 | 2026-11-11 | Bound LiDAR ZoneInfo publication and retain stopped AEB responses |
| `dd45e50` | `61d9fd8` | 김재원 | 2026-11-11 | docs: presentation brief for 11/12 midterm (final version c322bd0 + cb15635) |
| `fe5c7f7` | `ff70033` | 이용재 | 2026-11-11 | fix: retain AEB brakes and LiDAR candidates on recorded inputs |
| `13c625d` | `dddc7a4` | 김재원 | 2026-11-16 | control: opt-in throttle-taper guard for crawl bounds (own.cap_guard_taper) |

스크립트에 전체 번호로 고정된 값: `f0494ebe590428d60d75705ca570b2e7653aedd4` → `aa6f5fae3082b3b33dc98022035066c6d2d7b0a5`
