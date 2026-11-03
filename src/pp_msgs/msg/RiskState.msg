std_msgs/Header header
uint64 tick                      # CARLA frame number
uint8 FREE=0
uint8 OCCLUSION_STOPPABLE=1
uint8 OCCLUSION_PASS_FIRST=2
uint8 PEDESTRIAN_YIELD=3
uint8 decision
float64 v_allowed                # m/s
float64 min_ttc                  # s, large value if none
uint32 critical_track_id
string reason
