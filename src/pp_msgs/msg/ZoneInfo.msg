std_msgs/Header header
uint64 tick                      # CARLA frame number
uint8 zone_type                  # same values as Zone.type
float64 speed_limit              # m/s, current zone
float64 dist_to_next_zone        # m
float64 next_speed_limit         # m/s
Occlusion[] occlusions           # occlusions ahead
