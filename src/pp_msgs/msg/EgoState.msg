std_msgs/Header header
uint64 tick                      # CARLA frame number
geometry_msgs/Pose pose          # map frame, base_link
float64 speed                    # m/s, along heading
float64 accel                    # m/s^2, along heading (negative = decel)
float64 yaw_rate                 # rad/s
float64 route_s                  # m, distance along route from start
int32 lane_index                 # ext: current lane (0 = rightmost)
int32 lane_count                 # ext: lanes in same direction
