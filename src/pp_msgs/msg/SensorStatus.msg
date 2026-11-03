string name                      # "camera_front", "lidar_top"
bool ok
uint32 ticks_since_last          # ticks since last message (>= 6 = fault)
float64 delay                    # s, receive time - header.stamp
