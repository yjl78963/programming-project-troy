std_msgs/Header header
uint64 tick                      # CARLA frame number
string source                    # "zone", "risk", "aeb_baseline"; ext: "acc", "traffic_light"
float64 speed                    # m/s, max allowed (0 = stop)
bool emergency                   # true = max braking allowed
string reason
