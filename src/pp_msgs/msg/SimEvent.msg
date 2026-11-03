std_msgs/Header header
uint64 tick                      # CARLA frame number
string event                     # "scenario_start", "pedestrian_trigger", "collision", "route_finished"
uint32 actor_id                  # related actor (pedestrian, collision partner), 0 if none
float64 value                    # trigger: gap (m), collision: impulse (N*s)
string detail                    # one-line human-readable description
