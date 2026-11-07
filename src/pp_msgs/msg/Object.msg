uint32 track_id
string class_name
geometry_msgs/Point position     # map frame, bottom center of object
geometry_msgs/Vector3 velocity   # m/s, map frame
float32 distance                 # m, from base_link
float32 confidence               # 0..1
uint32 age                       # tracked ticks
uint32 num_points                # LiDAR points used for range
bool velocity_unknown            # true = velocity not confirmed yet (e.g. first observation); velocity field is then not valid.
                                 # Default false = velocity valid (existing producers unchanged). Proposal 11/08 (Kim Jaewon, not yet agreed)
