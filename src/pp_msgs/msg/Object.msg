uint32 track_id
string class_name
geometry_msgs/Point position     # map frame, bottom center of object
geometry_msgs/Vector3 velocity   # m/s, map frame
float32 distance                 # m, from base_link
float32 confidence               # 0..1
uint32 age                       # tracked ticks
uint32 num_points                # LiDAR points used for range
