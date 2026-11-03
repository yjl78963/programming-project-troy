uint32 carla_id
string type                      # "walker", "vehicle"
geometry_msgs/Pose pose          # map frame, bottom center
geometry_msgs/Vector3 velocity   # m/s, map frame
geometry_msgs/Vector3 size       # m, length / width / height
uint32 visible_pixels            # pixels visible in camera_front (instance segmentation); 0 = not visible or GT camera off
float32[4] visible_bbox          # px [x_min, y_min, x_max, y_max] of the visible pixels in camera_front; zeros if none
