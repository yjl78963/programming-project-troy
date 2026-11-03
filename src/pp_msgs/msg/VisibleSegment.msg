# One visible object in camera_front from the instance-segmentation camera (ground truth:
# evaluation / auto-labeling only, never used by the driving stack).
uint8 semantic_tag      # CARLA 0.9.15 tag: 12 pedestrian, 13 rider, 14 car, 15 truck, 16 bus, 17 train, 18 motorcycle, 19 bicycle
uint32 instance_id      # instance-segmentation id (not the actor id in CARLA 0.9.15)
uint32 actor_id         # matched CARLA actor (3D bounding-box projection); 0 = none (e.g. parked cars placed in the map)
uint32 pixels           # visible pixels
float32[4] bbox         # px [x_min, y_min, x_max, y_max] of the visible pixels
