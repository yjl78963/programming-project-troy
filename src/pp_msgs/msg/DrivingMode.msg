std_msgs/Header header
uint64 tick                      # CARLA frame number
uint8 NORMAL=0
uint8 SCHOOL_ZONE=1
uint8 MRM=2
uint8 MRC=3                      # stopped after MRM
uint8 DEGRADED=4                 # ext
uint8 mode
string reason
