# Timestamp and coordinate frame (e.g., "base_link": X forward, Y left)
std_msgs/Header header

# Persistent tracker ID
uint32 track_id

# Object classification constants
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_PEDESTRIAN=2
uint8 CLASS_CYCLIST=3
uint8 classification

# Position in ego-vehicle frame (meters)
float32 x
float32 y

# Relative velocity in ego-vehicle frame (m/s; negative vx = closing in)
float32 vx
float32 vy

# Estimated Time-to-Collision in seconds (-1.0 if not closing)
float32 ttc_sec
