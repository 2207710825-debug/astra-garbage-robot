uint8 TASK_PICK=0
uint8 TASK_VACUUM=1
uint8 TASK_WIPE=2

std_msgs/Header header
string target_id
string class_name
uint8 task_type
float32 confidence
bool has_3d_pose
geometry_msgs/Pose pose
geometry_msgs/Polygon region
sensor_msgs/RegionOfInterest roi
