geometry_msgs/TransformStamped pose_stamp
uint8 num_interations
uint32 num_correspondence
uint32 num_total_point
float32 correspondence_ratio
float32 fitness_score
float32 map_ratio

geometry_msgs/Transform correct_transform
float32 correct_distance
float32 correct_angle

#localization states
int8 LOCALIZATION_LOST           = -4
int8 LOCALIZATION_NO_MAP         = -3
int8 LOCALIZATION_NO_SENSOR      = -2
int8 LOCALIZATION_DELOCALIZED    = -1
int8 LOCALIZATION_NO_INFO        = 0
int8 LOCALIZATION_OK             = 1
int8 state
