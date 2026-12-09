std_msgs/Header header
string flight_state
# Raw DJI display mode. -1 if unknown.
int16 display_mode
bool position_valid
float64 latitude_deg
float64 longitude_deg
float64 ellipsoid_altitude_m
# ROS ENU yaw, positive counterclockwise from east. NaN if unknown.
float64 yaw_radians
