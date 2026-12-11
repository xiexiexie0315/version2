# Auto aim feedback without work mode or shot count; header.stamp is host receive time.
std_msgs/Header header
float32[4] q  # w,x,y,z
float32 yaw  # 云台对地连续 yaw，rad。
float32 yaw_vel
float32 pitch  # 云台对地 pitch，rad。
float32 pitch_vel
float32 bullet_speed  # 裁判系统最近一次实测弹速，m/s。
