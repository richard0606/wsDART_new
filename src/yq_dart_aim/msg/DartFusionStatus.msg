std_msgs/Header header
string mode                   # DUAL_FUSED / SINGLE_TELE / SINGLE_WIDE / COASTING / NO_DATA
int32 cameras_present         # sysfs 清点 0/1/2
bool tele_fresh
bool wide_fresh
bool mapping_calibrated
float32 fused_x               # 融合目标 X（长焦 crop 帧）
float32 fused_y
float32 send_err              # 实际下发 err_of_pix
float32 aim_information
float32 pos_std               # KF 位置标准差(px)
float32 innovation_tele
float32 innovation_wide
string detail                 # 中文仲裁说明