std_msgs/Header header        # stamp=图像帧时间
bool valid                    # 本帧是否按 MCU 提示选到了目标
int32 target_type             # 选择时用的 enemy 提示 0/1/2
int32 dart_id                 # cur 0~3
int32 class_id                # 模型类别 id；HSV=-1
float32 confidence            # 模型置信度；HSV=0
float32 center_x              # 目标质心 X（crop 帧像素，未滤波原始值）
float32 center_y              # 质心 Y
float32 err_x                 # 本节点自算 X 误差（含偏移、未乘 p_err），调试用
float32 err_y
float32 send_err              # 本路若直连下位机会发送的 yaw 误差（err_x×p_err、死区后；融合前对照用）
bool aimed                    # 本节点瞄准稳定判定
string mode                   # "model" | "hsv"