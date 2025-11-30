Header header

# Unique identifier for this trajectory.
uint32 trajectory_id

# ================= SUPER extensions =================
# Bit-mask describing the content of the trajectory.
uint32 type
uint32 HEART_BEAT                  =   1    # (1<<0)
uint32 POSITION_TRAJ               =   2    # (1<<1)
uint32 YAW_TRAJ                    =   4    # (1<<2)
uint32 YAW_COMMAND                 =   8    # (1<<3)
uint32 EMER_STOP                   =   16   # (1<<4)

# Piece-wise polynomial information.
uint32 piece_num_yaw
uint32 piece_num_pos
uint32 order_pos
uint32 order_yaw

# Yaw trajectory expressed in polynomial form.
time     start_WT_yaw
float64  yaw
float64  yaw_rate
float64[] coef_yaw
float64[] time_yaw

# Position trajectory expressed in polynomial form.
time     start_WT_pos
float64[] coef_pos_x
float64[] coef_pos_y
float64[] coef_pos_z
float64[] time_pos

# ================= Legacy fields (for compatibility) =================
# The action command for legacy trajectory servers.
uint32 ACTION_ADD           =   1
uint32 ACTION_ABORT         =   2
uint32 ACTION_WARN_START    =   3
uint32 ACTION_WARN_FINAL    =   4
uint32 ACTION_WARN_IMPOSSIBLE = 5
uint32 action

# Order description for legacy consumers.
uint32 num_order
uint32 num_segment

# Polynomial coefficients used by legacy consumers.
float64 start_yaw
float64 final_yaw
float64[] coef_x
float64[] coef_y
float64[] coef_z
float64[] time
float64   mag_coeff
uint32[]  order

string debug_info
