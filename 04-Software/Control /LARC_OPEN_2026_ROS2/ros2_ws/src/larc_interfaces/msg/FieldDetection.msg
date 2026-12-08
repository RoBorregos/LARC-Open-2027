# AI / classical field detection from one ZED left frame (robot frame, metres).
# header.stamp = image capture time: the EKF applies it as a delayed fix.
std_msgs/Header header
string backend
float32 infer_ms
float32 total_ms
float32 pitch          # chassis tilt used for the floor projection (rad, + = nose down)
float32 roll
float32[] tape_xy      # x0 y0 x1 y1 ... tape centre-line points
float32[] tape_sig     # 1-sigma per point (m)
float32[] edge_xy      # tape edge points
float32[] edge_sig
float32[] base_xy      # tree-base floor contact points
float32[] base_sig
float32[] corner_xy    # tree-base corners
float32[] corner_sig
