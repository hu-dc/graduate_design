std_msgs/Header header

# Observation quality of this frame (Week 8 Day 1, V0.2).
bool valid                 # observation accepted and safe to fuse
uint8 reason               # 0 accepted, 1 no support, 2 single unsettled, 3 single jump,
                           # 4 transition, 5 non-finite velocity
uint8 support_count        # legs with a support candidate
float64 n_eff              # effective support number (sum w)^2 / sum w^2
float64 sigma              # std of the published velocity covariance (m/s per axis)
bool single_support        # exactly one supporting leg
float64 single_age         # settled contact age of that leg (s)
float64 reference_age      # age of the K4 continuity reference (s); inf when unset
float64 jump               # |v - reference| for single-support frames (m/s)
float64 disagreement       # D_v, weighted multi-leg disagreement (m/s)
float64 impact             # S_t, impact severity of the supporting legs (kN/s)
