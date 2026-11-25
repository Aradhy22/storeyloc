# Belief over which floor the robot is on (StoreyLoc floor estimator).
std_msgs/Header header
int32 floor                  # most likely floor (committed floor id; changes only once the robot has settled)
float64[] probabilities      # posterior over floors, index = floor id
float64 confidence           # max(probabilities)
float64 entropy              # Shannon entropy of probabilities, nats
float64 baro_height          # filtered height [m] relative to floor 0 (reference = start pressure on initial_floor)
float64 vertical_velocity    # filtered vertical velocity [m/s]
bool in_transition_zone      # robot position is inside (or just left) a transition zone
string state                 # "on_floor" | "transitioning"
string transition_kind       # "none" | "stairs" | "elevator" | "unknown"
