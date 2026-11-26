// ROS-free trajectory builder: scenario segments -> one continuous,
// minimum-jerk time-parameterised trajectory of (x, y, z, yaw, cabin).
#pragma once
#include <array>
#include <functional>
#include <string>
#include <vector>

namespace storeyloc
{

struct Building
{
  std::vector<double> floor_z;             // indexed by floor index
  double elev_x = 0.0, elev_y = 0.0;       // elevator centre (world xy)
  std::vector<double> cabin_z_per_floor;   // indexed by floor index
  double off_x = 0.0, off_y = 0.0, off_z = 0.0;  // rig model pose; joint cmd = world pose - offset
};

struct Segment
{
  enum Type { HOLD, WALK, TURN, STAIRS, ELEVATOR, CRUISE };
  Type type = HOLD;
  double seconds = 0.0;      // hold
  double speed = 0.0;        // walk / stairs (0 -> default)
  double yaw_deg = 0.0;      // turn (relative)
  double door_wait = 3.0;    // elevator
  int to_floor = 0;          // stairs / elevator
  std::vector<std::array<double, 2>> pts;  // walk: [to]; stairs/cruise: path
  double ramp = 2.0;         // cruise: accel/decel ramp time [s]
  double fillet = -1.0;      // cruise: corner rounding radius (<0 -> Params::fillet_radius)
};

struct Start
{
  int floor = 0;
  double x = 0.0, y = 0.0, yaw_deg = 0.0;
};

struct Scenario
{
  Start start;
  std::vector<Segment> segments;
};

struct Params
{
  double settle_seconds = 3.0;
  double sensor_height = 1.0;
  double max_yaw_rate = 1.0;        // rad/s, peak of the min-jerk yaw profile
  double step_bob_amplitude = 0.02; // m, stairs only
  double step_frequency = 1.8;      // Hz
  double cabin_max_speed = 1.0;     // m/s, peak
  double fillet_radius = 0.8;       // m, corner rounding on stairs paths
  double default_walk_speed = 1.0;
  double default_stairs_speed = 0.5;
  // Soft start: if has_initial_pose, the settle segment is a min-jerk move from the
  // initial pose to the scenario start pose (speed/yaw-rate limited, at least
  // settle_seconds long) followed by settle_hold seconds of rest. Otherwise the
  // trajectory starts at the start pose with a plain settle_seconds hold.
  bool has_initial_pose = false;
  double init_x = 0.0, init_y = 0.0, init_z = 0.0, init_yaw = 0.0;
  double settle_max_speed = 0.5;     // m/s, peak
  double settle_max_yaw_rate = 0.5;  // rad/s, peak
  double settle_hold = 2.0;          // s, rest at the start pose after the move
};

struct Sample
{
  double x = 0, y = 0, z = 0, yaw = 0, cab = 0;
  int seg_index = -1;
  std::string type;
  int true_floor = 0;
  bool in_transition = false;
  bool done = false;
};

const char * segmentTypeName(Segment::Type t);

class Trajectory
{
public:
  static Trajectory build(const Scenario & sc, const Building & b, const Params & p);
  double duration() const { return duration_; }
  Sample sample(double t) const;
  // start time of each piece (for diagnostics)
  std::vector<double> pieceStarts() const;

private:
  struct Pose { double x = 0, y = 0, z = 0, yaw = 0, cab = 0; };
  struct Piece
  {
    double t0 = 0, T = 0;
    std::function<Pose(double)> f;
    int seg = -1;
    std::string type;
    int floor = 0;
    bool trans = false;
  };
  std::vector<Piece> pieces_;
  Pose final_;
  int final_floor_ = 0;
  int final_seg_ = -1;
  double duration_ = 0;
  friend struct Builder;
};

}  // namespace storeyloc
