#include "storeyloc_sim_driver/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace storeyloc
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kPeak = 1.875;  // peak of d/du of min-jerk s(u)

double minjerk(double u)
{
  u = std::min(1.0, std::max(0.0, u));
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

double wrapPi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0) {a += 2.0 * kPi;}
  return a - kPi;
}

using P2 = std::array<double, 2>;

struct Path
{
  std::vector<double> s, x, y, h;  // node arc length, position, unwrapped heading
  double length = 0;

  // Cubic Hermite position (tangents from node headings => C1 velocity direction),
  // linear heading.
  void eval(double sv, double & ox, double & oy, double & oh) const
  {
    sv = std::min(length, std::max(0.0, sv));
    size_t i = std::upper_bound(s.begin(), s.end(), sv) - s.begin();
    if (i == 0) {i = 1;}
    if (i >= s.size()) {i = s.size() - 1;}
    const double ds = s[i] - s[i - 1];
    const double a = ds > 1e-12 ? (sv - s[i - 1]) / ds : 0.0;
    const double a2 = a * a, a3 = a2 * a;
    const double h00 = 2 * a3 - 3 * a2 + 1, h10 = a3 - 2 * a2 + a, h01 = -2 * a3 + 3 * a2,
      h11 = a3 - a2;
    ox = h00 * x[i - 1] + h10 * ds * std::cos(h[i - 1]) + h01 * x[i] + h11 * ds * std::cos(h[i]);
    oy = h00 * y[i - 1] + h10 * ds * std::sin(h[i - 1]) + h01 * y[i] + h11 * ds * std::sin(h[i]);
    oh = h00 * h[i - 1] + h10 * ds * slope(i - 1) + h01 * h[i] + h11 * ds * slope(i);
  }

  // dh/ds at node i (central difference, one-sided at the ends)
  double slope(size_t i) const
  {
    const size_t lo = i == 0 ? 0 : i - 1, hi = std::min(i + 1, s.size() - 1);
    const double d = s[hi] - s[lo];
    return d > 1e-12 ? (h[hi] - h[lo]) / d : 0.0;
  }
};

double smoother(double u) {return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));}

// Polyline whose corners are replaced by symmetric heading-blend (quintic) transitions:
// continuous heading, zero curvature at both ends of each transition.
Path buildPath(std::vector<P2> pts, double fillet)
{
  std::vector<P2> q;
  for (auto & p : pts) {
    if (q.empty() || std::hypot(p[0] - q.back()[0], p[1] - q.back()[1]) > 1e-6) {q.push_back(p);}
  }
  Path path;
  if (q.size() < 2) {return path;}
  auto push = [&path](double x, double y, double h) {
      path.x.push_back(x); path.y.push_back(y); path.h.push_back(h);
    };
  auto dirh = [&q](size_t i) {return std::atan2(q[i + 1][1] - q[i][1], q[i + 1][0] - q[i][0]);};
  double hcur = dirh(0);
  push(q[0][0], q[0][1], hcur);
  for (size_t i = 1; i + 1 < q.size(); ++i) {
    const P2 &a = q[i - 1], &c = q[i], &n = q[i + 1];
    const double li = std::hypot(c[0] - a[0], c[1] - a[1]);
    const double lo = std::hypot(n[0] - c[0], n[1] - c[1]);
    const double hnext = hcur + wrapPi(dirh(i) - hcur);
    const double delta = hnext - hcur;
    const double amax = std::min({fillet, 0.5 * li, 0.5 * lo});
    const double cosh_ = std::cos(0.5 * delta);
    if (amax < 1e-6 || std::fabs(delta) < 1e-6 || cosh_ < 0.2) {
      if (std::fabs(delta) > 1e-6 && cosh_ < 0.2) {
        throw std::runtime_error("path contains a near-reversal corner; add an offset waypoint");
      }
      push(c[0], c[1], hcur);
      continue;
    }
    // unit-length transition: chord length -> tangent length a per unit Lc
    const int N = 100;
    double ux = 0, uy = 0;
    for (int k = 0; k < N; ++k) {
      const double hm = hcur + delta * smoother((k + 0.5) / N);
      ux += std::cos(hm) / N; uy += std::sin(hm) / N;
    }
    const double chord = std::hypot(ux, uy);
    const double kappa = chord / (2.0 * cosh_);  // a = kappa * Lc
    const double Lc = amax / kappa;
    const double ax = c[0] - std::cos(hcur) * amax, ay = c[1] - std::sin(hcur) * amax;
    push(ax, ay, hcur);
    double px = ax, py = ay;
    for (int k = 1; k <= N; ++k) {
      const double hm = hcur + delta * smoother((k - 0.5) / N);
      px += std::cos(hm) * Lc / N; py += std::sin(hm) * Lc / N;
      if (k < N) {push(px, py, hcur + delta * smoother(static_cast<double>(k) / N));}
    }
    push(c[0] + std::cos(hnext) * amax, c[1] + std::sin(hnext) * amax, hnext);
    hcur = hnext;
  }
  push(q.back()[0], q.back()[1], hcur);
  const size_t m = path.x.size();
  path.s.assign(m, 0.0);
  for (size_t i = 0; i + 1 < m; ++i) {
    path.s[i + 1] = path.s[i] + std::hypot(path.x[i + 1] - path.x[i], path.y[i + 1] - path.y[i]);
  }
  path.length = path.s.back();
  return path;
}
}  // namespace

const char * segmentTypeName(Segment::Type t)
{
  switch (t) {
    case Segment::HOLD: return "hold";
    case Segment::WALK: return "walk";
    case Segment::TURN: return "turn";
    case Segment::STAIRS: return "stairs";
    case Segment::CRUISE: return "cruise";
    case Segment::ELEVATOR: return "elevator";
  }
  return "unknown";
}

struct Builder
{
  Trajectory & tr;
  const Building & b;
  const Params & p;
  Trajectory::Pose cur;
  int floor = 0;
  double t = 0;
  int seg = -1;
  std::string type = "settle";

  Builder(Trajectory & t_, const Building & b_, const Params & p_) : tr(t_), b(b_), p(p_) {}

  double floorZ(int f) const
  {
    if (f < 0 || f >= static_cast<int>(b.floor_z.size())) {
      throw std::runtime_error("floor index out of range: " + std::to_string(f));
    }
    return b.floor_z[f] + p.sensor_height;
  }
  double cabCmd(int f) const
  {
    if (f < 0 || f >= static_cast<int>(b.cabin_z_per_floor.size())) {
      throw std::runtime_error("cabin floor index out of range: " + std::to_string(f));
    }
    return b.cabin_z_per_floor[f] - b.cabin_z_per_floor[0];
  }

  void add(double T, std::function<Trajectory::Pose(double)> f, int floor_during, bool trans)
  {
    Trajectory::Piece pc;
    pc.t0 = t; pc.T = T; pc.f = std::move(f);
    pc.seg = seg; pc.type = type; pc.floor = floor_during; pc.trans = trans;
    tr.pieces_.push_back(std::move(pc));
    t += T;
  }

  void hold(double T)
  {
    if (T <= 0) {return;}
    const auto pose = cur;
    add(T, [pose](double) {return pose;}, floor, false);
  }

  void turnBy(double delta)
  {
    if (std::fabs(delta) < 1e-6) {return;}
    const double T = std::max(0.5, kPeak * std::fabs(delta) / p.max_yaw_rate);
    const auto s0 = cur;
    add(T, [s0, delta, T](double tau) {
        auto q = s0; q.yaw = s0.yaw + delta * minjerk(tau / T); return q;
      }, floor, false);
    cur.yaw = s0.yaw + delta;
  }

  // Move along polyline (starting at cur xy) to final z; used by walk & stairs.
  void path(std::vector<P2> pts, double speed, double z1, bool stairs, int to_floor)
  {
    pts.insert(pts.begin(), P2{cur.x, cur.y});
    const Path pa = buildPath(pts, stairs ? p.fillet_radius : 0.0);
    if (pa.length < 1e-6 && !stairs) {return;}
    if (pa.length < 1e-6) {throw std::runtime_error("stairs path has zero length");}
    const double h0 = pa.h.front();
    turnBy(wrapPi(h0 - cur.yaw));
    const auto s0 = cur;
    const double dz = z1 - s0.z;
    const double L3 = std::hypot(pa.length, dz);
    const double T = std::max(0.5, kPeak * L3 / speed);
    const double amp = stairs ? p.step_bob_amplitude : 0.0, fr = p.step_frequency;
    const int fl_from = floor;
    add(T, [pa, s0, dz, T, h0, amp, fr](double tau) {
        const double u = tau / T, m = minjerk(u);
        double x, y, h;
        pa.eval(m * pa.length, x, y, h);
        auto q = s0;
        q.x = x; q.y = y; q.yaw = s0.yaw + (h - h0);
        const double env = 16.0 * u * u * (1 - u) * (1 - u);
        q.z = s0.z + dz * m + amp * env * std::sin(2.0 * kPi * fr * tau);
        return q;
      }, fl_from, stairs);
    cur.x = pa.x.back(); cur.y = pa.y.back();
    cur.yaw = s0.yaw + (pa.h.back() - h0);
    cur.z = z1;
    if (stairs) {floor = to_floor;}
  }

  // Rest-to-rest walk along a polyline with a constant-speed cruise phase. Velocity ramps
  // use v = V*(3u^2-2u^3) over `ramp` seconds (continuous accel, zero at both ends).
  void cruise(const std::vector<P2> & pts_in, double V, double ramp, double fillet)
  {
    auto pts = pts_in;
    pts.insert(pts.begin(), P2{cur.x, cur.y});
    const Path pa = buildPath(pts, fillet);
    if (pa.length < 1e-6) {return;}
    const double h0 = pa.h.front();
    turnBy(wrapPi(h0 - cur.yaw));
    const auto s0 = cur;
    const double L = pa.length;
    const double Ta = std::min(ramp, L / V);   // ramps need V*Ta of the path
    const double T = Ta + L / V;
    add(T, [pa, s0, L, V, Ta, T, h0](double tau) {
        auto ramp_s = [V, Ta](double t) {   // distance covered in the first t<=Ta of a ramp
            const double u = t / Ta; return V * Ta * (u * u * u - 0.5 * u * u * u * u);
          };
        double sd;
        if (tau < Ta) {sd = ramp_s(tau);}
        else if (tau > T - Ta) {sd = L - ramp_s(T - tau);}
        else {sd = 0.5 * V * Ta + V * (tau - Ta);}
        double x, y, h;
        pa.eval(sd, x, y, h);
        auto q = s0; q.x = x; q.y = y; q.yaw = s0.yaw + (h - h0);
        return q;
      }, floor, false);
    cur.x = pa.x.back(); cur.y = pa.y.back();
    cur.yaw = s0.yaw + (pa.h.back() - h0);
  }

  void elevator(const Segment & sg)
  {
    const double tx = b.elev_x, ty = b.elev_y;
    if (std::hypot(tx - cur.x, ty - cur.y) > 0.05) {path({P2{tx, ty}}, p.default_walk_speed, cur.z, false, floor);}
    hold(sg.door_wait);
    if (sg.to_floor != floor) {
      const double dz = floorZ(sg.to_floor) - cur.z;
      const double dc = cabCmd(sg.to_floor) - cur.cab;
      const double T = std::max(2.0, kPeak * std::max(std::fabs(dz), std::fabs(dc)) / p.cabin_max_speed);
      const auto s0 = cur;
      add(T, [s0, dz, dc, T](double tau) {
          auto q = s0; const double m = minjerk(tau / T);
          q.z = s0.z + dz * m; q.cab = s0.cab + dc * m; return q;
        }, floor, true);
      cur.z = s0.z + dz; cur.cab = s0.cab + dc;
      floor = sg.to_floor;
    }
    hold(sg.door_wait);
  }
};

Trajectory Trajectory::build(const Scenario & sc, const Building & b, const Params & p)
{
  Trajectory tr;
  Builder bd(tr, b, p);
  bd.floor = sc.start.floor;
  bd.cur.x = sc.start.x; bd.cur.y = sc.start.y;
  bd.cur.yaw = sc.start.yaw_deg * kPi / 180.0;
  bd.cur.z = bd.floorZ(sc.start.floor);
  bd.cur.cab = bd.cabCmd(0);  // cabin starts at its bottom position (cmd 0)
  if (p.has_initial_pose) {
    const auto a = bd.cur;  // scenario start pose
    Trajectory::Pose s0 = a;
    s0.x = p.init_x; s0.y = p.init_y; s0.z = p.init_z; s0.yaw = p.init_yaw;
    const double dx = a.x - s0.x, dy = a.y - s0.y, dz = a.z - s0.z;
    const double dyaw = wrapPi(a.yaw - s0.yaw);
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double T = std::max({p.settle_seconds, kPeak * dist / p.settle_max_speed,
        kPeak * std::fabs(dyaw) / p.settle_max_yaw_rate});
    bd.cur = s0;
    bd.add(T, [s0, dx, dy, dz, dyaw, T](double tau) {
        auto q = s0; const double m = minjerk(tau / T);
        q.x = s0.x + dx * m; q.y = s0.y + dy * m; q.z = s0.z + dz * m;
        q.yaw = s0.yaw + dyaw * m; return q;
      }, bd.floor, false);
    bd.cur = a;
    bd.cur.yaw = s0.yaw + dyaw;
    bd.hold(p.settle_hold);
  } else {
    bd.hold(p.settle_seconds);
  }
  for (size_t i = 0; i < sc.segments.size(); ++i) {
    const auto & sg = sc.segments[i];
    bd.seg = static_cast<int>(i);
    bd.type = segmentTypeName(sg.type);
    switch (sg.type) {
      case Segment::HOLD: bd.hold(sg.seconds); break;
      case Segment::TURN: bd.turnBy(sg.yaw_deg * kPi / 180.0); break;
      case Segment::WALK: {
          if (sg.pts.empty()) {throw std::runtime_error("walk needs 'to'");}
          const double sp = sg.speed > 0 ? sg.speed : p.default_walk_speed;
          bd.path({sg.pts.back()}, sp, bd.cur.z, false, bd.floor);
          break;
        }
      case Segment::STAIRS: {
          if (sg.pts.empty()) {throw std::runtime_error("stairs needs 'path'");}
          const double sp = sg.speed > 0 ? sg.speed : p.default_stairs_speed;
          bd.path(sg.pts, sp, bd.floorZ(sg.to_floor), true, sg.to_floor);
          break;
        }
      case Segment::CRUISE: {
          if (sg.pts.empty()) {throw std::runtime_error("cruise needs 'path'");}
          const double sp = sg.speed > 0 ? sg.speed : p.default_walk_speed;
          bd.cruise(sg.pts, sp, sg.ramp, sg.fillet >= 0 ? sg.fillet : p.fillet_radius);
          break;
        }
      case Segment::ELEVATOR: bd.elevator(sg); break;
    }
  }
  tr.final_ = bd.cur;
  tr.final_floor_ = bd.floor;
  tr.final_seg_ = sc.segments.empty() ? -1 : static_cast<int>(sc.segments.size()) - 1;
  tr.duration_ = bd.t;
  return tr;
}

std::vector<double> Trajectory::pieceStarts() const
{
  std::vector<double> v;
  for (const auto & pc : pieces_) {v.push_back(pc.t0);}
  return v;
}

Sample Trajectory::sample(double t) const
{
  Sample s;
  if (pieces_.empty() || t >= duration_) {
    s.x = final_.x; s.y = final_.y; s.z = final_.z; s.yaw = final_.yaw; s.cab = final_.cab;
    s.seg_index = final_seg_;
    s.type = pieces_.empty() ? "settle" : pieces_.back().type;
    s.true_floor = final_floor_;
    s.in_transition = false;
    s.done = true;
    return s;
  }
  t = std::max(0.0, t);
  size_t i = std::upper_bound(pieces_.begin(), pieces_.end(), t,
      [](double tv, const Piece & pc) {return tv < pc.t0;}) - pieces_.begin();
  if (i > 0) {--i;}
  const Piece & pc = pieces_[i];
  const Pose q = pc.f(std::min(pc.T, t - pc.t0));
  s.x = q.x; s.y = q.y; s.z = q.z; s.yaw = q.yaw; s.cab = q.cab;
  s.seg_index = pc.seg; s.type = pc.type; s.true_floor = pc.floor; s.in_transition = pc.trans;
  return s;
}

}  // namespace storeyloc
