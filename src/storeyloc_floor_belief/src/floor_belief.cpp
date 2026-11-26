#include "storeyloc_floor_belief/floor_belief.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace storeyloc
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}

int floorFromPressure(const std::vector<double> & ref_pa, double pressure_pa, double * margin_pa)
{
  if (ref_pa.empty()) {return -1;}
  int best = 0;
  double d1 = 1e300, d2 = 1e300;
  for (size_t i = 0; i < ref_pa.size(); ++i) {
    const double d = std::abs(ref_pa[i] - pressure_pa);
    if (d < d1) {d2 = d1; d1 = d; best = static_cast<int>(i);}
    else if (d < d2) {d2 = d;}
  }
  if (margin_pa) {*margin_pa = ref_pa.size() > 1 ? d2 - d1 : 1e300;}
  return best;
}

FloorBelief::FloorBelief(const FloorBeliefParams & p)
: p_(p), ref_(p.pa_per_m, p.ref_init_s, p.ref_start_s), committed_(std::max(0, p.initial_floor))
{
  if (p_.initial_floor < 0) {
    if (p_.floor_ref_pressure_pa.size() != p_.floor_heights.size()) {
      throw std::runtime_error("initial_floor < 0 (cold start) needs floor_ref_pressure_pa for every floor");
    }
    floor_known_ = false;
    p_.initial_floor = 0;   // provisional; replaced once the pressure window has been averaged
  }
  const int n = static_cast<int>(p_.floor_heights.size());
  belief_ = Eigen::VectorXd::Zero(n);
  belief_(p_.initial_floor) = 1.0;
  x_ << p_.floor_heights[p_.initial_floor], 0.0, 0.0;
  P_ = Eigen::Vector3d(0.01, 0.01, 0.05 * 0.05).asDiagonal();
  zone_last_in_.assign(p_.zones.size(), -1e9);
  fillOutput(0.0);
}

void FloorBelief::onImu(double t, double ax, double ay, double az,
  double qx, double qy, double qz, double qw, bool orientation_valid)
{
  double az_w = az;  // level assumption
  const double nq = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (orientation_valid && nq > 0.5) {
    qx /= nq; qy /= nq; qz /= nq; qw /= nq;
    const double r20 = 2.0 * (qx * qz - qw * qy);
    const double r21 = 2.0 * (qy * qz + qw * qx);
    const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
    az_w = r20 * ax + r21 * ay + r22 * az;
  }
  const double a = az_w - p_.gravity;
  if (kf_init_) {predict(t, a, p_.accel_sigma);}
  last_a_ = a;
  last_imu_t_ = t;

  // IMU vertical channel (independent of the barometer, hence of its drift). The velocity is integrated from the
  // bias-corrected acceleration and zeroed whenever the robot has been quiet at rest (ZUPT), so it only has to hold
  // over a ride. "Stopped" = quiet for stop_quiet_s with a small integrated velocity.
  if (last_imu_int_t_ > -1e8) {
    const double dt = std::min(t - last_imu_int_t_, 0.05);
    const double ac = a - a_bias_;
    const bool quiet = std::abs(ac) < p_.stop_quiet_acc;
    if (quiet) {
      if (quiet_since_ < 0.0) {quiet_since_ = t;}
    } else {
      quiet_since_ = -1.0;
    }
    if (dt > 0.0) {v_imu_ += ac * dt;}
    if (kf_init_ && !moving_ && !episode_ && quiet && t - quiet_since_ >= 1.0) {
      v_imu_ = 0.0;
      a_bias_ += std::min(1.0, dt / 20.0) * (a - a_bias_);
    }
    imu_stopped_ = quiet_since_ >= 0.0 && (t - quiet_since_) >= p_.stop_quiet_s && std::abs(v_imu_) < p_.stop_max_v;
  }
  last_imu_int_t_ = t;
}

void FloorBelief::predict(double t, double a, double sigma_a)
{
  const double dt = t - t_kf_;
  if (dt <= 0.0) {return;}
  t_kf_ = t;
  const double u = a - x_(2);
  x_(0) += x_(1) * dt + 0.5 * u * dt * dt;
  x_(1) += u * dt;
  Eigen::Matrix3d F;
  F << 1, dt, -0.5 * dt * dt,
    0, 1, -dt,
    0, 0, 1;
  Eigen::Vector3d G(0.5 * dt * dt, dt, 0.0);
  Eigen::Matrix3d Q = sigma_a * sigma_a * G * G.transpose();
  Q(2, 2) += p_.accel_bias_walk * p_.accel_bias_walk * dt;
  P_ = F * P_ * F.transpose() + Q;
}

void FloorBelief::updateHeight(double z, double r)
{
  const double S = P_(0, 0) + r;
  const Eigen::Vector3d K = P_.col(0) / S;
  const double y = z - x_(0);
  x_ += K * y;
  Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d KH = Eigen::Matrix3d::Zero();
  KH.col(0) = K;
  P_ = (I - KH) * P_ * (I - KH).transpose() + K * r * K.transpose();  // Joseph form
}

void FloorBelief::onPosition(double t, double x, double y, int frame_floor, double z)
{
  const int ff = frame_floor >= 0 ? frame_floor : committed_;
  pos_x_ = x;
  pos_y_ = y;
  pos_t_ = t;
  for (size_t i = 0; i < p_.zones.size(); ++i) {
    if (p_.zones[i].frame >= 0 && p_.zones[i].frame != ff) {continue;}
    if (p_.zones[i].contains(x, y, p_.zone_margin)) {zone_last_in_[i] = t;}
  }
  // Fresh localizer poses only (a held hint repeats the identical pose while scans are gated).
  const double zz = std::isfinite(z) ? z : 0.0;
  if (x == zlast_[0] && y == zlast_[1] && zz == zlast_[2]) {return;}
  zlast_ = {x, y, zz};
  // A new floor frame, or poses resuming after a gap (gated segment, lost/re-initialised localizer: its z then converges
  // from the initial pose's z), restart the z history; the first z_settle_s of the new run are not trusted.
  if (ff != z_frame_ || (t - last_fresh_t_) > 1.0) {
    z_frame_ = ff;
    zs_.clear();
    xyh_.clear();
    zev_since_ = -1.0;
    z_settle_until_ = t + p_.z_settle_s;
  }
  last_fresh_t_ = t;
  xyh_.push_back({t, x, y});
  while (!xyh_.empty() && xyh_.front()[0] < t - 3.0) {xyh_.pop_front();}
  if (std::isfinite(z)) {zEvidence(t, z);}
}

double FloorBelief::locSpeed(double t) const
{
  // horizontal localizer speed over the last ~2 s (0 if there is not enough history)
  if (xyh_.size() < 2) {return 0.0;}
  const auto & b = xyh_.back();
  if (t - b[0] > 1.0) {return 0.0;}
  const std::array<double, 3> * a = &xyh_.front();
  for (const auto & q : xyh_) {if (q[0] <= b[0] - 2.0) {a = &q;} else {break;}}
  const double dt = b[0] - (*a)[0];
  if (dt < 1.0) {return 0.0;}
  return std::hypot(b[1] - (*a)[1], b[2] - (*a)[2]) / dt;
}

namespace
{
double medianOf(std::vector<double> v)
{
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}
}  // namespace

void FloorBelief::zEvidence(double t, double z)
{
  if (t < z_settle_until_) {return;}
  zs_.emplace_back(t, z);
  while (!zs_.empty() && zs_.front().first < t - p_.zev_ref_old_s - 1.0) {zs_.pop_front();}
  if (!p_.zev_enabled || !p_.use_zones || !kf_init_ || moving_ || episode_ || t < block_entry_until_ ||
    z_frame_ != committed_)
  {
    zev_since_ = -1.0;
    return;
  }
  // only where a staircase is: a zone that is not an elevator, offering a destination from the committed floor
  bool stairs_here = false;
  for (size_t i = 0; i < p_.zones.size(); ++i) {
    if (p_.zones[i].kind != "elevator" && (t - zone_last_in_[i]) <= p_.zone_hold_s &&
      !p_.zones[i].destinations(committed_).empty())
    {
      stairs_here = true;
    }
  }
  if (!stairs_here) {zev_since_ = -1.0; return;}
  std::vector<double> now_v, old_v;
  for (const auto & q : zs_) {
    if (q.first > t - 0.6) {now_v.push_back(q.second);}
    else if (q.first >= t - p_.zev_ref_old_s && q.first <= t - p_.zev_ref_new_s) {old_v.push_back(q.second);}
  }
  if (now_v.size() < 3 || old_v.size() < 10) {zev_since_ = -1.0; return;}
  const double D = medianOf(now_v) - medianOf(old_v);
  const int sg = D > 0 ? 1 : -1;
  if (std::abs(D) >= p_.zev_enter_m) {
    if (zev_since_ < 0.0 || sg != zev_sign_) {zev_since_ = t; zev_sign_ = sg;}
    if (t - zev_since_ >= p_.zev_confirm_s) {zev_dir_ = sg;}
  } else {
    zev_since_ = -1.0;
  }
}

double FloorBelief::minSpacing() const
{
  double m = 1e9;
  for (size_t i = 1; i < p_.floor_heights.size(); ++i) {
    m = std::min(m, std::abs(p_.floor_heights[i] - p_.floor_heights[i - 1]));
  }
  return m < 1e8 ? m : 3.5;
}

void FloorBelief::latchKind(double t, int reason)
{
  // The kind of a vertical episode is decided once, when it starts, from the evidence of that moment (zones overlap near
  // a shaft that is next to a staircase: the kind must not flip while the robot passes between them).
  if (!p_.use_zones) {return;}   // ungated baseline: the kind is unknown
  bool has_e = false;
  std::string stairs_kind;
  for (size_t z = 0; z < p_.zones.size(); ++z) {
    if (t - zone_last_in_[z] <= p_.zone_hold_s && !p_.zones[z].destinations(committed_).empty()) {
      if (p_.zones[z].kind == "elevator") {has_e = true;} else if (stairs_kind.empty()) {stairs_kind = p_.zones[z].kind;}
    }
  }
  const bool has_s = !stairs_kind.empty();
  if (!has_e && !has_s) {return;}
  bool elev;
  if (reason == 2) {elev = !has_s;}                                  // localizer z moves: the robot climbs
  else if (reason == 1) {elev = has_e;}                              // |vz| > 0.25 m/s: a cabin
  else if (has_e && has_s) {elev = locSpeed(t) <= p_.walk_speed;}    // walking => stairs, standing => cabin
  else {elev = has_e;}
  kind_ = elev ? "elevator" : stairs_kind;
}

void FloorBelief::updateZones(double t)
{
  in_zone_ = false;
  if (!p_.use_zones) {return;}
  if (t - pos_t_ > p_.position_timeout_s) {return;}
  for (size_t i = 0; i < p_.zones.size(); ++i) {
    if (t - zone_last_in_[i] <= p_.zone_hold_s) {in_zone_ = true;}
  }
}

void FloorBelief::buildTransition(double t, Eigen::MatrixXd & T)
{
  const int n = static_cast<int>(belief_.size());
  const double dt = std::max(0.0, t - t_hmm_);
  T = Eigen::MatrixXd::Identity(n, n);
  for (int i = 0; i < n; ++i) {
    std::set<int> dest;
    double rate = 0.0;
    if (!p_.use_zones) {
      for (int j = 0; j < n; ++j) {if (j != i) {dest.insert(j);}}
      rate = p_.leave_rate_zone;
    } else {
      if (t - pos_t_ <= p_.position_timeout_s) {
        for (size_t z = 0; z < p_.zones.size(); ++z) {
          if (t - zone_last_in_[z] <= p_.zone_hold_s) {
            for (int d : p_.zones[z].destinations(i)) {
              if (d >= 0 && d < n) {dest.insert(d);}
            }
          }
        }
      }
      rate = p_.leave_rate_zone;
      if (dest.empty()) {
        for (int j = 0; j < n; ++j) {if (j != i) {dest.insert(j);}}
        rate = p_.leave_rate_outside;
      }
    }
    const double pl = (rate > 0.0 && !dest.empty()) ? 1.0 - std::exp(-rate * dt) : 0.0;
    T(i, i) = 1.0 - pl;
    for (int j : dest) {T(i, j) = pl / static_cast<double>(dest.size());}
  }
}

void FloorBelief::hmmStep(double t, double dt_p)
{
  const int n = static_cast<int>(belief_.size());
  updateZones(t);
  // Hypothesis-level transition (prediction)
  if (hmm_init_ && t > t_hmm_) {
    Eigen::MatrixXd T;
    buildTransition(t, T);
    belief_ = T.transpose() * belief_;
  }
  t_hmm_ = t;
  hmm_init_ = true;

  // Motion state. Entering "moving" needs EVIDENCE of vertical travel, not a momentary velocity blip:
  //   |vz| > hi, held for enter_confirm_s, AND a height change >= enter_min_rise_m within the last enter_window_s.
  // (Barometer white noise 1 Pa = 0.083 m and slow drift make |vz| > 0.07 m/s common at rest; 0.5 m is ~15 % of a
  // floor spacing and 6 sigma of the per-sample noise.) Shortly after a committed arrival the bar is higher
  // (refractory_rise_m): the filter's velocity is least trustworthy right after the ride's deceleration.
  // Inside an episode (ride in progress) only the velocity test applies.
  const double speed = std::abs(x_(1));
  const bool was_moving = moving_;
  // height change over the last enter_window_s (a sliding window: a step or ramp that is over no longer counts)
  hh_.emplace_back(t, x_(0));
  while (hh_.size() > 1 && hh_[1].first <= t - p_.enter_window_s) {hh_.pop_front();}
  const double rise_w = std::abs(x_(0) - hh_.front().second);
  bool zev_abort = false;
  if (!moving_) {
    const bool refr = (t - last_commit_t_ < p_.refractory_s);
    const double need = refr ? p_.refractory_rise_m : p_.enter_min_rise_m;
    // slow path (stairs-like speeds): a rise of enter_min_rise_m within the window, speed above the threshold
    const bool rose = rise_w >= need;
    const bool strong = speed > p_.moving_speed_hi && (episode_ || rose);
    // fast path (an elevator): speed far above anything drift or noise can produce, shorter rise and confirmation
    const bool fast = speed > p_.fast_speed && rise_w >= (refr ? need : p_.fast_rise_m);
    // a candidate starts on a strong sample and survives momentary dips (steps of a staircase), not a real stop
    auto track = [&](bool ok, bool keep, double * since, double * last) {
      if (ok) {
        *last = t;
        if (*since < 0.0) {*since = t;}
      } else if (*since >= 0.0 && (t - *last > p_.enter_dip_s || !keep)) {
        *since = -1.0;
      }
    };
    track(strong, episode_ || rose, &cand_since_, &last_strong_t_);
    track(fast, refr ? rose : rise_w >= p_.fast_rise_m, &fast_since_, &last_fast_t_);
    // Outside every zone a floor change is impossible: nothing there (a drifting barometer, a bumpy ramp) may start a
    // vertical-motion episode.
    const bool can_enter = !p_.use_zones || in_zone_ || episode_;
    if (t < block_entry_until_ || !can_enter) {cand_since_ = -1.0; fast_since_ = -1.0; zev_dir_ = 0;}
    const bool fast_ok = fast_since_ >= 0.0 && t - fast_since_ >= p_.fast_confirm_s;
    if ((cand_since_ >= 0.0 && (episode_ || t - cand_since_ >= p_.enter_confirm_s)) || fast_ok) {
      moving_ = true; slow_since_ = t; cand_since_ = -1.0; fast_since_ = -1.0;
      entry_reason_ = fast_ok ? 1 : 0;
    } else if (zev_dir_ != 0) {
      // Localizer-z evidence of a staircase climb/descent (drift free), which the barometer must AGREE with: its change over
      // the last enter_window_s in the same direction by at least zev_baro_agree_m. A localizer z that wanders by 0.1 m
      // (seen next to the staircase mouth on flat floor) leaves the barometer flat; a real climb moves it by 0.1-0.3 m
      // while the z evidence builds up, and the drift (0.16 m std over 6 s) rarely cancels that.
      const double baro_dh = x_(0) - hh_.front().second;
      if (zev_dir_ * baro_dh >= p_.zev_baro_agree_m) {
        moving_ = true; slow_since_ = t; cand_since_ = -1.0; fast_since_ = -1.0;
        entry_reason_ = 2;
        zev_mode_ = true;
        zev_hold_until_ = t + p_.zev_hold_s;
        zev_h0_ = x_(0);
        zev_sign_ = zev_dir_;
      }
      zev_dir_ = 0;
    }
  } else {
    zev_dir_ = 0;
    if (speed >= p_.moving_speed_lo) {slow_since_ = t;}
    else if (t - slow_since_ >= p_.moving_release_s && !(zev_mode_ && t < zev_hold_until_)) {moving_ = false;}
    // A cabin that has stopped is recognised from the IMU (a barometric vz is corrupted by the drift rate, which can keep
    // |vz| above the release threshold for tens of seconds).
    if (moving_ && episode_ && kind_ == "elevator" && imu_stopped_) {
      moving_ = false;
      block_entry_until_ = t + 3.0;   // the baro-only |vz| of the drift must not restart the episode while it settles
    }
    // An episode started by localizer z evidence is confirmed by a barometric rise in that direction, else aborted.
    if (moving_ && zev_mode_ && t >= zev_hold_until_) {
      zev_mode_ = false;
      if (zev_sign_ * (x_(0) - zev_h0_) < p_.zev_min_rise_m) {moving_ = false; zev_abort = true;}
    }
  }
  if (!moving_) {zev_mode_ = false;}
  if (was_moving && !moving_) {settled_since_ = t;}
  if (zev_abort) {
    episode_ = false;
    kind_.clear();
    settled_since_ = t - 10.0;
    block_entry_until_ = std::max(block_entry_until_, t + 5.0);
  }
  // At-rest reference height: only adopted after the robot has been calm for a while (a staircase's steps must not
  // drag it along), and re-set at a committed arrival.
  if (!moving_ && !episode_) {
    if (speed >= p_.moving_speed_lo) {calm_since_ = -1.0;}
    else {
      if (calm_since_ < 0.0) {calm_since_ = t;}
      if (t - calm_since_ >= p_.moving_release_s) {h_rest_ = x_(0);}
    }
  } else {calm_since_ = -1.0;}
  if (moving_ && !was_moving) {latchKind(t, entry_reason_);}
  if (moving_ && !was_moving && !episode_) {
    episode_ = true;
    dep_offset_ = std::clamp(h_rest_ - p_.floor_heights[committed_], -p_.departure_max_offset, p_.departure_max_offset);
  }
  if (!moving_ && episode_ && (t - settled_since_) > 3.0) {episode_ = false;}
  if (moving_) {peak_speed_ = std::max(peak_speed_, speed);}
  if (moving_ || episode_) {last_vmotion_t_ = t;}

  // Emission (suspended while moving: height between floors says nothing about the floor at rest). "Moving" slower than
  // arrive_speed counts as arriving (elevator only) (the cabin/robot is decelerating into the floor): the evidence is used then.
  const double h = heightEff();
  // Only for an elevator: a person walking up stairs keeps moving at 0.1-0.3 m/s, slow is not arrived there.
  const bool arriving = moving_ && speed < p_.arrive_speed && kind_ == "elevator";
  if (!moving_ || arriving) {
    const double se = std::sqrt(p_.emission_sigma * p_.emission_sigma + std::max(P_(0, 0), 0.0));
    for (int f = 0; f < n; ++f) {
      const double d = (h - p_.floor_heights[f]) / se;
      const double g = std::exp(-0.5 * d * d) / (se * std::sqrt(2.0 * kPi));
      const double L = (1.0 - p_.outlier_weight) * g + p_.outlier_weight / p_.outlier_span;
      belief_(f) *= std::pow(L, p_.evidence_scale);
    }
  }
  const double s = belief_.sum();
  if (s > 0.0) {belief_ /= s;} else {belief_ = Eigen::VectorXd::Constant(n, 1.0 / n);}

  // Kind latch: decided when the episode starts (latchKind); a far-from-the-floor state without a start event gets
  // the zone-based kind once.
  const bool transitioning = isTransitioning();
  if (transitioning && p_.use_zones && in_zone_ && (kind_.empty() || kind_ == "unknown")) {latchKind(t, 0);}

  // Commit the floor only when settled near a floor height. A ride that is still creeping (|vz| < arrive_speed: the
  // overshoot/leveling of a cabin, a sensor settling) may commit when it is within the tighter arrive_band.
  {
    int best = 0;
    belief_.maxCoeff(&best);
    // A cabin that has stopped commits to the nearest floor by the RELATIVE height change since departure (heightEff),
    // within a margin derived from the floor spacing: the pre-departure drift is already removed, the drift during
    // the ride (std 0.5*sqrt(2*dt/120) m) is far smaller than the spacing.
    const double band = moving_ ? p_.arrive_band :
      (kind_ == "elevator" ? std::max(p_.transition_band, p_.elevator_commit_frac * minSpacing()) : p_.transition_band);
    if ((!moving_ || arriving) && best != committed_ && belief_(best) > p_.switch_conf &&
      std::abs(h - p_.floor_heights[best]) <= band)
    {
      FloorEvent e;
      e.t = t;
      e.from = committed_;
      e.to = best;
      e.kind = kind_.empty() ? "unknown" : kind_;
      events_.push_back(e);
      committed_ = best;
      if (episode_) {
        baro_bias_ += dep_offset_;  // carry the pre-departure drift into the bias estimate
        x_(0) -= dep_offset_;
        episode_ = false;
      }
      if (moving_) {   // arrived while still creeping: the ride is over, do not re-trigger on its tail
        moving_ = false;
        settled_since_ = t;
      }
      h_rest_ = x_(0);
      calm_since_ = -1.0;
      cand_since_ = -1.0;
      fast_since_ = -1.0;
      hh_.clear();
      kind_.clear();
      peak_speed_ = 0.0;
      last_commit_t_ = t;
    }
  }
  if (!transitioning && (t - settled_since_) > 3.0) {kind_.clear();}

  // Barometer-bias anchoring. Outside every zone (position known) a floor change is impossible, so any deviation is bias:
  // anchored with no magnitude cap and without the |vz| test (the drift rate itself exceeds anchor_speed half the time).
  if (p_.anchor_enabled && !moving_ && dt_p > 0.0 && belief_(committed_) >= p_.anchor_conf &&
    (t - settled_since_) >= p_.anchor_dwell_s)
  {
    const double err = h - p_.floor_heights[committed_];
    const bool pos_known = (t - pos_t_) <= p_.position_timeout_s;
    const bool outside = p_.anchor_free_outside_zones && p_.use_zones && pos_known && !in_zone_;
    if (outside) {
      if (!episode_) {baro_bias_ += std::min(1.0, dt_p / p_.anchor_tau_s) * err;}
    } else if (speed < p_.anchor_speed && std::abs(err) < p_.anchor_max_err) {
      baro_bias_ += std::min(1.0, dt_p / p_.anchor_tau_s) * err;
    }
  }
}

bool FloorBelief::isTransitioning() const
{
  // A ride is in progress while moving vertically, during the episode that followed (until the new floor is committed
  // or the robot has been still for 3 s), or while far from the committed floor's height (stopped mid-flight).
  // "Far" is only a ride when it follows vertical motion (last_vmotion_t_) inside a zone: a height that merely drifted
  // away from the floor (outside zones a floor change is impossible; inside, without any vertical motion) is bias,
  // not a transition, however large.
  const bool far = std::abs(heightEff() - p_.floor_heights[committed_]) > p_.transition_far_band;
  const bool far_latch = far && (t_hmm_ - last_vmotion_t_) < p_.far_latch_s && (in_zone_ || !p_.use_zones);
  return moving_ || episode_ || far_latch;
}

const FloorBeliefOutput & FloorBelief::onPressure(double t, double pressure_pa)
{
  if (!ref_.update(t, pressure_pa)) {
    fillOutput(t);
    return out_;
  }
  if (!floor_known_) {
    // cold start: the initial floor is the one whose mapping-time reference pressure is nearest to the measured mean
    const int f = floorFromPressure(p_.floor_ref_pressure_pa, ref_.pRef(), &cold_margin_pa_);
    p_.initial_floor = f;
    committed_ = f;
    belief_.setZero();
    belief_(f) = 1.0;
    x_ << p_.floor_heights[f], 0.0, 0.0;
    floor_known_ = true;
  }
  double dt_p = 0.0;
  if (!kf_init_) {
    kf_init_ = true;
    t_kf_ = t;
    t_hmm_ = t;
    settled_since_ = t - p_.anchor_dwell_s;  // robot is assumed at rest at start
    x_ << p_.floor_heights[p_.initial_floor], 0.0, 0.0;
    h_rest_ = x_(0);
  } else {
    dt_p = std::max(0.0, t - t_hmm_);
    const bool imu_ok = (t - last_imu_t_) <= p_.imu_timeout_s;
    if (imu_ok) {predict(t, last_a_, p_.accel_sigma);}
    else {predict(t, x_(2), p_.no_imu_accel_sigma);}
    const double sh = p_.baro_sigma_pa / p_.pa_per_m;
    const double z = p_.floor_heights[p_.initial_floor] + ref_.height(pressure_pa) - baro_bias_;
    updateHeight(z, sh * sh);
  }
  hmmStep(t, dt_p);
  fillOutput(t);
  return out_;
}

void FloorBelief::fillOutput(double t)
{
  const int n = static_cast<int>(belief_.size());
  out_.t = t;
  out_.ready = ref_.ready();
  out_.floor = floor_known_ ? committed_ : -1;
  out_.probabilities.assign(belief_.data(), belief_.data() + n);
  double H = 0.0, mx = 0.0;
  for (int i = 0; i < n; ++i) {
    const double q = belief_(i);
    if (q > 1e-300) {H -= q * std::log(q);}
    mx = std::max(mx, q);
  }
  out_.confidence = mx;
  out_.entropy = H;
  out_.height = x_(0);
  out_.vertical_velocity = x_(1);
  out_.in_zone = in_zone_;
  out_.moving = moving_;
  out_.baro_bias = baro_bias_;
  const bool transitioning = isTransitioning();
  out_.state = transitioning ? "transitioning" : "on_floor";
  out_.kind = transitioning ? (kind_.empty() ? "unknown" : kind_) : "none";
}

std::vector<FloorEvent> FloorBelief::takeEvents()
{
  auto e = std::move(events_);
  events_.clear();
  return e;
}

}  // namespace storeyloc
