#pragma once

namespace storeyloc
{

/// Barometric height relative to a reference pressure.
///
/// Linear model h = (P_ref - P) / (rho * g). Over the 10.5 m of a 3-floor building the
/// hypsometric formula differs from the linear one by ~0.06 % (6 mm at 10 m), far below the
/// sensor noise, so the linear form is used. `pa_per_m` = rho*g (sea level, 15 C: 12.01 Pa/m;
/// measured in the simulator recordings: 12.006 Pa/m).
class BaroReference
{
public:
  explicit BaroReference(double pa_per_m = 12.0, double init_window_s = 1.0, double start_s = 0.0)
  : pa_per_m_(pa_per_m), window_(init_window_s), start_(start_s) {}

  /// Feed a pressure sample; the reference is the mean of the first `init_window_s` seconds from
  /// `start_s` on (the robot must be at rest, on its start floor, at its normal sensor height).
  /// Returns true once the reference is established.
  bool update(double t, double pressure_pa)
  {
    if (ready_ || t < start_) {return ready_;}
    if (n_ == 0) {t0_ = t;}
    sum_ += pressure_pa;
    ++n_;
    if (t - t0_ >= window_) {
      p_ref_ = sum_ / n_;
      ready_ = true;
    }
    return ready_;
  }
  bool ready() const {return ready_;}
  double pRef() const {return ready_ ? p_ref_ : (n_ ? sum_ / n_ : 0.0);}
  /// Height relative to the reference (metres, up positive).
  double height(double pressure_pa) const {return (pRef() - pressure_pa) / pa_per_m_;}

private:
  double pa_per_m_;
  double window_;
  double start_;
  double sum_{0.0};
  double p_ref_{0.0};
  double t0_{0.0};
  long n_{0};
  bool ready_{false};
};

}  // namespace storeyloc
