// Перенос sgp4.jl: константы _SGP4_*, _sgp4Drift, sgp4init!, _sgp4States!,
// sgp4_propagate, step!/step. Элементы — км и рад/мин, выходные состояние и
// скорость — м и м/с (множитель 1000 в _sgp4States!).
#include "scenario/propagators/sgp4.h"

#include <cmath>

#include "scenario/propagators/kepler.h"

namespace scenario {
namespace {

// sgp4.jl
constexpr double kSgp4Mu = 398600.4418;
constexpr double kSgp4Re = 6378.137;
constexpr double kSgp4J2 = 5.2747992e-4;

double Mod2Pi(double value) {
  const double result = std::fmod(value, 2 * M_PI);
  return result < 0 ? result + 2 * M_PI : result;
}

}  // namespace

SGP4::SGP4(const Options& options) {
  // SGP4(; kwargs...): MeanMotion в рад/мин; если не задан — из SemiMajorAxis (км).
  satellite_number_ = options.satellite_number;
  epoch_ = options.epoch;
  eccentricity_ = options.eccentricity;
  inclination_ = options.inclination;
  raan_ = options.raan;
  argument_of_periapsis_ = options.argument_of_periapsis;
  mean_anomaly_ = options.mean_anomaly;
  bstar_ = options.bstar;
  time_ = options.epoch;

  mean_motion_ = options.mean_motion > 0.0
                     ? options.mean_motion
                     : std::sqrt(kSgp4Mu / (options.semi_major_axis *
                                            options.semi_major_axis *
                                            options.semi_major_axis)) *
                           60.0;
}

SGP4::SGP4(const TleFields& tle) {
  // propagators.jl: _tle_propagator_fields (MeanMotion уже rad/min,
  // углы уже радианы) -> SGP4(; ...)
  satellite_number_ = tle.satellite_number;
  epoch_ = tle.epoch;
  mean_motion_ = tle.mean_motion;
  eccentricity_ = tle.eccentricity;
  inclination_ = tle.inclination;
  raan_ = tle.raan;
  argument_of_periapsis_ = tle.argument_of_periapsis;
  mean_anomaly_ = tle.mean_anomaly;
  bstar_ = tle.bstar;
  time_ = tle.epoch;
}

double SGP4::SemiMajorAxisKm() const {
  // sgp4_semimajor_axis_km
  const double n = MeanMotionRadS();
  return std::cbrt(kSgp4Mu / (n * n));
}

namespace {

// _sgp4Drift: возвращает dRAAN, dArgp
std::pair<double, double> Sgp4Drift(const SGP4& sat) {
  const double e = sat.eccentricity();
  const double a = sat.SemiMajorAxisKm();
  const double n = sat.MeanMotionRadS();
  const double re_over_a2 = (kSgp4Re / a) * (kSgp4Re / a);
  const double f = re_over_a2 * kSgp4J2 / (1.0 - e * e) / (1.0 - e * e);

  const double si = std::sin(sat.inclination());
  const double ci = std::cos(sat.inclination());

  return std::make_pair(-1.5 * n * f * ci, 0.75 * n * f * (4.0 - 5.0 * si * si));
}

}  // namespace

void SGP4::Propagate(const DateTime& time) {
  // sgp4_propagate: !sat._init && sgp4init!(sat), затем _sgp4States!
  const double dt = static_cast<double>(time - epoch_) / 1000.0;
  const double n = MeanMotionRadS();
  const double a = SemiMajorAxisKm();
  const double e = eccentricity_;
  const double e2 = e * e;

  const std::pair<double, double> drift = Sgp4Drift(*this);
  const double om_node = raan_ + drift.first * dt;
  const double omega = argument_of_periapsis_ + drift.second * dt;
  const double inclination = inclination_;

  const double mean_anomaly = Mod2Pi(mean_anomaly_ + n * dt);
  const double eccentric_anomaly = SolveKeplerEquation(mean_anomaly, e);

  const double s_e = std::sin(eccentric_anomaly);
  const double c_e = std::cos(eccentric_anomaly);

  const double nu = std::atan2(std::sqrt(1.0 - e2) * s_e, c_e - e);
  const double r = a * (1.0 - e * c_e);

  const double p = a * (1.0 - e2);
  const double h = std::sqrt(kSgp4Mu * p);
  const double mu_over_h = kSgp4Mu / h;

  const double s_nu = std::sin(nu);
  const double c_nu = std::cos(nu);
  const double px = r * c_nu;
  const double py = r * s_nu;
  const double vx = -mu_over_h * s_nu;
  const double vy = mu_over_h * (e + c_nu);

  const double s_o = std::sin(om_node);
  const double c_o = std::cos(om_node);
  const double s_om = std::sin(omega);
  const double c_om = std::cos(omega);
  const double s_i = std::sin(inclination);
  const double c_i = std::cos(inclination);

  const double r11 = c_o * c_om - s_o * s_om * c_i;
  const double r12 = -c_o * s_om - s_o * c_om * c_i;
  const double r21 = s_o * c_om + c_o * s_om * c_i;
  const double r22 = -s_o * s_om + c_o * c_om * c_i;
  const double r31 = s_om * s_i;
  const double r32 = c_om * s_i;

  position_ = Vec3{(r11 * px + r12 * py) * 1000.0, (r21 * px + r22 * py) * 1000.0,
                   (r31 * px + r32 * py) * 1000.0};
  velocity_ = Vec3{(r11 * vx + r12 * vy) * 1000.0, (r21 * vx + r22 * vy) * 1000.0,
                   (r31 * vx + r32 * vy) * 1000.0};
  time_ = time;
  init_ = true;
}

void SGP4::Step(const std::vector<DateTime>& times, Matrix* position_history,
                Matrix* velocity_history) {
  // step!(sat, times::AbstractVector{DateTime})
  for (std::size_t i = 0; i < times.size(); ++i) {
    Propagate(times[i]);
    position_history->SetColumn(i, position_);
    velocity_history->SetColumn(i, velocity_);
  }
}

}  // namespace scenario
