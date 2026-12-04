// Перенос sdp4.jl: константы _SDP4_*, _sdp4Drift (с long-period членом),
// _sdp4States!, sdp4_propagate, step!/step. Структура совпадает с SGP4
// (longPeriod возвращается drift-функцией, как в исходнике).
#include "scenario/propagators/sgp4.h"

#include <cmath>
#include <tuple>

#include "scenario/propagators/kepler.h"

namespace scenario {
namespace {

constexpr double kSdp4Mu = 398600.4418;
constexpr double kSdp4Re = 6378.137;
constexpr double kSdp4J2 = 5.2747992e-4;

double Sdp4Mod2Pi(double value) {
  const double result = std::fmod(value, 2 * M_PI);
  return result < 0 ? result + 2 * M_PI : result;
}

std::tuple<double, double, double> Sdp4Drift(const SDP4& sat) {
  const double e = sat.eccentricity();
  const double a = sat.SemiMajorAxisKm();
  const double n = sat.MeanMotionRadS();
  const double re_over_a2 = (kSdp4Re / a) * (kSdp4Re / a);
  const double f = re_over_a2 * kSdp4J2 / (1.0 - e * e) / (1.0 - e * e);
  const double d_raan = -1.5 * n * f * std::cos(sat.inclination());
  const double d_argp = 0.75 * n * f * (4.0 - 5.0 * std::sin(sat.inclination()) *
                                                      std::sin(sat.inclination()));
  const double long_period = (2.0 / 3.0) * f;
  return std::make_tuple(d_raan, d_argp, long_period);
}

}  // namespace

SDP4::SDP4(const Options& options) {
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
                     : std::sqrt(kSdp4Mu / (options.semi_major_axis *
                                            options.semi_major_axis *
                                            options.semi_major_axis)) *
                           60.0;
}

SDP4::SDP4(const TleFields& tle) {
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

double SDP4::SemiMajorAxisKm() const {
  const double n = MeanMotionRadS();
  return std::cbrt(kSdp4Mu / (n * n));
}

void SDP4::Propagate(const DateTime& time) {
  const double dt = static_cast<double>(time - epoch_) / 1000.0;
  const double n = MeanMotionRadS();
  const double a = SemiMajorAxisKm();
  const double e = eccentricity_;

  const std::tuple<double, double, double> drift = Sdp4Drift(*this);
  const double d_raan = std::get<0>(drift);
  const double d_argp = std::get<1>(drift);
  const double om_node = raan_ + d_raan * dt;
  const double omega = argument_of_periapsis_ + d_argp * dt;
  const double inclination = inclination_;

  const double mean_anomaly = Sdp4Mod2Pi(mean_anomaly_ + n * dt);
  const double eccentric_anomaly = SolveKeplerEquation(mean_anomaly, e);
  const double s_e = std::sin(eccentric_anomaly);
  const double c_e = std::cos(eccentric_anomaly);
  const double nu = std::atan2(std::sqrt(1.0 - e * e) * s_e, c_e - e);
  const double r = a * (1.0 - e * c_e);

  const double p = a * (1.0 - e * e);
  const double h = std::sqrt(kSdp4Mu * p);
  const double mu_over_h = kSdp4Mu / h;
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

void SDP4::Step(const std::vector<DateTime>& times, Matrix* position_history,
                Matrix* velocity_history) {
  for (std::size_t i = 0; i < times.size(); ++i) {
    Propagate(times[i]);
    position_history->SetColumn(i, position_);
    velocity_history->SetColumn(i, velocity_);
  }
}

}  // namespace scenario
