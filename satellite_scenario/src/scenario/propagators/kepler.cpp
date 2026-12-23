// Перенос tbk.jl: solveKeplerEquation, TwoBodyKeplerian, propagate.
#include "scenario/propagators/kepler.h"

#include <cmath>

#include "scenario/core/linalg.h"

namespace scenario {
namespace {

constexpr double kPi = M_PI;

}  // namespace

double SolveKeplerEquation(double mean_anomaly, double eccentricity, double tol,
                           int max_iter) {
  double eccentric_anomaly = eccentricity < 0.8 ? mean_anomaly : kPi;

  for (int iteration = 0; iteration < max_iter; ++iteration) {
    const double f = eccentric_anomaly - eccentricity * std::sin(eccentric_anomaly) -
                     mean_anomaly;
    const double f_prime = 1.0 - eccentricity * std::cos(eccentric_anomaly);
    const double delta = f / f_prime;
    eccentric_anomaly -= delta;
    if (std::abs(delta) < tol) {
      break;
    }
  }
  return eccentric_anomaly;
}

TwoBodyKeplerian::TwoBodyKeplerian(const Options& options) {
  // Конструктор TwoBodyKeplerian(; kwargs) из tbk.jl.
  const double a = options.semi_major_axis;
  const double e = options.eccentricity;
  semi_major_axis_ = a;
  eccentricity_ = e;
  inclination_ = options.inclination;
  raan_ = options.right_ascension_of_ascending_node;
  argument_of_periapsis_ = options.argument_of_periapsis;
  true_anomaly_at_initial_time_ = options.true_anomaly_at_initial_time;
  mu_ = options.standard_gravitational_parameter;
  initial_time_ = options.initial_time;

  semi_latus_rectum_ = a * (1 - e * e);
  specific_angular_momentum_ = std::sqrt(mu_ * semi_latus_rectum_);
  mean_motion_ = std::sqrt(mu_ / (a * a * a));

  const double eccentric_anomaly_at_initial_time = 2.0 *
      std::atan(std::sqrt((1 - e) / (1 + e)) *
                std::tan(true_anomaly_at_initial_time_ / 2));
  const double periapsis_time_to_initial_time =
      (eccentric_anomaly_at_initial_time -
       e * std::sin(eccentric_anomaly_at_initial_time)) /
      mean_motion_;
  // Julia: InitialTime - Second(round(Int, periapsisTimeToInitialTime)) —
  // округление до целых секунд.
  periapsis_time_before_initial_time_ = initial_time_ -
      Seconds(static_cast<std::int64_t>(std::llround(periapsis_time_to_initial_time)));

  periapsis_ = a * (1 - e);
  apoapsis_ = a * (1 + e);
  period_ = 2 * kPi * std::sqrt(a * a * a / mu_);

  // propagate(...) для InitialTime — начальные позиция/скорость.
  Propagate(initial_time_);
  initial_position_ = position_;
  initial_velocity_ = velocity_;
}

void TwoBodyKeplerian::Propagate(const DateTime& time) {
  // propagate(e, meanMotion, periapsisTimeBeforeInitialTime, period,
  //           semiLatusRectum, specificAngularMomentum, raan, inclination,
  //           argOfPeriapsis, time::DateTime)
  const double seconds_from_initial_time =
      static_cast<double>(time - periapsis_time_before_initial_time_) / 1000.0;
  double time_from_periapsis = std::fmod(seconds_from_initial_time, period_);
  if (time_from_periapsis < 0) {
    time_from_periapsis += period_;
  }

  const double mean_anomaly = mean_motion_ * time_from_periapsis;
  const double eccentric_anomaly = SolveKeplerEquation(mean_anomaly, eccentricity_);

  const double true_anomaly = 2.0 * std::atan(
      std::sqrt((1 + eccentricity_) / (1 - eccentricity_)) *
      std::tan(eccentric_anomaly / 2));
  true_anomaly_ = true_anomaly;

  const double radial_distance =
      semi_latus_rectum_ / (1 + eccentricity_ * std::cos(true_anomaly));
  const double radial_velocity =
      (eccentricity_ * specific_angular_momentum_ / semi_latus_rectum_) *
      std::sin(true_anomaly);
  const double tangential_velocity = specific_angular_momentum_ / radial_distance;

  const double theta = argument_of_periapsis_ + true_anomaly;

  const double sin_raan = std::sin(raan_);
  const double cos_raan = std::cos(raan_);
  const double sin_theta = std::sin(theta);
  const double cos_theta = std::cos(theta);
  const double sin_incl = std::sin(inclination_);
  const double cos_incl = std::cos(inclination_);

  const double r_cap_x = cos_raan * cos_theta - sin_raan * cos_incl * sin_theta;
  const double r_cap_y = sin_raan * cos_theta + cos_raan * cos_incl * sin_theta;
  const double r_cap_z = sin_incl * sin_theta;

  const double theta_cap_x = -cos_raan * sin_theta - sin_raan * cos_incl * cos_theta;
  const double theta_cap_y = -sin_raan * sin_theta + cos_raan * cos_incl * cos_theta;
  const double theta_cap_z = sin_incl * cos_theta;

  position_ = Vec3{radial_distance * r_cap_x, radial_distance * r_cap_y,
                   radial_distance * r_cap_z};
  velocity_ = Vec3{radial_velocity * r_cap_x + tangential_velocity * theta_cap_x,
                   radial_velocity * r_cap_y + tangential_velocity * theta_cap_y,
                   radial_velocity * r_cap_z + tangential_velocity * theta_cap_z};
  time_ = time;
}

void TwoBodyKeplerian::Propagate(const std::vector<DateTime>& times,
                                 Matrix* position_history,
                                 Matrix* velocity_history) const {
  // propagate(..., times::AbstractVector{DateTime}) — цикл по образцу
  // исходника с вынесенными sincos(raan), sincos(inclination).
  const std::size_t n = times.size();
  position_history->Resize(3, n);
  velocity_history->Resize(3, n);

  const double sin_raan = std::sin(raan_);
  const double cos_raan = std::cos(raan_);
  const double sin_incl = std::sin(inclination_);
  const double cos_incl = std::cos(inclination_);
  const double e_over_p = eccentricity_ * specific_angular_momentum_ / semi_latus_rectum_;

  for (std::size_t i = 0; i < n; ++i) {
    const double seconds_from_initial_time =
        static_cast<double>(times[i] - periapsis_time_before_initial_time_) / 1000.0;
    double time_from_periapsis = std::fmod(seconds_from_initial_time, period_);
    if (time_from_periapsis < 0) {
      time_from_periapsis += period_;
    }

    const double mean_anomaly = mean_motion_ * time_from_periapsis;
    const double eccentric_anomaly = SolveKeplerEquation(mean_anomaly, eccentricity_);
    const double nu = 2.0 * std::atan(
        std::sqrt((1 + eccentricity_) / (1 - eccentricity_)) *
        std::tan(eccentric_anomaly / 2));

    const double sin_nu = std::sin(nu);
    const double cos_nu = std::cos(nu);
    const double radial_distance = semi_latus_rectum_ / (1 + eccentricity_ * cos_nu);
    const double radial_velocity = e_over_p * sin_nu;
    const double tangential_velocity = specific_angular_momentum_ / radial_distance;

    const double theta = argument_of_periapsis_ + nu;
    const double sin_theta = std::sin(theta);
    const double cos_theta = std::cos(theta);

    const double r_cap_x = cos_raan * cos_theta - sin_raan * cos_incl * sin_theta;
    const double r_cap_y = sin_raan * cos_theta + cos_raan * cos_incl * sin_theta;
    const double r_cap_z = sin_incl * sin_theta;

    const double theta_cap_x = -cos_raan * sin_theta - sin_raan * cos_incl * cos_theta;
    const double theta_cap_y = -sin_raan * sin_theta + cos_raan * cos_incl * cos_theta;
    const double theta_cap_z = sin_incl * cos_theta;

    position_history->at(0, i) = radial_distance * r_cap_x;
    position_history->at(1, i) = radial_distance * r_cap_y;
    position_history->at(2, i) = radial_distance * r_cap_z;
    velocity_history->at(0, i) = radial_velocity * r_cap_x +
                                 tangential_velocity * theta_cap_x;
    velocity_history->at(1, i) = radial_velocity * r_cap_y +
                                 tangential_velocity * theta_cap_y;
    velocity_history->at(2, i) = radial_velocity * r_cap_z +
                                 tangential_velocity * theta_cap_z;
  }
}

void TwoBodyKeplerian::Step(const std::vector<DateTime>& times, Matrix* position_history,
                            Matrix* velocity_history) const {
  Propagate(times, position_history, velocity_history);
}

}  // namespace scenario
