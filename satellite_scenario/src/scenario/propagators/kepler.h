// Перенос src/core/propagators/tbk.jl (TwoBodyKeplerian) и решателя
// уравнения Кеплера.
//
// Единицы: Length = м, время = с (Julia: StandardGravitationalParameter
// _MU_EARTH = 3.986005e14 м^3/с^2).
#ifndef SCENARIO_PROPAGATORS_KEPLER_H_
#define SCENARIO_PROPAGATORS_KEPLER_H_

#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/linalg.h"
#include "scenario/core/time.h"

namespace scenario {

// tbk.jl: solveKeplerEquation(M, e; tol=1e-12, max_iter=20), метод Ньютона,
// E0 = e < 0.8 ? M : pi.
double SolveKeplerEquation(double mean_anomaly, double eccentricity,
                           double tol = 1e-12, int max_iter = 20);

// tbk.jl: mutable struct TwoBodyKeplerian <: AerospaceObject.
// Публичный конструктор повторяет именованные аргументы Julia; производные
// поля (Period, MeanMotion, InitialPosition, ...) вычисляются в конструкторе,
// как в исходнике.
class TwoBodyKeplerian {
 public:
  struct Options {
    double semi_major_axis = 0.0;
    double eccentricity = 0.0;
    double inclination = 0.0;
    double right_ascension_of_ascending_node = 0.0;
    double argument_of_periapsis = 0.0;
    double true_anomaly_at_initial_time = 0.0;
    double standard_gravitational_parameter = kMuEarth;
    DateTime initial_time;
  };

  TwoBodyKeplerian() = default;
  explicit TwoBodyKeplerian(const Options& options);

  // tbk.jl: propagate(..., time) — состояние в инерциальной frame.
  void Propagate(const DateTime& time);
  // propagate(..., times): истории 3 x n.
  void Propagate(const std::vector<DateTime>& times, Matrix* position_history,
                 Matrix* velocity_history) const;

  // tbk.jl: step(propagator, timeHistory)
  void Step(const std::vector<DateTime>& times, Matrix* position_history,
            Matrix* velocity_history) const;

  double semi_major_axis() const { return semi_major_axis_; }
  double eccentricity() const { return eccentricity_; }
  double inclination() const { return inclination_; }
  double raan() const { return raan_; }
  double argument_of_periapsis() const { return argument_of_periapsis_; }
  double true_anomaly_at_initial_time() const { return true_anomaly_at_initial_time_; }
  double standard_gravitational_parameter() const { return mu_; }
  double periapsis() const { return periapsis_; }
  double apoapsis() const { return apoapsis_; }
  double period() const { return period_; }
  double mean_motion() const { return mean_motion_; }
  double semi_latus_rectum() const { return semi_latus_rectum_; }
  double specific_angular_momentum() const { return specific_angular_momentum_; }
  const DateTime& initial_time() const { return initial_time_; }
  const DateTime& periapsis_time_before_initial_time() const {
    return periapsis_time_before_initial_time_;
  }
  const Vec3& initial_position() const { return initial_position_; }
  const Vec3& initial_velocity() const { return initial_velocity_; }
  const Vec3& position() const { return position_; }
  const Vec3& velocity() const { return velocity_; }
  const DateTime& time() const { return time_; }
  double true_anomaly() const { return true_anomaly_; }

 private:
  double semi_major_axis_ = 0.0;
  double eccentricity_ = 0.0;
  double inclination_ = 0.0;
  double raan_ = 0.0;
  double argument_of_periapsis_ = 0.0;
  double true_anomaly_at_initial_time_ = 0.0;
  double mu_ = kMuEarth;
  double periapsis_ = 0.0;
  double apoapsis_ = 0.0;
  double period_ = 0.0;
  double mean_motion_ = 0.0;
  DateTime periapsis_time_before_initial_time_;
  double semi_latus_rectum_ = 0.0;
  double specific_angular_momentum_ = 0.0;
  Vec3 initial_position_;
  Vec3 initial_velocity_;
  DateTime initial_time_;
  Vec3 position_;
  Vec3 velocity_;
  DateTime time_;
  double true_anomaly_ = 0.0;
};

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_KEPLER_H_
