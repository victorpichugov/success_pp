// Перенос src/core/propagators/sgp4.jl и sdp4.jl.
//
// В исходнике SGP4/SDP4 — упрощённая модель с дрейфом RAAN/аргумента
// перигея от J2 (без членов J3 и без глубокосекущих резонансов); формулы
// перенесены дословно, включая единицы: элементы в км, выходные состояние —
// м и м/с (умножение на 1000 в конце _sgp4States!).
#ifndef SCENARIO_PROPAGATORS_SGP4_H_
#define SCENARIO_PROPAGATORS_SGP4_H_

#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/core/time.h"

namespace scenario {

// Элементы TLE, из которых строятся SGP4/SDP4
// (propagators.jl: _tle_propagator_fields).
struct TleFields {
  std::int64_t satellite_number = 0;
  DateTime epoch;
  double mean_motion = 0.0;  // rad/min
  double eccentricity = 0.0;
  double inclination = 0.0;  // rad
  double raan = 0.0;         // rad
  double argument_of_periapsis = 0.0;  // rad
  double mean_anomaly = 0.0;           // rad
  double bstar = 0.0;
};

class SGP4 {
 public:
  struct Options {
    std::int64_t satellite_number = 0;
    DateTime epoch = DateTime(2020, 9, 4);
    double semi_major_axis = 6378.137 + 700.0;  // км
    double eccentricity = 0.001;
    double inclination = 53.0 * M_PI / 180.0;
    double raan = 0.0;
    double argument_of_periapsis = 0.0;
    double mean_anomaly = 0.0;
    double bstar = 0.0;
    double mean_motion = 0.0;  // rad/min; 0 -> вычисляется из semi_major_axis
  };

  SGP4() = default;
  explicit SGP4(const Options& options);
  explicit SGP4(const TleFields& tle);

  // sgp4_propagate(sat, t): обновляет Position/Velocity/Time.
  void Propagate(const DateTime& time);
  // step(sat, times): истории 3 x n (м, м/с).
  void Step(const std::vector<DateTime>& times, Matrix* position_history,
            Matrix* velocity_history);

  double MeanMotionRadS() const { return mean_motion_ / 60.0; }
  double SemiMajorAxisKm() const;

  std::int64_t satellite_number() const { return satellite_number_; }
  const DateTime& epoch() const { return epoch_; }
  double mean_motion() const { return mean_motion_; }
  double eccentricity() const { return eccentricity_; }
  double inclination() const { return inclination_; }
  double raan() const { return raan_; }
  double argument_of_periapsis() const { return argument_of_periapsis_; }
  double mean_anomaly() const { return mean_anomaly_; }
  double bstar() const { return bstar_; }
  const Vec3& position() const { return position_; }
  const Vec3& velocity() const { return velocity_; }
  const DateTime& time() const { return time_; }

 private:
  std::int64_t satellite_number_ = 0;
  DateTime epoch_;
  double mean_motion_ = 0.0;
  double eccentricity_ = 0.0;
  double inclination_ = 0.0;
  double raan_ = 0.0;
  double argument_of_periapsis_ = 0.0;
  double mean_anomaly_ = 0.0;
  double bstar_ = 0.0;
  Vec3 position_;
  Vec3 velocity_;
  DateTime time_;
  bool init_ = false;
};

// SDP4: та же структура, константы _SDP4_* и дополнительный long-period член
// (sdp4.jl: _sdp4Drift возвращает dRAAN, dArgP, longPeriod).
class SDP4 {
 public:
  struct Options {
    std::int64_t satellite_number = 0;
    DateTime epoch = DateTime(2020, 9, 4);
    double semi_major_axis = 6378.137 + 35786.0;  // км
    double eccentricity = 0.0001;
    double inclination = 0.01 * M_PI / 180.0;
    double raan = 0.0;
    double argument_of_periapsis = 0.0;
    double mean_anomaly = 0.0;
    double bstar = 0.0;
    double mean_motion = 0.0;
  };

  SDP4() = default;
  explicit SDP4(const Options& options);
  explicit SDP4(const TleFields& tle);

  void Propagate(const DateTime& time);
  void Step(const std::vector<DateTime>& times, Matrix* position_history,
            Matrix* velocity_history);

  double MeanMotionRadS() const { return mean_motion_ / 60.0; }
  double SemiMajorAxisKm() const;

  std::int64_t satellite_number() const { return satellite_number_; }
  const DateTime& epoch() const { return epoch_; }
  double mean_motion() const { return mean_motion_; }
  double eccentricity() const { return eccentricity_; }
  double inclination() const { return inclination_; }
  double raan() const { return raan_; }
  double argument_of_periapsis() const { return argument_of_periapsis_; }
  double mean_anomaly() const { return mean_anomaly_; }
  double bstar() const { return bstar_; }
  const Vec3& position() const { return position_; }
  const Vec3& velocity() const { return velocity_; }
  const DateTime& time() const { return time_; }

 private:
  std::int64_t satellite_number_ = 0;
  DateTime epoch_;
  double mean_motion_ = 0.0;
  double eccentricity_ = 0.0;
  double inclination_ = 0.0;
  double raan_ = 0.0;
  double argument_of_periapsis_ = 0.0;
  double mean_anomaly_ = 0.0;
  double bstar_ = 0.0;
  Vec3 position_;
  Vec3 velocity_;
  DateTime time_;
  bool init_ = false;
};

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_SGP4_H_
