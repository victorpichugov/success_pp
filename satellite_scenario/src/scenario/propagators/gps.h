// Перенос src/core/propagators/gps.jl (пропагатор по альманаху GPS).
//
// ЗАМЕТКА о переносе: Julia использует CausalNavigation.getGNSSTime(time) ->
// (week, tow). Здесь week/tow определяются так же, как в обратной функции
// из so_satellite_scenario.jl (_gps_week_time):
//   time = DateTime(1980,1,6) + week*604800 + tow (секунды),
// к tow добавляются високосные секунды из _LEAP_SECOND_TABLE с переносом
// через границы недели (_gpsWeekTow).
#ifndef SCENARIO_PROPAGATORS_GPS_H_
#define SCENARIO_PROPAGATORS_GPS_H_

#include <array>
#include <utility>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/core/time.h"

namespace scenario {

// _GPS_ALMANAC_KEYS: 19 коэффициентов альманаха в фиксированном порядке
// (значения в единицах альманаха: безразмерные множители при pi, sqrt(A) в
// корнях из км и т.д. — как в исходнике).
struct GpsAlmanac {
  double sqrt_of_semi_major_axis = 0.0;
  double semi_major_axis_difference = 0.0;
  double rate_of_semi_major_axis = 0.0;
  double mean_motion_difference = 0.0;
  double rate_of_mean_motion_difference = 0.0;
  double eccentricity = 0.0;
  double argument_of_perigee = 0.0;
  double mean_anomaly = 0.0;
  double inclination_offset = 0.0;
  double rate_of_inclination = 0.0;
  double inclination_sine_harmonic_correction_amplitude = 0.0;
  double inclination_cosine_harmonic_correction_amplitude = 0.0;
  double orbit_radius_sine_harmonic_correction_amplitude = 0.0;
  double orbit_radius_cosine_harmonic_correction_amplitude = 0.0;
  double argument_of_latitude_sine_harmonic_correction_amplitude = 0.0;
  double argument_of_latitude_cosine_harmonic_correction_amplitude = 0.0;
  double rate_of_right_ascension = 0.0;
  double geographic_longitude_of_orbital_plane = 0.0;
  double rate_of_right_ascension_difference = 0.0;

  // _gpsAlmanacCoefficients: SVector{19} в порядке _GPS_ALMANAC_KEYS.
  std::array<double, 19> Coefficients() const;
};

// _gpsWeekTow: (week, tow) для момента времени с високосными секундами.
std::pair<double, double> GpsWeekTow(const DateTime& time);

// orbitParametersToECEF + propagate(weekNum, toa, coefficients, time).
struct GpsState {
  Vec3 position;
  Vec3 velocity;
};
GpsState GpsPropagate(int week_number, double toa,
                      const std::array<double, 19>& coefficients,
                      const DateTime& time);

class GPS {
 public:
  struct Options {
    int gps_week_number = 0;
    double gps_time_of_applicability = 0.0;
    GpsAlmanac almanac_data;
    DateTime initial_time;
    std::uint8_t gnss_system = 0;
  };

  GPS() = default;
  explicit GPS(const Options& options);

  // propagate(weekNum, toa, coefficients, times)
  void Propagate(const std::vector<DateTime>& times, Matrix* position_history,
                 Matrix* velocity_history) const;
  // step(gps, time): состояние в момент time, без мутации (Julia step не
  // меняет Position у GPS).
  GpsState Step(const DateTime& time) const;

  int gps_week_number() const { return gps_week_number_; }
  double gps_time_of_applicability() const { return gps_time_of_applicability_; }
  const GpsAlmanac& almanac_data() const { return almanac_data_; }
  const std::array<double, 19>& almanac_coefficients() const {
    return almanac_coefficients_;
  }
  const DateTime& initial_time() const { return initial_time_; }
  const Vec3& position() const { return position_; }
  const Vec3& velocity() const { return velocity_; }
  const DateTime& time() const { return time_; }

 private:
  int gps_week_number_ = 0;
  double gps_time_of_applicability_ = 0.0;
  GpsAlmanac almanac_data_;
  std::array<double, 19> almanac_coefficients_{};
  std::uint8_t gnss_system_ = 0;
  Vec3 position_;
  Vec3 velocity_;
  DateTime initial_time_;
  DateTime time_;
};

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_GPS_H_
