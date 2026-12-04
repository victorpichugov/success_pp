// Перенос gps.jl: _gpsAlmanacCoefficients, _LEAP_SECOND_TABLE, _gpsWeekTow,
// orbitParametersToECEF, propagate, step.
//
// ЗАМЕТКА: Julia берёт (week, tow) из CausalNavigation.getGNSSTime(time).
// Здесь week/tow считаются от GPS-эпохи DateTime(1980, 1, 6) так же, как их
// восстанавливает обратная функция сценария (_gps_week_time):
//   time = DateTime(1980,1,6) + (week*604800 + tow) секунд.
#include "scenario/propagators/gps.h"

#include <cmath>
#include <utility>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/linalg.h"

namespace scenario {
namespace {

constexpr double kPi = M_PI;

// gps.jl: _LEAP_SECOND_TABLE (дата, добавка в секундах).
struct LeapSecondEntry {
  DateTime time;
  int seconds;
};

const std::vector<LeapSecondEntry>& LeapSecondTable() {
  static const std::vector<LeapSecondEntry> table = {
      {DateTime(1981, 6, 30), 1}, {DateTime(1982, 6, 30), 1}, {DateTime(1983, 6, 30), 1},
      {DateTime(1985, 6, 30), 1}, {DateTime(1987, 12, 31), 1}, {DateTime(1989, 12, 31), 1},
      {DateTime(1990, 12, 31), 1}, {DateTime(1992, 6, 30), 1}, {DateTime(1993, 6, 30), 1},
      {DateTime(1994, 6, 30), 1}, {DateTime(1995, 12, 31), 1}, {DateTime(1997, 6, 30), 1},
      {DateTime(1998, 12, 31), 1}, {DateTime(2005, 12, 31), 1}, {DateTime(2008, 12, 31), 1},
      {DateTime(2012, 6, 30), 1}, {DateTime(2015, 6, 30), 1}, {DateTime(2016, 12, 31), 1},
  };
  return table;
}

// orbitParametersToECEF
GpsState OrbitParametersToECEF(double tow, double toa, double a_ref, double delta_a,
                               double a_dot, double mu, double delta_n0,
                               double delta_n0_dot, double m0, double e0, double omega0,
                               double i0, double i_dot, double cis, double cic,
                               double crs, double crc, double cus, double cuc,
                               double omega_e_dot, double omega_ref_dot, double omega0_node,
                               double delta_omega_dot) {
  const double dt = tow - toa;

  const double a = a_ref + delta_a + a_dot * dt;
  const double n = std::sqrt(mu / (a * a * a));
  const double m = m0 + (n + delta_n0 + delta_n0_dot * dt) * dt;

  double e = m;
  for (int iteration = 0; iteration < 60; ++iteration) {
    const double sin_e = std::sin(e);
    const double cos_e = std::cos(e);
    e = e - (e - e0 * sin_e - m) / (1 - e0 * cos_e);
  }

  const double sin_e = std::sin(e);
  const double cos_e = std::cos(e);

  const double nu = 2 * std::atan(std::sqrt((1 + e0) / (1 - e0)) * std::tan(e / 2));

  const double d = 1 - e0 * cos_e;
  const double a1 = a * d;
  const double a2 = a * e0 * sin_e * n / d;

  const double sin_2nu = std::sin(2 * nu);
  const double cos_2nu = std::cos(2 * nu);

  const double rho = a1 + crs * sin_2nu + crc * cos_2nu;
  const double u = nu + omega0 + cuc * sin_2nu + cus * cos_2nu;
  const double i = i0 + i_dot * dt + cis * sin_2nu + cic * cos_2nu;
  const double omega = omega0_node + (omega_ref_dot + delta_omega_dot) * dt - omega_e_dot * tow;

  const double s_a = std::sin(u);
  const double c_a = std::cos(u);
  const double s_o = std::sin(omega);
  const double c_o = std::cos(omega);
  const double s_i = std::sin(i);
  const double c_i = std::cos(i);

  const double bx = c_a * c_o - s_a * s_o * c_i;
  const double by = c_a * s_o + s_a * c_o * c_i;
  const double bz = s_a * s_i;

  const double nunu = n * std::sqrt(1 - e0 * e0) / (d * d);
  const double r_dot = a2 + (crs * cos_2nu - crc * sin_2nu) * 2 * nunu;
  const double u_dot = nunu + (cus * cos_2nu - cuc * sin_2nu) * 2 * nunu;
  const double i_dot_total = i_dot + (cic * cos_2nu - cis * sin_2nu) * 2 * nunu;
  const double omega_dot = (omega_ref_dot + delta_omega_dot) - omega_e_dot;

  const double dbx = -s_a * u_dot * c_o - c_a * u_dot * s_o * c_i - c_a * s_o * omega_dot -
                     s_a * c_o * c_i * omega_dot + s_a * s_o * s_i * i_dot_total;
  const double dby = -s_a * u_dot * s_o + c_a * u_dot * c_o * c_i + c_a * c_o * omega_dot -
                     s_a * s_o * c_i * omega_dot - s_a * c_o * s_i * i_dot_total;
  const double dbz = c_a * u_dot * s_i + s_a * c_i * i_dot_total;

  GpsState state;
  state.position = Vec3{rho * bx, rho * by, rho * bz};
  state.velocity =
      Vec3{r_dot * bx + rho * dbx, r_dot * by + rho * dby, r_dot * bz + rho * dbz};
  return state;
}

}  // namespace

std::array<double, 19> GpsAlmanac::Coefficients() const {
  // _gpsAlmanacCoefficients: порядок _GPS_ALMANAC_KEYS.
  return std::array<double, 19>{sqrt_of_semi_major_axis,
                                semi_major_axis_difference,
                                rate_of_semi_major_axis,
                                mean_motion_difference,
                                rate_of_mean_motion_difference,
                                eccentricity,
                                argument_of_perigee,
                                mean_anomaly,
                                inclination_offset,
                                rate_of_inclination,
                                inclination_sine_harmonic_correction_amplitude,
                                inclination_cosine_harmonic_correction_amplitude,
                                orbit_radius_sine_harmonic_correction_amplitude,
                                orbit_radius_cosine_harmonic_correction_amplitude,
                                argument_of_latitude_sine_harmonic_correction_amplitude,
                                argument_of_latitude_cosine_harmonic_correction_amplitude,
                                rate_of_right_ascension,
                                geographic_longitude_of_orbital_plane,
                                rate_of_right_ascension_difference};
}

std::pair<double, double> GpsWeekTow(const DateTime& time) {
  // _gpsWeekTow: getGNSSTime + високосные секунды + перенос через неделю.
  const DateTime gps_epoch(1980, 1, 6);
  const double elapsed_seconds = static_cast<double>(time - gps_epoch) / 1000.0;
  const double week = std::floor(elapsed_seconds / 604800.0);
  double tow = elapsed_seconds - week * 604800.0;

  double leap_seconds = 0;
  for (const LeapSecondEntry& entry : LeapSecondTable()) {
    if (entry.time <= time) {
      leap_seconds += entry.seconds;
    }
  }
  tow += leap_seconds;

  const double extra = std::floor(tow / 604800.0);
  const double result_week = week + extra;
  const double result_tow = tow - extra * 604800.0;
  return std::make_pair(result_week, result_tow);
}

GpsState GpsPropagate(int week_number, double toa,
                      const std::array<double, 19>& coefficients, const DateTime& time) {
  // propagate(weekNum, toa, coefficients, time). weekNum в формулах not
  // используется (как в исходнике), нужен только для истории вызова.
  (void)week_number;
  const std::pair<double, double> week_tow = GpsWeekTow(time);
  const double tow = week_tow.second;

  const double a_ref = coefficients[0] * coefficients[0];
  const double delta_a = coefficients[1];
  const double a_dot = coefficients[2];
  const double delta_n0 = coefficients[3] * kPi;
  const double delta_n0_dot = coefficients[4] * kPi;
  const double e0 = coefficients[5];
  const double omega0 = coefficients[6] * kPi;
  const double m0 = coefficients[7] * kPi;
  const double inclination_offset = coefficients[8] * kPi;
  const double i0 = kInclinationRef + inclination_offset;
  const double i_dot = coefficients[9] * kPi;
  const double cis = coefficients[10] * kPi;
  const double cic = coefficients[11] * kPi;
  const double crs = coefficients[12];
  const double crc = coefficients[13];
  const double cus = coefficients[14] * kPi;
  const double cuc = coefficients[15] * kPi;
  const double omega_ref_dot = coefficients[16] * kPi;
  const double omega0_node = coefficients[17] * kPi;
  const double delta_omega_dot = coefficients[18] * kPi;

  return OrbitParametersToECEF(tow, toa, a_ref, delta_a, a_dot, kMuEarth, delta_n0,
                               delta_n0_dot, m0, e0, omega0, i0, i_dot, cis, cic, crs,
                               crc, cus, cuc, kOmegaEDot, omega_ref_dot, omega0_node,
                               delta_omega_dot);
}

GPS::GPS(const Options& options) {
  // GPS(; GPSWeekNumber, GPSTimeOfApplicability, AlmanacData, InitialTime, GNSSSystem)
  gps_week_number_ = options.gps_week_number;
  gps_time_of_applicability_ = options.gps_time_of_applicability;
  almanac_data_ = options.almanac_data;
  almanac_coefficients_ = almanac_data_.Coefficients();
  gnss_system_ = options.gnss_system;
  initial_time_ = options.initial_time;
  time_ = options.initial_time;

  // Пустой альманах (nfields(AlmanacData) == 0) -> нулевые состояние.
  const bool almanac_empty = almanac_data_.Coefficients() ==
                             std::array<double, 19>{};
  if (!almanac_empty) {
    const GpsState state = GpsPropagate(gps_week_number_, gps_time_of_applicability_,
                                        almanac_coefficients_, initial_time_);
    position_ = state.position;
    velocity_ = state.velocity;
  }
}

void GPS::Propagate(const std::vector<DateTime>& times, Matrix* position_history,
                    Matrix* velocity_history) const {
  // propagate(weekNum, toa, coefficients, times::AbstractVector{DateTime})
  position_history->Resize(3, times.size());
  velocity_history->Resize(3, times.size());
  for (std::size_t i = 0; i < times.size(); ++i) {
    const GpsState state = GpsPropagate(gps_week_number_, gps_time_of_applicability_,
                                        almanac_coefficients_, times[i]);
    position_history->SetColumn(i, state.position);
    velocity_history->SetColumn(i, state.velocity);
  }
}

GpsState GPS::Step(const DateTime& time) const {
  // step(gps, time) -> (Position, Velocity); движок использует именно историю.
  return GpsPropagate(gps_week_number_, gps_time_of_applicability_,
                      almanac_coefficients_, time);
}

}  // namespace scenario
