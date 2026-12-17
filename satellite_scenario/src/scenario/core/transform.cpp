// Перенос itrf2gcrfTransform.jl, teme2itrf.jl (src/core/transform) и
// transformStatesHistory.jl (src/core/simulator).
//
// Коэффициенты прецессии-нутации (aeroCIP2006.jld2) в C-порт не входят:
// CipTables::Empty() даёт нулевые X/Y/s, при этом ERA и s' считаются по
// той же формуле. Полный набор подставляется из внешнего источника.
#include "scenario/core/transform.h"

#include <cmath>

#include "scenario/core/constants.h"

namespace scenario {
namespace {

constexpr double kPi = M_PI;

double Mod(double value, double modulus) {
  double result = std::fmod(value, modulus);
  if (result < 0) {
    result += modulus;
  }
  return result;
}

// Сумма ряда CIP по сегментам степеней tTT (Julia: циклы по _AX_SEGMENTS).
double CipSeries(const std::vector<CipRow>& rows,
                 const std::vector<std::pair<std::size_t, std::size_t>>& segments,
                 const std::array<double, 14>& nutation, const std::array<double, 5>& powers) {
  double sum = 0.0;
  for (std::size_t segment = 0; segment < segments.size(); ++segment) {
    const double power = powers[segment];
    const auto& [begin, end] = segments[segment];
    for (std::size_t row = begin; row < end && row < rows.size(); ++row) {
      const CipRow& entry = rows[row];
      double argument = 0.0;
      for (std::size_t j = 0; j < 14; ++j) {
        argument += entry.multipliers[j] * nutation[j];
      }
      sum += (entry.sin_coeff * std::sin(argument) + entry.cos_coeff * std::cos(argument)) *
             power;
    }
  }
  return sum;
}

// teme2itrf.jl: угол GMST по юлианской дате UT1.
double ThetaGMST(double jd_ut1) {
  const double t_ut1 = (jd_ut1 - 2451545.0) / 36525.0;
  return Deg2Rad(Mod(
      (67310.54841 + (876600.0 * 3600.0 + 8640184.812866) * t_ut1 +
       0.093104 * t_ut1 * t_ut1 - 6.2e-6 * t_ut1 * t_ut1 * t_ut1) /
          240.0,
      360.0));
}

}  // namespace

// teme2itrfTransform.jl: DCM TEME -> ITRF (поворот на угол GMST).
Vec3 TemeToITRF(const Vec3& teme, double jd_ut1) {
  const double theta = ThetaGMST(jd_ut1);
  const double s = std::sin(theta);
  const double c = std::cos(theta);
  return Vec3{c * teme[0] + s * teme[1], -s * teme[0] + c * teme[1], teme[2]};
}

CipTables CipTables::Empty() { return CipTables{}; }

RotationTriple ItrfToGCRFTransformScalar(double jd_ut1, double leap_seconds,
                                         const CipTables& tables) {
  // _itrf2gcrfTransform_scalar!
  const double jd_tt = jd_ut1 + (32.184 + leap_seconds) / 86400.0;
  const double t = (jd_tt - 2451545.0) / 36525.0;
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double t4 = t3 * t;
  const double t5 = t4 * t;

  const std::array<double, 5> powers{1.0, t, t2, t3, t4};

  std::array<double, 14> nutation{};
  {
    const double f1 = Mod(
        (485868.249036 + 1717915923.2178 * t + 31.8792 * t2 + 0.051635 * t3 -
         0.00024470 * t4) /
            3600.0,
        360.0);
    const double f2 = Mod(
        (1287104.79305 + 129596581.0481 * t - 0.5532 * t2 + 0.000136 * t3 -
         0.00001149 * t4) /
            3600.0,
        360.0);
    const double f3 = Mod(
        (335779.526232 + 1739527262.8478 * t - 12.7512 * t2 - 0.001037 * t3 +
         0.00000417 * t4) /
            3600.0,
        360.0);
    const double f4 = Mod(
        (1072260.70369 + 1602961601.2090 * t - 6.3706 * t2 + 0.006593 * t3 -
         0.00003169 * t4) /
            3600.0,
        360.0);
    const double f5 = Mod(
        (450160.398036 - 6962890.5431 * t + 7.4722 * t2 + 0.007702 * t3 -
         0.00005939 * t4) /
            3600.0,
        360.0);
    nutation[0] = Mod(Deg2Rad(f1), 2 * kPi);
    nutation[1] = Mod(Deg2Rad(f2), 2 * kPi);
    nutation[2] = Mod(Deg2Rad(f3), 2 * kPi);
    nutation[3] = Mod(Deg2Rad(f4), 2 * kPi);
    nutation[4] = Mod(Deg2Rad(f5), 2 * kPi);
    nutation[5] = Mod(4.402608842 + 2608.7903141574 * t, 2 * kPi);
    nutation[6] = Mod(3.176146697 + 1021.3285546211 * t, 2 * kPi);
    nutation[7] = Mod(1.753470314 + 628.3075849991 * t, 2 * kPi);
    nutation[8] = Mod(6.203480913 + 334.0612426700 * t, 2 * kPi);
    nutation[9] = Mod(0.599546497 + 52.9690962641 * t, 2 * kPi);
    nutation[10] = Mod(0.874016757 + 21.3299104960 * t, 2 * kPi);
    nutation[11] = Mod(5.481293872 + 7.4781598567 * t, 2 * kPi);
    nutation[12] = Mod(5.311886287 + 3.8133035638 * t, 2 * kPi);
    nutation[13] = Mod(0.02438175 * t + 0.00000538691 * t2, 2 * kPi);
  }

  double x = CipSeries(tables.x_rows, tables.x_segments, nutation, powers);
  double y = CipSeries(tables.y_rows, tables.y_segments, nutation, powers);
  double s = CipSeries(tables.s_rows, tables.s_segments, nutation, powers);

  x += -16617.0 + 2004191898.0 * t - 429782.9 * t2 - 198618.34 * t3 + 7.578 * t4 +
       5.9285 * t5;
  y += -6951.0 - 25896.0 * t - 22407274.7 * t2 + 1900.59 * t3 + 1112.526 * t4 + 0.1358 * t5;
  s += 94.0 + 3808.65 * t - 122.68 * t2 - 72574.11 * t3 + 27.98 * t4 + 15.62 * t5;

  // Julia: X = deg2rad(mod(X * 1e-6 / 3600, 360)); mod берётся по градусам,
  // затем перевод в радианы (порядок важен для отрицательных X/Y/s).
  x = Deg2Rad(Mod(x * 1e-6 / 3600.0, 360.0));
  if (x > kPi) {
    x -= 2 * kPi;
  }
  y = Deg2Rad(Mod(y * 1e-6 / 3600.0, 360.0));
  if (y > kPi) {
    y -= 2 * kPi;
  }
  s = Deg2Rad(Mod(s * 1e-6 / 3600.0, 360.0));
  s -= x * y / 2.0;
  if (s > kPi) {
    s -= 2 * kPi;
  }

  const double theta_era =
      Mod(2 * kPi * (Mod(jd_ut1, 1.0) + 0.7790572732640 +
                     0.00273781191135448 * (jd_ut1 - 2451545.0)),
          2 * kPi);
  const double s_dash = Deg2Rad(Mod(-0.000047 * t / 3600.0, 360.0));

  const double d = std::atan(std::sqrt((x * x + y * y) / (1.0 - x * x - y * y)));
  const double a = 1.0 / (1.0 + std::cos(d));

  Dcm w_pol;
  w_pol.at(0, 0) = 1.0 - a * x * x;
  w_pol.at(0, 1) = -a * x * y;
  w_pol.at(0, 2) = x;
  w_pol.at(1, 0) = -a * x * y;
  w_pol.at(1, 1) = 1.0 - a * y * y;
  w_pol.at(1, 2) = y;
  w_pol.at(2, 0) = -x;
  w_pol.at(2, 1) = -y;
  w_pol.at(2, 2) = 1.0 - a * (x * x + y * y);

  Dcm w_s;
  w_s.at(0, 0) = std::cos(s);
  w_s.at(0, 1) = std::sin(s);
  w_s.at(0, 2) = 0.0;
  w_s.at(1, 0) = -std::sin(s);
  w_s.at(1, 1) = std::cos(s);
  w_s.at(1, 2) = 0.0;
  w_s.at(2, 0) = 0.0;
  w_s.at(2, 1) = 0.0;
  w_s.at(2, 2) = 1.0;

  const Dcm pn = w_pol * w_s;

  const double c_era = std::cos(-theta_era);
  const double s_era = std::sin(-theta_era);
  Dcm rotation;
  rotation.at(0, 0) = c_era;
  rotation.at(0, 1) = s_era;
  rotation.at(0, 2) = 0.0;
  rotation.at(1, 0) = -s_era;
  rotation.at(1, 1) = c_era;
  rotation.at(1, 2) = 0.0;
  rotation.at(2, 0) = 0.0;
  rotation.at(2, 1) = 0.0;
  rotation.at(2, 2) = 1.0;

  const double c_s = std::cos(-s_dash);
  const double s_s = std::sin(-s_dash);
  Dcm itrf2tirf_dcm;
  itrf2tirf_dcm.at(0, 0) = c_s;
  itrf2tirf_dcm.at(0, 1) = s_s;
  itrf2tirf_dcm.at(0, 2) = 0.0;
  itrf2tirf_dcm.at(1, 0) = -s_s;
  itrf2tirf_dcm.at(1, 1) = c_s;
  itrf2tirf_dcm.at(1, 2) = 0.0;
  itrf2tirf_dcm.at(2, 0) = 0.0;
  itrf2tirf_dcm.at(2, 1) = 0.0;
  itrf2tirf_dcm.at(2, 2) = 1.0;

  const Dcm tirf2gcrf_dcm = pn * rotation;
  return RotationTriple{tirf2gcrf_dcm * itrf2tirf_dcm, itrf2tirf_dcm, tirf2gcrf_dcm};
}

RotationTriple ItrfToGCRFTransform(const DateTime& time, double leap_seconds,
                                   const CipTables& tables) {
  return ItrfToGCRFTransformScalar(time.JulianDateValue(), leap_seconds, tables);
}

RotationHistories ItrfToGCRFTransformHistory(const std::vector<DateTime>& times,
                                             double leap_seconds,
                                             const CipTables& tables) {
  RotationHistories histories;
  histories.itrf2gcrf = DcmHistory(times.size());
  histories.itrf2tirf = DcmHistory(times.size());
  histories.tirf2gcrf = DcmHistory(times.size());
  for (std::size_t i = 0; i < times.size(); ++i) {
    const RotationTriple triple = ItrfToGCRFTransform(times[i], leap_seconds, tables);
    histories.itrf2gcrf.SetAt(i, triple.itrf2gcrf);
    histories.itrf2tirf.SetAt(i, triple.itrf2tirf);
    histories.tirf2gcrf.SetAt(i, triple.tirf2gcrf);
  }
  return histories;
}

Matrix ComputeOmegaITRFHistory(const DcmHistory& itrf2tirf) {
  Matrix omega_itrf(3, itrf2tirf.size());
  const Vec3 omega(0.0, 0.0, kEarthAngularVelocity);
  for (std::size_t t = 0; t < itrf2tirf.size(); ++t) {
    const Vec3 value = itrf2tirf.At(t).Transposed() * omega;
    omega_itrf.SetColumn(t, value);
  }
  return omega_itrf;
}

void TransformStatesHistory(Matrix& out_pos, Matrix& out_vel, const Matrix& in_pos,
                            const Matrix& in_vel, const DcmHistory& history,
                            int num_time_samples, Rotation direction,
                            const Matrix* omega_itrf, Matrix* inertial_vel,
                            int num_blocks) {
  // _transform_states_history! (Val{true} = transpose, omega-поправка).
  if (num_blocks < 1 || num_time_samples < 1) {
    return;
  }
  out_pos.Resize(3, static_cast<std::size_t>(num_time_samples));
  out_vel.Resize(3, static_cast<std::size_t>(num_time_samples));

  for (int t = 0; t < num_time_samples; ++t) {
    Dcm transform = history.At(static_cast<std::size_t>(t));
    if (direction == Rotation::kTranspose) {
      transform = transform.Transposed();
    }

    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;
    if (omega_itrf != nullptr && !omega_itrf->empty()) {
      wx = omega_itrf->at(0, static_cast<std::size_t>(t));
      wy = omega_itrf->at(1, static_cast<std::size_t>(t));
      wz = omega_itrf->at(2, static_cast<std::size_t>(t));
    }

    for (int block = 0; block < num_blocks; ++block) {
      const std::size_t row = static_cast<std::size_t>(block) * 3;
      const Vec3 position_in{in_pos.at(row, static_cast<std::size_t>(t)),
                             in_pos.at(row + 1, static_cast<std::size_t>(t)),
                             in_pos.at(row + 2, static_cast<std::size_t>(t))};
      const Vec3 velocity_in{in_vel.at(row, static_cast<std::size_t>(t)),
                             in_vel.at(row + 1, static_cast<std::size_t>(t)),
                             in_vel.at(row + 2, static_cast<std::size_t>(t))};

      const Vec3 position_out = transform * position_in;
      const Vec3 velocity_out = transform * velocity_in;

      out_pos.SetColumn(static_cast<std::size_t>(t), position_out);
      if (inertial_vel != nullptr) {
        // Julia: inertialVel[row+1:row+3, t] = vel_out
        inertial_vel->at(row, static_cast<std::size_t>(t)) = velocity_out[0];
        inertial_vel->at(row + 1, static_cast<std::size_t>(t)) = velocity_out[1];
        inertial_vel->at(row + 2, static_cast<std::size_t>(t)) = velocity_out[2];
      }

      if (omega_itrf == nullptr || omega_itrf->empty()) {
        out_vel.at(row, static_cast<std::size_t>(t)) = velocity_out[0];
        out_vel.at(row + 1, static_cast<std::size_t>(t)) = velocity_out[1];
        out_vel.at(row + 2, static_cast<std::size_t>(t)) = velocity_out[2];
      } else {
        out_vel.at(row, static_cast<std::size_t>(t)) =
            velocity_out[0] - (wy * position_out[2] - wz * position_out[1]);
        out_vel.at(row + 1, static_cast<std::size_t>(t)) =
            velocity_out[1] - (wz * position_out[0] - wx * position_out[2]);
        out_vel.at(row + 2, static_cast<std::size_t>(t)) =
            velocity_out[2] - (wx * position_out[1] - wy * position_out[0]);
      }
    }
  }
}

void TransformStatesHistoryTEME(Matrix& out_pos, Matrix& out_vel, const Matrix& in_pos,
                                const Matrix& in_vel,
                                const std::vector<DateTime>& time_history,
                                int num_time_samples) {
  if (num_time_samples < 1) {
    return;
  }
  out_pos.Resize(3, static_cast<std::size_t>(num_time_samples));
  out_vel.Resize(3, static_cast<std::size_t>(num_time_samples));

  for (int t = 0; t < num_time_samples; ++t) {
    const double jd_ut1 = time_history[static_cast<std::size_t>(t)].JulianDateValue();
    const Vec3 position =
        TemeToITRF(Vec3{in_pos.at(0, static_cast<std::size_t>(t)),
                        in_pos.at(1, static_cast<std::size_t>(t)),
                        in_pos.at(2, static_cast<std::size_t>(t))},
                   jd_ut1);
    const Vec3 velocity =
        TemeToITRF(Vec3{in_vel.at(0, static_cast<std::size_t>(t)),
                        in_vel.at(1, static_cast<std::size_t>(t)),
                        in_vel.at(2, static_cast<std::size_t>(t))},
                   jd_ut1);
    out_pos.SetColumn(static_cast<std::size_t>(t), position);
    out_vel.SetColumn(static_cast<std::size_t>(t), velocity);
  }
}

void TransformVectorsHistory(Matrix& out_history, const Matrix& in_history,
                             const DcmHistory& history, int num_time_samples,
                             Rotation direction) {
  if (num_time_samples < 1) {
    return;
  }
  out_history.Resize(3, static_cast<std::size_t>(num_time_samples));
  for (int t = 0; t < num_time_samples; ++t) {
    Dcm transform = history.At(static_cast<std::size_t>(t));
    if (direction == Rotation::kTranspose) {
      transform = transform.Transposed();
    }
    const Vec3 value = transform * Vec3{in_history.at(0, static_cast<std::size_t>(t)),
                                        in_history.at(1, static_cast<std::size_t>(t)),
                                        in_history.at(2, static_cast<std::size_t>(t))};
    out_history.SetColumn(static_cast<std::size_t>(t), value);
  }
}

void AddOmegaCrossITRF(Matrix& out_vel, const Matrix& in_vel, const Matrix& omega_itrf,
                       const Matrix& pos_itrf, int num_time_samples, int sign) {
  if (num_time_samples < 1) {
    return;
  }
  out_vel.Resize(3, static_cast<std::size_t>(num_time_samples));
  for (int t = 0; t < num_time_samples; ++t) {
    const std::size_t column = static_cast<std::size_t>(t);
    const double wx = omega_itrf.at(0, column);
    const double wy = omega_itrf.at(1, column);
    const double wz = omega_itrf.at(2, column);
    const double px = pos_itrf.at(0, column);
    const double py = pos_itrf.at(1, column);
    const double pz = pos_itrf.at(2, column);

    const double cx = wy * pz - wz * py;
    const double cy = wz * px - wx * pz;
    const double cz = wx * py - wy * px;

    out_vel.at(0, column) = in_vel.at(0, column) + sign * cx;
    out_vel.at(1, column) = in_vel.at(1, column) + sign * cy;
    out_vel.at(2, column) = in_vel.at(2, column) + sign * cz;
  }
}

}  // namespace scenario
