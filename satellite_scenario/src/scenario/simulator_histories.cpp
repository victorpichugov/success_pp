// Перенос истории состояний Simulator: simulate.jl, resetStateHistory.jl,
// updateStateHistory.jl, advance.jl, advanceForManualSim.jl,
// calculateSatelliteTranslationalStateHistory.jl,
// calculatePlatformTranslationalStateHistory.jl,
// calculateGroundStationStateHistory.jl, calculateSatelliteRotationalStates.jl,
// calculateGimbalStates.jl, calculateConicalSensorStates.jl,
// calculateAccessStates.jl.
//
// ЗАМЕТКИ о переносе:
// * Численный пропагатор (PropagatorType = 7) в Julia использует OrdinaryDiffEq
//   + атмосферные/гравитационные модели (файлы данных недоступны). Здесь —
//   RK4 в GCRF с членами центрального тела и J2 (NumericalPropagatorConfig
//   сохраняется как конфигурация); см. IntegrateNumerical.
// * getEclipseStatus (двухконусная модель с эфемеридами DE405 Солнца/Луны) не
//   переносится: источники эфемерид недоступны, поэтому истории затмений
//   обнуляются (earth_status = 0, тип Umbra), интервалы пустые.
// * Истории антенн (updateAntennaPatterns!) и фазированных решёток не
//   переноссятся: в C++ антенна задаётся таблицей AntennaPattern напрямую,
//   поэтому в бюджете трассы Gtx = Grx = 0 (в Julia — то же при отсутствии
//   конусной модели антенны).
// * Собственная ориентация спутника (PointingMode = 5) в историях: в Julia
//   _prepare_custom_attitude_data — заглушка (CoordFrame2body = I для всех
//   выборок, таблица CustomAttitude не используется); перенесено дословно.
// * FOV: лучевая модель контура (конус над эллипсоидом) перенесена; функции
//   достраивания контура (_recalculate_full_contour! / _recalculate_edge_contour!
//   / _recalculate_nan_group!, бисекции) не переноссятся — точки без
//   пересечения остаются NaN. Статус FOV считается по тем же правилам, что и
//   в Julia (см. FovStatusFromHits).
#include "scenario/simulator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/transform.h"
#include "scenario/core/validation.h"

namespace scenario {
namespace {

constexpr double kRad2Deg = 180.0 / M_PI;

double Mod360(double value) {
  double result = std::fmod(value, 360.0);
  if (result < 0.0) {
    result += 360.0;
  }
  return result;
}

Vec3 ColumnAt(const Matrix& history, std::size_t column) {
  return Vec3{history.at(0, column), history.at(1, column), history.at(2, column)};
}

void SetColumn(Matrix* history, std::size_t column, const Vec3& value) {
  history->at(0, column) = value[0];
  history->at(1, column) = value[1];
  history->at(2, column) = value[2];
}

// resetStateHistory.jl / calculateSatelliteTranslationalStateHistory.jl:
// _ensure_history_length! — массив истории подгоняется под numTimeSamples.
void EnsureHistoryLength(std::vector<double>* history, std::size_t num_time_samples) {
  history->assign(num_time_samples, 0.0);
}

// calculateSatelliteRotationalStates.jl: _itrf2nedTransform! (колонки Julia
// SMatrix, т.е. транспонированный вариант itrf2nedTransform.jl).
Dcm Itrf2NEDTransformLocal(const Vec3& pos_geo) {
  const double sl = std::sin(pos_geo[0]);
  const double cl = std::cos(pos_geo[0]);
  const double slo = std::sin(pos_geo[1]);
  const double clo = std::cos(pos_geo[1]);

  Dcm out;
  out.at(0, 0) = -sl * clo;
  out.at(0, 1) = -sl * slo;
  out.at(0, 2) = cl;
  out.at(1, 0) = -slo;
  out.at(1, 1) = clo;
  out.at(1, 2) = 0.0;
  out.at(2, 0) = -cl * clo;
  out.at(2, 1) = -cl * slo;
  out.at(2, 2) = -sl;
  return out;
}

// calculateConicalSensorStates.jl: _itrf2geographic! (сферическая модель,
// R = 6378137; отличается от itrf2geographic.jl — сохранено как в источнике).
Vec3 ItrfToGeographicSphere(const Vec3& position_itrf) {
  const double x = position_itrf[0];
  const double y = position_itrf[1];
  const double z = position_itrf[2];
  const double r_xy = std::hypot(x, y);
  const double r = std::hypot(r_xy, z);
  return Vec3{std::atan2(z, r_xy), std::atan2(y, x), r - kEarthEquatorialRadius};
}

// calculateConicalSensorStates.jl / calculateGimbalStates.jl:
// _ned2bodyTransform(roll, pitch, yaw). Литерал SMatrix в Julia заполняется
// по-column-major, поэтому строки матрицы (row-major в C++):
//   [ cp*cy,  sr*sp*cy + cr*sy, -cr*sp*cy + sr*sy]
//   [-cp*sy, -sr*sp*sy + cr*cy,  cr*sp*sy + sr*cy]
//   [ sp,    -sr*cp,             cr*cp]
// (this is the transpose of the literal written in source order)
Dcm Ned2BodyTransform(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  Dcm out;
  out.at(0, 0) = cp * cy;
  out.at(0, 1) = sr * sp * cy + cr * sy;
  out.at(0, 2) = -cr * sp * cy + sr * sy;
  out.at(1, 0) = -cp * sy;
  out.at(1, 1) = -sr * sp * sy + cr * cy;
  out.at(1, 2) = cr * sp * sy + sr * cy;
  out.at(2, 0) = sp;
  out.at(2, 1) = -sr * cp;
  out.at(2, 2) = cr * cp;
  return out;
}

// calculateSatelliteRotationalStates.jl: rotate(vector, axis, angle) —
// формула Родрига.
Vec3 RotateVector(const Vec3& vector, const Vec3& rotation_axis, double rotation_angle) {
  const double sin_a = std::sin(rotation_angle);
  const double cos_a = std::cos(rotation_angle);
  const double one_minus_cos = 1.0 - cos_a;
  const Vec3 cross_v_axis = Cross(vector, rotation_axis);
  const double dot_v_axis = Dot(vector, rotation_axis);
  return vector * cos_a - cross_v_axis * sin_a + rotation_axis * (dot_v_axis * one_minus_cos);
}

// calculateSatelliteRotationalStates.jl: rotationForAlignment (комплексная
// формула источника; m/n — действительная и мнимая части знаменателя).
double RotationForAlignment(const Vec3& vector1, const Vec3& vector2, const Vec3& rotation_axis) {
  const double lambda1 = rotation_axis[0];
  const double lambda2 = rotation_axis[1];
  const double lambda3 = rotation_axis[2];

  const double a1 = vector1[0];
  const double a2 = vector1[1];
  const double a3 = vector1[2];

  const double c1 = vector2[0];
  const double c2 = vector2[1];
  const double c3 = vector2[2];

  const double denom_real =
      a1 * c1 * lambda1 * lambda1 - a2 * c2 - a3 * c3 - a1 * c1 + a2 * c2 * lambda2 * lambda2 +
      a3 * c3 * lambda3 * lambda3 + a1 * c2 * lambda1 * lambda2 + a2 * c1 * lambda1 * lambda2 +
      a1 * c3 * lambda1 * lambda3 + a3 * c1 * lambda1 * lambda3 + a2 * c3 * lambda2 * lambda3 +
      a3 * c2 * lambda2 * lambda3;

  const double denom_imag = a1 * c2 * lambda3 - a1 * c3 * lambda2 - a2 * c1 * lambda3 +
                            a2 * c3 * lambda1 + a3 * c1 * lambda2 - a3 * c2 * lambda1;

  const double abs_denom = std::hypot(denom_real, denom_imag);
  const double m = denom_real / abs_denom;
  const double n = denom_imag / abs_denom;

  // ratio = -abs_denom / denom = -(m - i n) => re = -m, im = n;
  // theta = Re(-log(ratio) * i) = atan2(im, re).
  double theta = std::atan2(n, -m);

  const double sin_theta = std::sin(theta);
  const double cos_theta = std::cos(theta);
  const double dot_a_lambda = a1 * lambda1 + a2 * lambda2 + a3 * lambda3;
  const double one_minus_cos = cos_theta - 1.0;

  const double proj =
      c1 * (a1 * cos_theta - a2 * lambda3 * sin_theta + a3 * lambda2 * sin_theta -
            lambda1 * one_minus_cos * dot_a_lambda) +
      c2 * (a2 * cos_theta + a1 * lambda3 * sin_theta - a3 * lambda1 * sin_theta -
            lambda2 * one_minus_cos * dot_a_lambda) +
      c3 * (a3 * cos_theta - a1 * lambda2 * sin_theta + a2 * lambda1 * sin_theta -
            lambda3 * one_minus_cos * dot_a_lambda);

  if (proj < 0) {
    // ratio2 = abs_denom / denom = m - i n => theta = atan2(-n, m).
    theta = std::atan2(-n, m);
  }
  return theta;
}

// calculateSatelliteRotationalStates.jl: orientation! — DCM NED -> BODY по
// первичной/вторичной привязке осей; возвращает roll/pitch/yaw в градусах.
Vec3 Orientation(Dcm* ned2body, const Vec3& primary_alignment, const Vec3& primary_constraint,
                 const Vec3& secondary_alignment, const Vec3& secondary_constraint) {
  const auto normalize = [](const Vec3& v) {
    const double norm = Norm(v);
    return norm > 0.0 ? v * (1.0 / norm) : Vec3{0.0, 0.0, 0.0};
  };

  const Vec3 primary_align = normalize(primary_alignment);
  const Vec3 primary_cons = normalize(primary_constraint);
  const Vec3 secondary_align = normalize(secondary_alignment);
  const Vec3 secondary_cons = normalize(secondary_constraint);

  const double dot_primary = Dot(primary_align, primary_cons);

  Vec3 first_axis{};
  double first_angle = 0.0;
  if (dot_primary == 1.0) {
    first_axis = primary_cons;
    first_angle = 0.0;
  } else if (dot_primary == -1.0) {
    const double a1 = primary_align[0];
    const double a2 = primary_align[1];
    const double a3 = primary_align[2];
    double b1 = 0.0;
    double b2 = 0.0;
    double b3 = 0.0;
    if (a1 != 0.0) {
      b2 = 1.0;
      b3 = a2 != a3 ? 1.0 : -1.0;
      b1 = (-(a2 * b2) - (a3 * b3)) / a1;
    } else if (a2 != 0.0) {
      b1 = 0.0;
      b3 = 1.0;
      b2 = -(a3 * b3 / a2);
    } else {
      b1 = 1.0;
      b2 = 0.0;
      b3 = 0.0;
    }
    const double b_norm = std::hypot(b1, std::hypot(b2, b3));
    first_axis = Vec3{b1 / b_norm, b2 / b_norm, b3 / b_norm};
    first_angle = M_PI;
  } else {
    Vec3 axis = Cross(primary_align, primary_cons);
    const double norm = Norm(axis);
    axis = norm > 0.0 ? axis * (1.0 / norm) : Vec3{0.0, 0.0, 1.0};
    first_axis = axis;
    first_angle = std::acos(std::clamp(dot_primary, -1.0, 1.0));
  }

  const Vec3 second_axis = primary_cons;
  const double dot_secondary = Dot(primary_cons, secondary_cons);

  double second_angle = 0.0;
  if (dot_secondary != 1.0 && dot_secondary != -1.0) {
    const Vec3 secondary_after_first = RotateVector(secondary_align, first_axis, first_angle);
    second_angle = RotationForAlignment(secondary_after_first, secondary_cons, second_axis);
  }

  const auto build_body = [first_axis, first_angle, second_axis,
                           second_angle](int index) {
    Vec3 basis{0.0, 0.0, 0.0};
    basis[index] = 1.0;
    basis = RotateVector(basis, first_axis, first_angle);
    return RotateVector(basis, second_axis, second_angle);
  };

  const Vec3 x_body = build_body(0);
  const Vec3 y_body = build_body(1);
  const Vec3 z_body = build_body(2);

  ned2body->at(0, 0) = x_body[0];
  ned2body->at(0, 1) = x_body[1];
  ned2body->at(0, 2) = x_body[2];
  ned2body->at(1, 0) = y_body[0];
  ned2body->at(1, 1) = y_body[1];
  ned2body->at(1, 2) = y_body[2];
  ned2body->at(2, 0) = z_body[0];
  ned2body->at(2, 1) = z_body[1];
  ned2body->at(2, 2) = z_body[2];

  const double pitch_deg = -Rad2Deg(std::asin(std::clamp(x_body[2], -1.0, 1.0)));
  constexpr double tol = 1e-6;
  double roll_deg = 0.0;
  double yaw_deg = 0.0;
  if (std::abs(pitch_deg) > (90.0 - tol)) {
    roll_deg = 0.0;
    yaw_deg = std::atan2(-y_body[0], y_body[1]) * kRad2Deg;
  } else {
    roll_deg = std::atan2(y_body[2], z_body[2]) * kRad2Deg;
    yaw_deg = std::atan2(x_body[1], x_body[0]) * kRad2Deg;
  }
  return Vec3{roll_deg, pitch_deg, yaw_deg};
}

// calculateSatelliteRotationalStates.jl: _compute_attitude_point! /
// impl_getAttitude (одна колонка).
Vec3 ComputeAttitudePoint(const Vec3& pos_itrf, const Vec3& pos_geo, const Vec3& vel_itrf,
                          const Vec3& target_itrf, Dcm* ned2body, Dcm* itrf2body) {
  const Vec3 primary_alignment{0.0, 0.0, 1.0};
  const Vec3 secondary_alignment{1.0, 0.0, 0.0};

  const Dcm itrf2ned = Itrf2NEDTransformLocal(pos_geo);
  const Vec3 rel_pos_itrf = target_itrf - pos_itrf;
  const Vec3 rel_pos_ned = itrf2ned * rel_pos_itrf;

  const double rel_norm = Norm(rel_pos_ned);
  const Vec3 primary_constraint =
      rel_norm < 1e-6 ? Vec3{0.0, 0.0, 1.0} : rel_pos_ned * (1.0 / rel_norm);

  const Vec3 vel_ned = itrf2ned * vel_itrf;
  const double vel_norm = Norm(vel_ned);
  const Vec3 secondary_constraint = vel_norm > 0.0 ? vel_ned * (1.0 / vel_norm) : vel_ned;

  const Vec3 angles =
      Orientation(ned2body, primary_alignment, primary_constraint, secondary_alignment,
                  secondary_constraint);

  *itrf2body = (*ned2body) * itrf2ned;

  double roll = Mod360(angles[0] + 180.0) - 180.0;
  const double yaw = Mod360(angles[2]);
  return Vec3{roll, angles[1], yaw};
}


// calculateSatelliteRotationalStates.jl: toDCM(quaternion) (единичный
// SMatrix-вариант).
Dcm QuatToDCM(const std::array<double, 4>& quat) {
  double w = quat[0];
  double x = quat[1];
  double y = quat[2];
  double z = quat[3];
  const double nrm = std::sqrt(w * w + x * x + y * y + z * z);
  if (nrm > 0.0) {
    w /= nrm;
    x /= nrm;
    y /= nrm;
    z /= nrm;
  }
  const double w2 = w * w;
  const double x2 = x * x;
  const double y2 = y * y;
  const double z2 = z * z;
  const double wx = w * x;
  const double wy = w * y;
  const double wz = w * z;
  const double xy = x * y;
  const double xz = x * z;
  const double yz = y * z;

  // SMatrix{3,3} заполняется по колонкам; row-major вид:
  //   [ w2+x2-y2-z2  2(xy+wz)     2(xz-wy) ]
  //   [ 2(xy-wz)     w2-x2+y2-z2  2(yz+wx) ]
  //   [ 2(xz+wy)     2(yz-wx)     w2-x2-y2+z2 ]
  Dcm out;
  out.at(0, 0) = w2 + x2 - y2 - z2;
  out.at(0, 1) = 2.0 * (xy + wz);
  out.at(0, 2) = 2.0 * (xz - wy);
  out.at(1, 0) = 2.0 * (xy - wz);
  out.at(1, 1) = w2 - x2 + y2 - z2;
  out.at(1, 2) = 2.0 * (yz + wx);
  out.at(2, 0) = 2.0 * (xz + wy);
  out.at(2, 1) = 2.0 * (yz - wx);
  out.at(2, 2) = w2 - x2 - y2 + z2;
  return out;
}

std::array<double, 4> QuatMul(const std::array<double, 4>& lhs, const std::array<double, 4>& rhs) {
  const double w1 = lhs[0];
  const double x1 = lhs[1];
  const double y1 = lhs[2];
  const double z1 = lhs[3];
  const double w2 = rhs[0];
  const double x2 = rhs[1];
  const double y2 = rhs[2];
  const double z2 = rhs[3];
  return {w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
          w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2};
}

std::array<double, 4> QuatPower(const std::array<double, 4>& quat, double f) {
  const double w = std::clamp(quat[0], -1.0, 1.0);
  const double x = quat[1];
  const double y = quat[2];
  const double z = quat[3];
  const double theta = std::acos(w);
  if (std::abs(theta) < 1e-10) {
    return {1.0, 0.0, 0.0, 0.0};
  }
  const double sin_theta = std::sin(theta);
  const double v_norm = std::sqrt(x * x + y * y + z * z);
  const double new_theta = f * theta;
  if (std::abs(sin_theta) < 1e-10) {
    if (v_norm < 1e-10) {
      return {std::cos(new_theta), 0.0, 0.0, 0.0};
    }
    const double inv_v = 1.0 / v_norm;
    const double s = std::sin(new_theta);
    return {std::cos(new_theta), s * x * inv_v, s * y * inv_v, s * z * inv_v};
  }
  const double inv_sin = 1.0 / sin_theta;
  const double s = std::sin(new_theta) * inv_sin;
  return {std::cos(new_theta), s * x, s * y, s * z};
}

// calculateSatelliteRotationalStates.jl: interp(p, q, f; method="slerp").
std::array<double, 4> QuatSlerp(const std::array<double, 4>& p, const std::array<double, 4>& q,
                                double f) {
  auto normalize = [](const std::array<double, 4>& quat) {
    const double norm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] +
                                  quat[3] * quat[3]);
    if (norm == 0.0) {
      return quat;
    }
    const double eps_sqrt = std::sqrt(kJuliaEps);
    if (norm > 1.0 + eps_sqrt || norm < 1.0 - eps_sqrt) {
      return std::array<double, 4>{quat[0] / norm, quat[1] / norm, quat[2] / norm, quat[3] / norm};
    }
    return quat;
  };

  std::array<double, 4> p_work = normalize(p);
  std::array<double, 4> q_work = normalize(q);
  if (p_work[0] * q_work[0] + p_work[1] * q_work[1] + p_work[2] * q_work[2] + p_work[3] * q_work[3] <
      0.0) {
    for (double& value : q_work) {
      value = -value;
    }
  }

  // _quat_mul_conj_first(p, q) = p * conj(q).
  const std::array<double, 4> conj_q{q_work[0], -q_work[1], -q_work[2], -q_work[3]};
  std::array<double, 4> c = QuatMul(p_work, conj_q);
  const double cn = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2] + c[3] * c[3]);
  if (cn > 0.0) {
    const double inv_cn = 1.0 / cn;
    for (double& value : c) {
      value *= inv_cn;
    }
  }
  return QuatMul(p_work, QuatPower(c, f));
}

std::array<double, 4> Zyx2Quat(double yaw, double pitch, double roll) {
  const double sy = std::sin(yaw / 2.0);
  const double cy = std::cos(yaw / 2.0);
  const double sp = std::sin(pitch / 2.0);
  const double cp = std::cos(pitch / 2.0);
  const double sr = std::sin(roll / 2.0);
  const double cr = std::cos(roll / 2.0);
  return {cy * cp * cr - sy * sp * sr, cy * cp * sr + sy * sp * cr, cy * sp * cr - sy * cp * sr,
          sy * cp * cr + cy * sp * sr};
}

// customAttitudeAt / _custom_attitude_bracket + _custom_attitude_dcm.
std::size_t SearchSortedLast(const std::vector<DateTime>& times, const DateTime& time) {
  const auto it = std::upper_bound(times.begin(), times.end(), time);
  return static_cast<std::size_t>(it - times.begin());
}

// _custom_attitude_quat: кватернион строки таблицы (row = 0-based).
// Format == "euler" -> zyx2quat(deg2rad.(row[1:3])), иначеrow = (qw, qx, qy, qz).
std::array<double, 4> AttitudeQuatAt(const Table& table, std::size_t row,
                                     const std::string& format) {
  const std::vector<std::vector<double>>& columns = table.columns();
  if (format == "euler") {
    return Zyx2Quat(Deg2Rad(columns[0][row]), Deg2Rad(columns[1][row]),
                    Deg2Rad(columns[2][row]));
  }
  return {columns[0][row], columns[1][row], columns[2][row], columns[3][row]};
}

// customAttitudeAt(sat, time): useNadir == true => ориентация по надиру.
// Возвращает {useNadir, dcm}. upper < 0 соответствует Julia upperIndex == 0
// (нет верхней точки интерполяции).
std::pair<bool, Dcm> CustomAttitudeAt(const Satellite& satellite, const DateTime& time) {
  const Table& table = satellite.custom_attitude();
  const std::vector<DateTime>& row_times = table.time();
  if (row_times.empty()) {
    return {true, Dcm::Identity()};
  }

  const std::size_t n = row_times.size();
  std::size_t lower = 0;
  int upper = -1;
  double fraction = 0.0;
  const std::size_t idx = SearchSortedLast(row_times, time);
  if (idx == 0) {
    // time до первой точки таблицы.
    lower = 0;
    upper = -1;
  } else if (idx >= n) {
    lower = n - 1;
    upper = row_times[lower] == time ? static_cast<int>(lower) : -1;
  } else if (row_times[idx - 1] == time) {
    lower = idx - 1;
    upper = static_cast<int>(lower);
  } else {
    lower = idx - 1;
    upper = static_cast<int>(idx);
    const double span = static_cast<double>(row_times[idx] - row_times[idx - 1]);
    fraction = span == 0.0 ? 0.0 : static_cast<double>(time - row_times[idx - 1]) / span;
  }

  if (upper < 0 && satellite.custom_attitude_default() != "fixed") {
    return {true, Dcm::Identity()};
  }

  const std::array<double, 4> lower_quat =
      AttitudeQuatAt(table, lower, satellite.custom_attitude_format());
  if (upper <= static_cast<int>(lower)) {
    return {false, QuatToDCM(lower_quat)};
  }
  const std::array<double, 4> upper_quat =
      AttitudeQuatAt(table, static_cast<std::size_t>(upper), satellite.custom_attitude_format());
  return {false, QuatToDCM(QuatSlerp(lower_quat, upper_quat, fraction))};
}

// applyCustomAttitude!
void ApplyCustomAttitude(const Satellite& satellite, const DateTime& time, const Dcm& itrf2gcrf,
                         const Vec3& pos_geo, Dcm* itrf2body, Dcm* ned2body) {
  const auto [use_nadir, dcm] = CustomAttitudeAt(satellite, time);
  if (use_nadir) {
    return;
  }
  const Dcm itrf2ned = Itrf2NEDTransformLocal(pos_geo);
  if (satellite.custom_attitude_coord_frame() == "inertial") {
    *itrf2body = dcm * itrf2gcrf;
    *ned2body = (*itrf2body) * itrf2ned.Transposed();
  } else if (satellite.custom_attitude_coord_frame() == "ecef") {
    *itrf2body = dcm;
    *ned2body = (*itrf2body) * itrf2ned.Transposed();
  } else {
    *ned2body = dcm;
    *itrf2body = (*ned2body) * itrf2ned;
  }
}

// calculateSatelliteTranslationalStateHistory.jl: шаг пропагатора TBK по
// времени (аналог step(propagator, timeHistory) для одной колонки).
void StepSatelliteAnalytical(Satellite* satellite, const std::vector<DateTime>& time_history,
                             Matrix* position_history, Matrix* velocity_history) {
  const int type = satellite->propagator_type();
  if (type == kPropagatorTBK) {
    satellite->propagator_tbk()->Step(time_history, position_history, velocity_history);
  } else if (type == kPropagatorSGP4) {
    satellite->propagator_sgp4()->Step(time_history, position_history, velocity_history);
  } else if (type == kPropagatorSDP4) {
    satellite->propagator_sdp4()->Step(time_history, position_history, velocity_history);
  } else if (type == kPropagatorEphemeris) {
    satellite->propagator_ephemeris()->Step(time_history, position_history, velocity_history);
  } else if (type == kPropagatorGPS) {
    satellite->propagator_gps()->Propagate(time_history, position_history, velocity_history);
  }
}

// calculateSatelliteRotationalStates.jl: цель наведения в ITRF (мгновенно).
bool SatelliteTargetPositionITRF(const Simulator& sim, const Satellite& satellite,
                                 const Vec3& pos_geo, Vec3* target, bool* use_nadir) {
  const int mode = satellite.pointing_mode();
  *use_nadir = false;
  if (mode == kPointingSatellite) {
    const int index = sim.FindSatelliteIndex(satellite.pointing_target_id());
    if (index >= 0) {
      *target = sim.satellites[static_cast<std::size_t>(index)]->position_itrf();
    }
  } else if (mode == kPointingPlatform) {
    const int index = sim.FindPlatformIndex(satellite.pointing_target_id());
    if (index >= 0) {
      *target = sim.platforms[static_cast<std::size_t>(index)]->position_itrf();
    }
  } else if (mode == kPointingGroundStation) {
    const int index = sim.FindGroundStationIndex(satellite.pointing_target_id());
    if (index >= 0) {
      *target = sim.ground_stations[static_cast<std::size_t>(index)]->position_itrf();
    }
  } else if (mode == kPointingCoordinates) {
    *target = satellite.pointing_coordinates();
  } else if (mode == kPointingNone) {
    // applyCustomAttitude!: собственная ориентация.
    *use_nadir = true;
  } else {
    // kPointingNadir: цель — точка под спутником.
    *target = GeographicToITRF(Vec3{pos_geo[0], pos_geo[1], 0.0});
  }
  return true;
}

// calculateSatelliteRotationalStates.jl: _compute_satellite_rotation!
void ComputeSatelliteRotation(const Simulator& sim, const Dcm& itrf2gcrf, const DateTime& time,
                              Satellite* satellite) {
  const Vec3 pos_itrf = satellite->position_itrf();
  const Vec3 pos_geo{Deg2Rad(satellite->latitude()), Deg2Rad(satellite->longitude()),
                     satellite->altitude()};
  const Vec3 inertial_vel_itrf = itrf2gcrf.Transposed() * satellite->velocity();

  Vec3 target{};
  Dcm itrf2body = Dcm::Identity();
  Dcm ned2body = Dcm::Identity();
  bool use_custom = false;

  const int mode = satellite->pointing_mode();
  if (mode == kPointingNone) {
    use_custom = true;
    ApplyCustomAttitude(*satellite, time, itrf2gcrf, pos_geo, &itrf2body, &ned2body);
  } else {
    SatelliteTargetPositionITRF(sim, *satellite, pos_geo, &target, &use_custom);
    const Vec3 angles =
        ComputeAttitudePoint(pos_itrf, pos_geo, inertial_vel_itrf, target, &ned2body, &itrf2body);
    *satellite->mutable_attitude() = angles;
  }

  if (use_custom) {
    *satellite->mutable_attitude() = Vec3{0.0, 0.0, 0.0};
  }
  *satellite->mutable_itrf2body_transform() = itrf2body;
  *satellite->mutable_ned2body_transform() = ned2body;
}

// Истории вращений спутников (_compute_satellite_rotational_histories!) —
// см. Simulator::ComputeSatelliteRotationalHistories.

// calculateGimbalStates.jl: getPoseAndSteeringAngles (одна выборка).
struct GimbalPose {
  Vec3 position_itrf;
  Vec3 position_geographic;  // deg, deg, m
  Vec3 attitude;
  Dcm itrf2body = Dcm::Identity();
  Dcm ned2body = Dcm::Identity();
  Vec3 steering_angles;  // az, el (deg)
};

GimbalPose GetPoseAndSteeringAngles(const Vec3& mounting_location, const Vec3& mounting_angles,
                                    const Dcm& parent_itrf2body, const Vec3& parent_position_itrf,
                                    const Dcm& parent_ned2body, const Vec3& target_position_itrf,
                                    int need_to_steer) {
  const double mounting_yaw = Deg2Rad(mounting_angles[0]);
  const double mounting_pitch = Deg2Rad(mounting_angles[1]);
  const double mounting_roll = Deg2Rad(mounting_angles[2]);
  const Dcm dcm_parent2mounting = Ned2BodyTransform(mounting_roll, mounting_pitch, mounting_yaw);

  const Dcm parent_body2itrf = parent_itrf2body.Transposed();
  Vec3 position_itrf = parent_position_itrf + parent_body2itrf * mounting_location;

  const Vec3 pos_geo_sphere = ItrfToGeographicSphere(position_itrf);
  const Vec3 pos_geo{Rad2Deg(pos_geo_sphere[0]), Rad2Deg(pos_geo_sphere[1]), pos_geo_sphere[2]};

  const Dcm itrf2ned = Itrf2NEDTransformLocal(
      Vec3{pos_geo_sphere[0], pos_geo_sphere[1], pos_geo_sphere[2]});

  double az = 0.0;
  double el = 0.0;
  if (need_to_steer == 0) {
    az = 0.0;
    el = 0.0;
  } else if (need_to_steer == -1) {
    az = target_position_itrf[0];
    el = target_position_itrf[1];
  } else {
    const Vec3 rel_pos_itrf = target_position_itrf - position_itrf;
    const Vec3 rel_pos_mounting = dcm_parent2mounting * (parent_itrf2body * rel_pos_itrf);
    const double rel_mag = Norm(rel_pos_mounting);
    el = rel_mag == 0.0
             ? 0.0
             : std::acos(std::clamp(rel_pos_mounting[2] / rel_mag, -1.0, 1.0));
    az = std::atan2(rel_pos_mounting[1], rel_pos_mounting[0]);
  }

  const double saz = std::sin(az);
  const double caz = std::cos(az);
  const double sel = std::sin(el);
  const double cel = std::cos(el);

  Dcm dcm_mounting2body;
  dcm_mounting2body.at(0, 0) = caz * cel;
  dcm_mounting2body.at(0, 1) = saz * cel;
  dcm_mounting2body.at(0, 2) = -sel;
  dcm_mounting2body.at(1, 0) = -saz;
  dcm_mounting2body.at(1, 1) = caz;
  dcm_mounting2body.at(1, 2) = 0.0;
  dcm_mounting2body.at(2, 0) = caz * sel;
  dcm_mounting2body.at(2, 1) = saz * sel;
  dcm_mounting2body.at(2, 2) = cel;

  const Dcm dcm_parent2body = dcm_mounting2body * dcm_parent2mounting;
  // calculateGimbalStates.jl (_impl_getPoseAndSteeringAngles_iteration!):
  // ned2ParentNed = parentNed2Body' * parentItrf2Body * itrf2ned'.
  // ЗАМЕЧАНИЕ: скалярная версия getPoseAndSteeringAngles в Julia использует
  // устаревшую переменную parentBody2Itrf (= parentItrf2Body'), что даёт
  // некорректную цепочку (и литерал SMatrix там же транспонирован); перенесена
  // согласованная версия истории (она же используется для датчиков).
  const Dcm ned2parent_ned =
      parent_ned2body.Transposed() * parent_itrf2body * itrf2ned.Transposed();
  const Dcm ned2body = dcm_parent2body * parent_ned2body * ned2parent_ned;

  const Vec3 x_body{ned2body.at(0, 0), ned2body.at(0, 1), ned2body.at(0, 2)};
  const Vec3 y_body{ned2body.at(1, 0), ned2body.at(1, 1), ned2body.at(1, 2)};
  const Vec3 z_body{ned2body.at(2, 0), ned2body.at(2, 1), ned2body.at(2, 2)};

  const double pitch = -Rad2Deg(std::asin(std::clamp(x_body[2], -1.0, 1.0)));
  constexpr double tol = 1e-6;
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(pitch) > (90.0 - tol)) {
    roll = 0.0;
    yaw = std::atan2(-y_body[0], y_body[1]) * kRad2Deg;
  } else {
    roll = std::atan2(y_body[2], z_body[2]) * kRad2Deg;
    yaw = std::atan2(x_body[1], x_body[0]) * kRad2Deg;
  }

  GimbalPose result;
  result.position_itrf = position_itrf;
  result.position_geographic = pos_geo;
  result.attitude = Vec3{roll, pitch, yaw};
  result.itrf2body = ned2body * itrf2ned;
  result.ned2body = ned2body;
  // Julia: steeringAngles = SVector{2}(az, el); третья компонента не используется
  result.steering_angles = Vec3{Rad2Deg(az), Rad2Deg(el), 0.0};
  return result;
}

// calculateConicalSensorStates.jl: getPositionAndOrientation (одна выборка).
struct MountedPose {
  Vec3 position_itrf;
  Vec3 position_geographic;
  Vec3 attitude;
  Dcm itrf2body = Dcm::Identity();
};

MountedPose GetPositionAndOrientation(const Vec3& mounting_location, const Vec3& mounting_angles,
                                      const Dcm& parent_itrf2body,
                                      const Vec3& parent_position_itrf,
                                      const Dcm& parent_ned2body) {
  const double mounting_yaw = Deg2Rad(mounting_angles[0]);
  const double mounting_pitch = Deg2Rad(mounting_angles[1]);
  const double mounting_roll = Deg2Rad(mounting_angles[2]);
  const Dcm dcm_parent2body = Ned2BodyTransform(mounting_roll, mounting_pitch, mounting_yaw);

  const Vec3 position_itrf =
      parent_position_itrf + parent_itrf2body.Transposed() * mounting_location;
  const Vec3 pos_geo_sphere = ItrfToGeographicSphere(position_itrf);
  const Dcm itrf2ned =
      Itrf2NEDTransformLocal(Vec3{pos_geo_sphere[0], pos_geo_sphere[1], pos_geo_sphere[2]});

  const Dcm ned2parent_ned =
      parent_ned2body.Transposed() * parent_itrf2body * itrf2ned.Transposed();
  const Dcm ned2body = dcm_parent2body * parent_ned2body * ned2parent_ned;

  const Vec3 x_body{ned2body.at(0, 0), ned2body.at(0, 1), ned2body.at(0, 2)};
  const Vec3 y_body{ned2body.at(1, 0), ned2body.at(1, 1), ned2body.at(1, 2)};
  const Vec3 z_body{ned2body.at(2, 0), ned2body.at(2, 1), ned2body.at(2, 2)};

  const double pitch = -Rad2Deg(std::asin(std::clamp(x_body[2], -1.0, 1.0)));
  constexpr double tol = 1e-6;
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(pitch) > (90.0 - tol)) {
    roll = 0.0;
    yaw = std::atan2(-y_body[0], y_body[1]) * kRad2Deg;
  } else {
    roll = std::atan2(y_body[2], z_body[2]) * kRad2Deg;
    yaw = std::atan2(x_body[1], x_body[0]) * kRad2Deg;
  }

  MountedPose result;
  result.position_itrf = position_itrf;
  result.position_geographic =
      Vec3{Rad2Deg(pos_geo_sphere[0]), Rad2Deg(pos_geo_sphere[1]), pos_geo_sphere[2]};
  result.attitude = Vec3{roll, pitch, yaw};
  result.itrf2body = ned2body * itrf2ned;
  return result;
}

// calculateGimbalStates.jl: _compute_target_position_itrf
int ComputeGimbalTarget(const Simulator& sim, const Gimbal& gimbal, double parent_latitude,
                        double parent_longitude, const DateTime& time, Vec3* target) {
  const int mode = gimbal.pointing_mode();
  if (mode == kPointingSatellite) {
    const int index = sim.FindSatelliteIndex(gimbal.pointing_target_id());
    if (index >= 0) {
      *target = sim.satellites[static_cast<std::size_t>(index)]->position_itrf();
    }
    return 1;
  }
  if (mode == kPointingPlatform) {
    const int index = sim.FindPlatformIndex(gimbal.pointing_target_id());
    if (index >= 0) {
      *target = sim.platforms[static_cast<std::size_t>(index)]->position_itrf();
    }
    return 1;
  }
  if (mode == kPointingGroundStation) {
    const int index = sim.FindGroundStationIndex(gimbal.pointing_target_id());
    if (index >= 0) {
      *target = sim.ground_stations[static_cast<std::size_t>(index)]->position_itrf();
    }
    return 1;
  }
  if (mode == kPointingCoordinates) {
    *target = gimbal.pointing_coordinates();
    return 1;
  }
  if (mode == kPointingNadir) {
    *target = GeographicToITRF(Vec3{Deg2Rad(parent_latitude), Deg2Rad(parent_longitude), 0.0});
    return 1;
  }
  if (mode == kPointingTable) {
    const Table& custom_angles = gimbal.custom_angles();
    const std::vector<DateTime>& times = custom_angles.time();
    const std::vector<std::vector<double>>& columns = custom_angles.columns();
    if (times.empty() || columns.size() < 2) {
      *target = Vec3{0.0, 0.0, 0.0};
      return -1;
    }
    // _compute_custom_angles_target: совпадающий момент — прямое значение,
    // иначе линейная интерполяция az/el между соседними строками таблицы.
    double az = 0.0;
    double el = 0.0;
    const auto matched = std::find(times.begin(), times.end(), time);
    if (matched != times.end()) {
      const std::size_t row = static_cast<std::size_t>(matched - times.begin());
      az = columns[0][row];
      el = columns[1][row];
    } else {
      // lower = индекс последнего элемента <= time (1-based в Julia).
      const std::size_t lower =
          static_cast<std::size_t>(std::upper_bound(times.begin(), times.end(), time) - times.begin());
      std::size_t upper = 0;
      for (std::size_t i = 0; i < times.size(); ++i) {
        if (times[i] >= time) {
          upper = i + 1;
          break;
        }
      }
      if (lower == 0 || upper == 0 || lower == upper) {
        const std::size_t row = lower > 0 ? lower - 1 : (upper > 0 ? upper - 1 : 0);
        az = columns[0][row];
        el = columns[1][row];
      } else {
        const std::size_t lo = lower - 1;
        const std::size_t hi = upper - 1;
        const double dt = static_cast<double>(times[hi] - times[lo]) / 1000.0;
        const double frac = dt > 0
                                ? std::clamp(static_cast<double>(time - times[lo]) / 1000.0 / dt, 0.0,
                                             1.0)
                                : 0.0;
        az = columns[0][lo] + frac * (columns[0][hi] - columns[0][lo]);
        el = columns[1][lo] + frac * (columns[1][hi] - columns[1][lo]);
      }
    }
    const double sa = std::sin(Deg2Rad(az));
    const double ca = std::cos(Deg2Rad(az));
    const double se = std::sin(Deg2Rad(el));
    const double ce = std::cos(Deg2Rad(el));
    *target = Vec3{ce * sa, ce * ca, se};
    return -1;
  }
  *target = Vec3{0.0, 0.0, 0.0};
  return 0;
}

struct ParentData {
  Dcm itrf2body = Dcm::Identity();
  Vec3 position_itrf;
  Dcm ned2body = Dcm::Identity();
  double latitude = 0.0;
  double longitude = 0.0;
  Vec3 velocity;
};

bool ResolveParentData(const Simulator& sim, int parent_type, std::int64_t parent_id,
                       ParentData* data) {
  if (parent_type == kSatellite) {
    const int index = sim.FindSatelliteIndex(parent_id);
    if (index < 0) {
      return false;
    }
    const Satellite& parent = *sim.satellites[static_cast<std::size_t>(index)];
    data->itrf2body = parent.itrf2body_transform();
    data->position_itrf = parent.position_itrf();
    data->ned2body = parent.ned2body_transform();
    data->latitude = parent.latitude();
    data->longitude = parent.longitude();
    data->velocity = parent.velocity();
    return true;
  }
  if (parent_type == kPlatform) {
    const int index = sim.FindPlatformIndex(parent_id);
    if (index < 0) {
      return false;
    }
    const Platform& parent = *sim.platforms[static_cast<std::size_t>(index)];
    data->itrf2body = parent.itrf2body_transform();
    data->position_itrf = parent.position_itrf();
    data->ned2body = parent.ned2body_transform();
    data->latitude = parent.latitude();
    data->longitude = parent.longitude();
    data->velocity = parent.velocity();
    return true;
  }
  if (parent_type == kGroundStation) {
    const int index = sim.FindGroundStationIndex(parent_id);
    if (index < 0) {
      return false;
    }
    const GroundStation& parent = *sim.ground_stations[static_cast<std::size_t>(index)];
    data->itrf2body = parent.itrf2body_transform();
    data->position_itrf = parent.position_itrf();
    data->ned2body = parent.ned2body_transform();
    data->latitude = parent.latitude();
    data->longitude = parent.longitude();
    data->velocity = parent.velocity();
    return true;
  }
  if (parent_type == kGimbal) {
    const int index = sim.FindGimbalIndex(parent_id);
    if (index < 0) {
      return false;
    }
    const Gimbal& parent = *sim.gimbals[static_cast<std::size_t>(index)];
    data->itrf2body = parent.states().itrf2body_transform;
    data->position_itrf = parent.states().position_itrf;
    data->ned2body = parent.states().ned2body_transform;
    data->latitude = parent.states().latitude;
    data->longitude = parent.states().longitude;
    data->velocity = parent.states().velocity;
    return true;
  }
  return false;
}

// calculateAccessStates.jl: состояние узла доступа.
struct AccessNode {
  int type = 0;
  int grand_parent_type = 0;
  std::int64_t grand_parent_simulator_id = 0;
  Vec3 position_itrf;
  double altitude = 0.0;
  Dcm itrf2body = Dcm::Identity();
  double max_view_angle = 0.0;
};

Vec3 AdjustSurfacePosition(const Vec3& position_itrf, double altitude) {
  if (std::abs(altitude) <= 1e-3) {
    const double r = Norm(position_itrf);
    if (r > 0.0) {
      return position_itrf + position_itrf * (1e-3 / r);
    }
  }
  return position_itrf;
}

bool IsEarthBlocking(const Vec3& source_position, const Vec3& target_position) {
  const Vec3 d = target_position - source_position;
  const double d_norm = Norm(d);
  if (d_norm < 1e-10) {
    return false;
  }
  const Vec3 d_unit = d * (1.0 / d_norm);
  const double t_min = -Dot(source_position, d_unit);
  if (t_min < 0.0 || t_min > d_norm) {
    return false;
  }
  const Vec3 closest = source_position + d_unit * t_min;
  return Norm(closest) < kEarthEquatorialRadius;
}

std::pair<double, double> RelativeAzimuthElevation(const Vec3& source_itrf,
                                                   const Dcm& source_itrf2body,
                                                   const Vec3& target_itrf) {
  const Vec3 rel = source_itrf2body * (target_itrf - source_itrf);
  const double r = Norm(rel);
  if (r == 0.0) {
    return {0.0, 0.0};
  }
  const double el = Rad2Deg(std::asin(std::clamp(-rel[2] / r, -1.0, 1.0)));
  const double az = Mod360(std::atan2(rel[1], rel[0]) * kRad2Deg);
  return {az, el};
}

// calculateAccessStates.jl: AccessGrandParent.
struct AccessGrandParent {
  int type = 0;
  Vec3 position_itrf;
  double altitude = 0.0;
  Dcm itrf2body = Dcm::Identity();
  double min_elevation_angle = 0.0;
};

// calculateAccessStates.jl: _fill_access_node! — выборка из историй
// (from_history) либо мгновенные состояния (из advance.jl).
AccessNode FillAccessNode(const Simulator& sim, int node_type, std::int64_t id,
                          std::size_t index, bool from_history) {
  AccessNode node;
  node.type = node_type;
  if (node_type == kSatellite) {
    const int position = sim.FindSatelliteIndex(id);
    if (position >= 0) {
      const Satellite& satellite = *sim.satellites[static_cast<std::size_t>(position)];
      node.type = satellite.type();
      node.grand_parent_type = satellite.grand_parent_type();
      node.grand_parent_simulator_id = satellite.grand_parent_simulator_id();
      if (from_history) {
        node.position_itrf = ColumnAt(satellite.position_itrf_history(), index);
        node.altitude = satellite.altitude_history()[index];
        node.itrf2body = satellite.itrf2body_transform_history().At(index);
      } else {
        node.position_itrf = satellite.position_itrf();
        node.altitude = satellite.altitude();
        node.itrf2body = satellite.itrf2body_transform();
      }
    }
  } else if (node_type == kPlatform) {
    const int position = sim.FindPlatformIndex(id);
    if (position >= 0) {
      const Platform& platform = *sim.platforms[static_cast<std::size_t>(position)];
      node.type = platform.type();
      node.grand_parent_type = platform.grand_parent_type();
      node.grand_parent_simulator_id = platform.grand_parent_simulator_id();
      if (from_history) {
        node.position_itrf = ColumnAt(platform.position_itrf_history(), index);
        node.altitude = platform.altitude_history()[index];
        node.itrf2body = platform.itrf2body_transform_history().At(index);
      } else {
        node.position_itrf = platform.position_itrf();
        node.altitude = platform.altitude();
        node.itrf2body = platform.itrf2body_transform();
      }
    }
  } else if (node_type == kGroundStation) {
    const int position = sim.FindGroundStationIndex(id);
    if (position >= 0) {
      const GroundStation& ground_station = *sim.ground_stations[static_cast<std::size_t>(position)];
      node.type = static_cast<int>(ground_station.type());
      node.grand_parent_type = static_cast<int>(ground_station.grand_parent_type());
      node.grand_parent_simulator_id = ground_station.grand_parent_simulator_id();
      if (from_history) {
        node.position_itrf = ColumnAt(ground_station.position_itrf_history(), index);
        node.altitude = ground_station.altitude_history()[index];
        node.itrf2body = ground_station.itrf2body_transform_history().At(index);
      } else {
        node.position_itrf = ground_station.position_itrf();
        node.altitude = ground_station.altitude();
        node.itrf2body = ground_station.itrf2body_transform();
      }
    }
  } else {
    for (const std::shared_ptr<ConicalSensor>& sensor : sim.conical_sensors) {
      if (sensor->id() != id) {
        continue;
      }
      const MountedStates& states = sensor->states();
      node.type = kConicalSensor;
      node.grand_parent_type = sensor->grand_parent_type();
      node.grand_parent_simulator_id = sensor->grand_parent_simulator_id();
      node.max_view_angle = sensor->max_view_angle();
      if (from_history) {
        node.position_itrf = ColumnAt(states.position_itrf_history, index);
        node.altitude = states.altitude_history[index];
        node.itrf2body = states.itrf2body_transform_history.At(index);
      } else {
        node.position_itrf = states.position_itrf;
        node.altitude = states.altitude;
        node.itrf2body = states.itrf2body_transform;
      }
      break;
    }
  }
  return node;
}

// calculateAccessStates.jl: _fill_grand_parent (MinElevationAngle только у НС).
AccessGrandParent FillAccessGrandParent(const Simulator& sim, int grand_parent_type,
                                        std::int64_t grand_parent_id, std::size_t index,
                                        bool from_history) {
  const AccessNode node =
      FillAccessNode(sim, grand_parent_type, grand_parent_id, index, from_history);
  AccessGrandParent grand_parent;
  grand_parent.type = node.type;
  grand_parent.position_itrf = node.position_itrf;
  grand_parent.altitude = node.altitude;
  grand_parent.itrf2body = node.itrf2body;
  if (grand_parent_type == kGroundStation) {
    const int position = sim.FindGroundStationIndex(grand_parent_id);
    if (position >= 0) {
      grand_parent.min_elevation_angle =
          sim.ground_stations[static_cast<std::size_t>(position)]->min_elevation_angle();
    }
  }
  return grand_parent;
}

// calculateAccessStates.jl: _nodes_equal.
bool NodesEqual(const AccessNode& lhs, const AccessNode& rhs) {
  return lhs.type == rhs.type && lhs.grand_parent_type == rhs.grand_parent_type &&
         lhs.grand_parent_simulator_id == rhs.grand_parent_simulator_id &&
         lhs.position_itrf == rhs.position_itrf && lhs.altitude == rhs.altitude &&
         lhs.itrf2body == rhs.itrf2body && lhs.max_view_angle == rhs.max_view_angle;
}

// calculateAccessStates.jl: calculateOneWayAccess.
bool OneWayAccess(const AccessNode& source, const AccessGrandParent& source_grand_parent,
                  const AccessNode& target) {
  if (source_grand_parent.type == kGroundStation) {
    const auto [az, el] = RelativeAzimuthElevation(source_grand_parent.position_itrf,
                                                   source_grand_parent.itrf2body,
                                                   target.position_itrf);
    (void)az;
    if (el < source_grand_parent.min_elevation_angle) {
      return false;
    }
  }

  if (source.type == kConicalSensor) {
    const auto [az, el] =
        RelativeAzimuthElevation(source.position_itrf, source.itrf2body, target.position_itrf);
    const double fov_cone_angle = source.max_view_angle / 2.0;
    const double sel = std::sin(Deg2Rad(el));
    const double cel = std::cos(Deg2Rad(el));
    const double saz = std::sin(Deg2Rad(az));
    const double caz = std::cos(Deg2Rad(az));
    const Vec3 unit_target{cel * caz, cel * saz, -sel};
    const double angle =
        Rad2Deg(std::acos(std::clamp(Dot(unit_target, Vec3{0.0, 0.0, 1.0}), -1.0, 1.0)));
    if (angle > fov_cone_angle) {
      return false;
    }
  }
  return true;
}

// calculateAccessStates.jl: calculateStatus (узлы и родители собраны вызывающим
// кодом: мгновенные состояния либо колонка истории).
bool AccessPairStatus(const AccessNode& source, const AccessNode& target,
                      const AccessGrandParent& source_grand_parent,
                      const AccessGrandParent& target_grand_parent) {
  if (NodesEqual(source, target)) {
    return true;
  }
  if (source.grand_parent_simulator_id == target.grand_parent_simulator_id) {
    return true;
  }
  if (source.position_itrf == target.position_itrf) {
    return true;
  }

  const Vec3 source_position = AdjustSurfacePosition(source.position_itrf, source.altitude);
  const Vec3 target_position = AdjustSurfacePosition(target.position_itrf, target.altitude);

  if (IsEarthBlocking(source_position, target_position)) {
    return false;
  }
  if (!OneWayAccess(source, source_grand_parent, target)) {
    return false;
  }
  if (!OneWayAccess(target, target_grand_parent, source)) {
    return false;
  }
  return true;
}

// calculateAccessStates.jl / calculateLinkStates.jl: правила построения
// интервалов по истории статуса (шаг 1-based в Julia -> 0-based здесь).
void ApplyIntervalRules(bool stat, bool previous_stat, const std::vector<DateTime>& time_history,
                        std::size_t sample, double tolerance_seconds, SimIntervals* intervals,
                        int* num_intervals) {
  if (stat && !previous_stat) {
    *num_intervals += 1;
    intervals->start_time.push_back(time_history[sample]);
    intervals->end_time.push_back(time_history.back());
  } else if (!stat && previous_stat) {
    std::size_t last = static_cast<std::size_t>(*num_intervals - 1);
    intervals->end_time[last] = time_history[sample - 1];
    const double duration =
        static_cast<double>(intervals->end_time[last] - intervals->start_time[last]) / 1000.0;
    if (duration < tolerance_seconds) {
      intervals->start_time.pop_back();
      intervals->end_time.pop_back();
      *num_intervals -= 1;
    }
  }
}

// calculateLinkStates.jl: _calculate_one_way_link_budget.
// Gtx = Grx = 0: конусная модель антенны (Antenna/AntennaPattern) в C++ не
// перенесена — Julia даёт те же значения при AntennaType != 2.
struct LinkBudgetResult {
  bool status = false;
  double eb_no = 0.0;
  double received_isotropic_power = 0.0;
  double power_at_receiver_input = 0.0;
  double tx_eirp = 0.0;
};

LinkBudgetResult OneWayLinkBudget(const Vec3& tx_position_itrf, const Vec3& rx_position_itrf,
                                  const Transmitter& transmitter, const Receiver& receiver) {
  constexpr double kSpeedOfLight = 299792458.0;
  constexpr double kDbmToDbw = -30.0;
  const double k0DbwHz = 10.0 * std::log10(1.380649e-23);

  LinkBudgetResult result;
  const double range = Norm(rx_position_itrf - tx_position_itrf);
  if (range <= 1e-6) {
    return result;
  }
  if (IsEarthBlocking(tx_position_itrf, rx_position_itrf)) {
    return result;
  }

  const double frequency = transmitter.frequency();
  if (frequency <= 0.0) {
    return result;
  }
  const double wavelength = kSpeedOfLight / frequency;

  const double ptx_dbw = transmitter.power() + kDbmToDbw;
  const double eirp_dbw = ptx_dbw;
  const double lfs_db = 20.0 * std::log10(4.0 * M_PI * range / wavelength);

  const double rip_dbw = eirp_dbw - lfs_db;
  const double prx_dbw = rip_dbw;
  const double prx_input_dbw = prx_dbw - receiver.pre_receiver_loss() - receiver.system_loss();

  const double bit_rate = std::max(transmitter.bit_rate(), 1e-30);
  const double ebno_db = prx_input_dbw + receiver.gain_to_noise_temperature_ratio() - k0DbwHz -
                          10.0 * std::log10(bit_rate);

  result.status = ebno_db >= receiver.required_eb_no();
  result.eb_no = ebno_db;
  result.received_isotropic_power = rip_dbw;
  result.power_at_receiver_input = prx_input_dbw;
  result.tx_eirp = eirp_dbw;
  return result;
}

// calculatePlatformRotationalStates.jl: toDCM(conj(q)).
Dcm QuatConjToDCM(const std::array<double, 4>& quat) {
  return QuatToDCM(std::array<double, 4>{quat[0], -quat[1], -quat[2], -quat[3]});
}

// calculatePlatformRotationalStates.jl: _extract_euler_angles (deg) и
// соответствующий код histories в simulate.jl: [roll, pitch, yaw].
Vec3 AttitudeFromNed2Body(const Dcm& ned2body) {
  const double pitch = -Rad2Deg(std::asin(std::clamp(ned2body.at(0, 2), -1.0, 1.0)));
  constexpr double tol = 1e-6;
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(pitch) > (90.0 - tol)) {
    roll = 0.0;
    yaw = std::atan2(-ned2body.at(1, 0), ned2body.at(1, 1)) * kRad2Deg;
  } else {
    roll = std::atan2(ned2body.at(1, 2), ned2body.at(2, 2)) * kRad2Deg;
    yaw = std::atan2(ned2body.at(0, 1), ned2body.at(0, 0)) * kRad2Deg;
  }
  return Vec3{roll, pitch, yaw};
}

// simulate.jl (_compute_*_histories!): источники историй родителя.
struct ParentHistories {
  const Matrix* position_itrf = nullptr;
  const DcmHistory* itrf2body = nullptr;
  const DcmHistory* ned2body = nullptr;
  const Matrix* velocity = nullptr;
  const Matrix* velocity_itrf = nullptr;
  const std::vector<double>* latitude = nullptr;
  const std::vector<double>* longitude = nullptr;
};

bool ResolveSatelliteHistories(const Simulator& sim, std::int64_t parent_id, ParentHistories* out) {
  const int index = sim.FindSatelliteIndex(parent_id);
  if (index < 0) {
    return false;
  }
  const Satellite& parent = *sim.satellites[static_cast<std::size_t>(index)];
  out->position_itrf = &parent.position_itrf_history();
  out->itrf2body = &parent.itrf2body_transform_history();
  out->ned2body = &parent.ned2body_transform_history();
  out->velocity = &parent.velocity_history();
  out->velocity_itrf = &parent.velocity_itrf_history();
  out->latitude = &parent.latitude_history();
  out->longitude = &parent.longitude_history();
  return true;
}

bool ResolvePlatformHistories(const Simulator& sim, std::int64_t parent_id, ParentHistories* out) {
  const int index = sim.FindPlatformIndex(parent_id);
  if (index < 0) {
    return false;
  }
  const Platform& parent = *sim.platforms[static_cast<std::size_t>(index)];
  out->position_itrf = &parent.position_itrf_history();
  out->itrf2body = &parent.itrf2body_transform_history();
  out->ned2body = &parent.ned2body_transform_history();
  out->velocity = &parent.velocity_history();
  out->velocity_itrf = &parent.velocity_itrf_history();
  out->latitude = &parent.latitude_history();
  out->longitude = &parent.longitude_history();
  return true;
}

bool ResolveGroundStationHistories(const Simulator& sim, std::int64_t parent_id,
                                   ParentHistories* out) {
  const int index = sim.FindGroundStationIndex(parent_id);
  if (index < 0) {
    return false;
  }
  const GroundStation& parent = *sim.ground_stations[static_cast<std::size_t>(index)];
  out->position_itrf = &parent.position_itrf_history();
  out->itrf2body = &parent.itrf2body_transform_history();
  out->ned2body = &parent.ned2body_transform_history();
  out->velocity = &parent.velocity_history();
  out->velocity_itrf = &parent.velocity_itrf_history();
  out->latitude = &parent.latitude_history();
  out->longitude = &parent.longitude_history();
  return true;
}

// _compute_gimbal_histories!: 1 -> спутник, 7 -> платформа, иначе НС.
bool ResolveGimbalParentHistories(const Simulator& sim, int parent_type, std::int64_t parent_id,
                                  ParentHistories* out) {
  if (parent_type == kSatellite) {
    return ResolveSatelliteHistories(sim, parent_id, out);
  }
  if (parent_type == kPlatform) {
    return ResolvePlatformHistories(sim, parent_id, out);
  }
  return ResolveGroundStationHistories(sim, parent_id, out);
}

// _compute_conical_sensor_histories!: 1/7/2, иначе гироблок.
bool ResolveMountedParentHistories(const Simulator& sim, int parent_type, std::int64_t parent_id,
                                   ParentHistories* out) {
  if (parent_type == kSatellite) {
    return ResolveSatelliteHistories(sim, parent_id, out);
  }
  if (parent_type == kPlatform) {
    return ResolvePlatformHistories(sim, parent_id, out);
  }
  if (parent_type == kGroundStation) {
    return ResolveGroundStationHistories(sim, parent_id, out);
  }
  const int index = sim.FindGimbalIndex(parent_id);
  if (index < 0) {
    return false;
  }
  const MountedStates& states = sim.gimbals[static_cast<std::size_t>(index)]->states();
  out->position_itrf = &states.position_itrf_history;
  out->itrf2body = &states.itrf2body_transform_history;
  out->ned2body = &states.ned2body_transform_history;
  out->velocity = &states.velocity_history;
  out->velocity_itrf = &states.velocity_itrf_history;
  out->latitude = &states.latitude_history;
  out->longitude = &states.longitude_history;
  return true;
}

// simulate.jl (_get_satellite_target_history / _compute_gimbal_histories! /
// _compute_pointing_direction_history): история цели наведения в ITRF.
void BuildTargetPositionHistory(const Simulator& sim, int pointing_mode, std::int64_t target_id,
                                const Vec3& pointing_coordinates,
                                const std::vector<double>& parent_latitude,
                                const std::vector<double>& parent_longitude,
                                Matrix* target_history) {
  const std::size_t count = target_history->cols();
  if (pointing_mode == kPointingSatellite) {
    const int index = sim.FindSatelliteIndex(target_id);
    if (index >= 0) {
      const Matrix& history = sim.satellites[static_cast<std::size_t>(index)]->position_itrf_history();
      for (std::size_t t = 0; t < count && t < history.cols(); ++t) {
        target_history->SetColumn(t, ColumnAt(history, t));
      }
    }
    return;
  }
  if (pointing_mode == kPointingPlatform) {
    const int index = sim.FindPlatformIndex(target_id);
    if (index >= 0) {
      const Matrix& history = sim.platforms[static_cast<std::size_t>(index)]->position_itrf_history();
      for (std::size_t t = 0; t < count && t < history.cols(); ++t) {
        target_history->SetColumn(t, ColumnAt(history, t));
      }
    }
    return;
  }
  if (pointing_mode == kPointingGroundStation) {
    const int index = sim.FindGroundStationIndex(target_id);
    if (index >= 0) {
      const Matrix& history =
          sim.ground_stations[static_cast<std::size_t>(index)]->position_itrf_history();
      for (std::size_t t = 0; t < count && t < history.cols(); ++t) {
        target_history->SetColumn(t, ColumnAt(history, t));
      }
    }
    return;
  }
  if (pointing_mode == kPointingCoordinates) {
    for (std::size_t t = 0; t < count; ++t) {
      target_history->SetColumn(t, pointing_coordinates);
    }
    return;
  }
  if (pointing_mode == kPointingNone || pointing_mode == kPointingTable) {
    return;  // zeros: цель не используется
  }
  for (std::size_t t = 0; t < count; ++t) {
    const double latitude = t < parent_latitude.size() ? parent_latitude[t] : 0.0;
    const double longitude = t < parent_longitude.size() ? parent_longitude[t] : 0.0;
    target_history->SetColumn(
        t, GeographicToITRF(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), 0.0}));
  }
}

// az = mod(atan(y, x), 2*pi) * 180/pi с нормализацией в (-180, 180]
// (simulate.jl: _compute_pointing_direction_history).
double PointingAzimuthHistoryConvention(double x, double y) {
  double az = std::atan2(y, x) * kRad2Deg;
  if (az > 180.0 || az <= -180.0) {
    az = Mod360(az);
    if (az > 180.0) {
      az -= 360.0;
    }
  }
  if (std::isnan(az)) {
    az = 0.0;
  }
  return az;
}

// calculateFieldOfViewStates.jl: _rodriguez! (поворот v вокруг k на theta).
void Rodriguez(Vec3* out, const Vec3& v, const Vec3& k, double theta) {
  const double st = std::sin(theta);
  const double ct = std::cos(theta);
  const double dot_kv = Dot(k, v);
  const double one_minus_ct = 1.0 - ct;
  const Vec3 cross_kv = Cross(k, v);
  *out = v * ct + cross_kv * st + k * (dot_kv * one_minus_ct);
}

// calculateFieldOfViewStates.jl: _check_ellipsoid_intersection.
bool CheckEllipsoidIntersection(double a, double b, double c, double x, double y, double z) {
  const double a2 = a * a;
  const double b2 = b * b;
  const double c2 = c * c;
  const double ra2 = kEarthRa2;
  const double rb2 = kEarthRb2;
  const double ra4 = kEarthRa4;

  const double lhs = ra2 * a2 * z * z + ra2 * b2 * z * z + ra2 * c2 * x * x + ra2 * c2 * y * y +
                     rb2 * a2 * y * y + rb2 * b2 * x * x;
  const double rhs = ra4 * c2 + ra2 * rb2 * a2 + ra2 * rb2 * b2 +
                     2.0 * x * z * ra2 * a * c + 2.0 * y * z * ra2 * b * c +
                     2.0 * x * y * rb2 * a * b;
  return lhs <= rhs;
}

// calculateFieldOfViewStates.jl: _compute_lambda (-1 — нет пересечения).
double ComputeLambda(double a, double b, double c, double x, double y, double z) {
  const double a2 = a * a;
  const double b2 = b * b;
  const double c2 = c * c;
  const double ra2 = kEarthRa2;
  const double rb2 = kEarthRb2;
  const double ra4 = kEarthRa4;
  const double rp = kEarthPolarRadius;

  const double disc = ra4 * c2 + ra2 * rb2 * a2 + ra2 * rb2 * b2 - ra2 * a2 * z * z +
                      2.0 * ra2 * a * c * x * z - ra2 * b2 * z * z + 2.0 * ra2 * b * c * y * z -
                      ra2 * c2 * x * x - ra2 * c2 * y * y - rb2 * a2 * y * y +
                      2.0 * rb2 * a * b * x * y - rb2 * b2 * x * x;
  if (disc < 0.0) {
    return -1.0;
  }
  const double sqrt_disc = std::sqrt(disc);
  const double denom = ra2 * c2 + rb2 * a2 + rb2 * b2;

  const double lambda1 = (-rp * sqrt_disc + rb2 * a * x + rb2 * b * y + ra2 * c * z) / denom;
  const double lambda2 = (rp * sqrt_disc + rb2 * a * x + rb2 * b * y + ra2 * c * z) / denom;

  if (lambda1 > 0.0 && lambda2 > 0.0) {
    return std::min(lambda1, lambda2);
  }
  if (lambda1 > 0.0) {
    return lambda1;
  }
  if (lambda2 > 0.0) {
    return lambda2;
  }
  return -1.0;
}

// calculateFieldOfViewStates.jl: calculateContour! (ориентация из истории
// отношения) + _find_nan_groups/getContour: контур конуса (num x 3, ITRF) и
// статус FOV по лучам конуса.
// Точки контура, не имеющие пересечения с Землёй, остаются NaN (функции
// достраивания контура — _recalculate_full_contour!/…_edge_…/…_nan_group! —
// в C++ не перенесены).
// orientation = (roll, pitch, yaw) рад, как в impl_getContour.
bool FovContour(const Vec3& position_gcrf, const Vec3& pos_geo, const Dcm& gcrf2itrf,
                double cone_half_angle, const Vec3& orientation, int num_contour_points,
                Matrix* contour) {
  const std::size_t num = static_cast<std::size_t>(num_contour_points);
  const double nan_value = std::numeric_limits<double>::quiet_NaN();
  const auto fill_contour = [contour, num, nan_value]() {
    if (contour == nullptr) {
      return;
    }
    for (std::size_t i = 0; i < num && i < contour->rows(); ++i) {
      for (std::size_t j = 0; j < 3 && j < contour->cols(); ++j) {
        contour->at(i, j) = nan_value;
      }
    }
  };

  fill_contour();
  if (pos_geo[2] <= 0.0) {
    return false;
  }
  const Vec3 pos_itrf = gcrf2itrf * position_gcrf;
  const Dcm itrf2ned = Itrf2NEDTransformLocal(pos_geo);

  const double yaw = orientation[2];
  const double roll = orientation[0];
  const double pitch = orientation[1];
  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);
  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);
  const double sr = std::sin(roll);
  const double cr = std::cos(roll);

  // impl_getContour: zAxisDir из attitude -> (roll_new = 0, pitch_new, yaw_new).
  const Vec3 z_axis_dir{sy * sr + cy * sp * cr, -cy * sr + sy * sp * cr, cp * cr};
  const double pitch_new = -std::asin(std::clamp(z_axis_dir[2], -1.0, 1.0));
  const double yaw_new =
      std::abs(pitch_new) > (M_PI / 2.0 - 1e-6) ? 0.0 : std::atan2(z_axis_dir[1], z_axis_dir[0]);

  const double pitch_slant = pitch_new + cone_half_angle;
  Vec3 slant{std::cos(pitch_slant) * std::cos(yaw_new), std::cos(pitch_slant) * std::sin(yaw_new),
             -std::sin(pitch_slant)};
  Vec3 direction{std::cos(pitch_new) * std::cos(yaw_new),
                 std::cos(pitch_new) * std::sin(yaw_new), -std::sin(pitch_new)};
  slant = itrf2ned.Transposed() * slant;
  direction = itrf2ned.Transposed() * direction;

  int hits = 0;
  for (int idx = 0; idx < num_contour_points; ++idx) {
    const double theta = 2.0 * M_PI * static_cast<double>(idx) / static_cast<double>(num_contour_points);
    Vec3 slant_rotated;
    Rodriguez(&slant_rotated, slant, direction, theta);
    if (CheckEllipsoidIntersection(slant_rotated[0], slant_rotated[1], slant_rotated[2],
                                   pos_itrf[0], pos_itrf[1], pos_itrf[2])) {
      const double lambda = ComputeLambda(slant_rotated[0], slant_rotated[1], slant_rotated[2],
                                          pos_itrf[0], pos_itrf[1], pos_itrf[2]);
      if (lambda > 0.0) {
        // calculateContour!: contours[idx, :] = posITRF + lambda * slantRotated
        if (contour != nullptr && static_cast<std::size_t>(idx) < contour->rows()) {
          const Vec3 point = pos_itrf + slant_rotated * lambda;
          contour->at(static_cast<std::size_t>(idx), 0) = point[0];
          contour->at(static_cast<std::size_t>(idx), 1) = point[1];
          contour->at(static_cast<std::size_t>(idx), 2) = point[2];
        }
        ++hits;
      }
    }
  }

  // getContour: nanGroups пуст -> true; все лучи NaN -> ang < coneHalfAngle;
  // частичные группы -> true.
  if (hits == 0) {
    const double cosine_ang =
        std::clamp(-Dot(direction, pos_itrf) / std::max(Norm(pos_itrf), 1e-9), -1.0, 1.0);
    return std::acos(cosine_ang) < cone_half_angle;
  }
  return true;
}

// impl_getContour: orientation из истории отношения (deg).
Vec3 FovOrientationFromAttitude(const Vec3& attitude_deg) {
  const double roll = Deg2Rad(attitude_deg[0]);
  const double pitch = Deg2Rad(attitude_deg[1]);
  const double yaw = Deg2Rad(attitude_deg[2]);
  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);
  const double sr = std::sin(roll);
  const double cr = std::cos(roll);
  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);

  const Vec3 z_axis_dir{sy * sr + cy * sp * cr, -cy * sr + sy * sp * cr, cp * cr};
  const double pitch_new = -std::asin(std::clamp(z_axis_dir[2], -1.0, 1.0));
  const double yaw_new =
      std::abs(pitch_new) > (M_PI / 2.0 - 1e-6) ? 0.0 : std::atan2(z_axis_dir[1], z_axis_dir[0]);
  return Vec3{0.0, pitch_new, yaw_new};
}

// Численный пропагатор (PropagatorType = 7). В Julia — OrdinaryDiffEq с
// EGM2008 (120) и атмосферой по таблицам аэрометрии; файлы данных недоступны,
// поэтому перенесён RK4 в GCRF: центральный член + J2 (гравитация вычисляется
// в ITRF, как в so_numericalpropagator.jl).
inline constexpr double kEarthJ2 = 1.08262668e-3;
constexpr double kNumericalMaxStepSeconds = 30.0;

void NumericalAccelerationItrf(const Vec3& position_itrf, Vec3* acceleration_itrf) {
  const double r2 = SquaredNorm(position_itrf);
  const double r = std::sqrt(r2);
  const double inv_r3 = 1.0 / (r2 * r);
  const double z2 = position_itrf[2] * position_itrf[2];
  const double common = 1.0 - 5.0 * z2 / r2;
  const double j2_factor = -1.5 * kEarthJ2 * kMuEarth * kEarthRa2 / (r2 * r2 * r);
  *acceleration_itrf =
      position_itrf * (-kMuEarth * inv_r3) +
      Vec3{position_itrf[0] * common, position_itrf[1] * common, position_itrf[2] * (3.0 - common)} *
          j2_factor;
}

void NumericalDerivative(const Dcm& itrf2gcrf, const Vec3& position, const Vec3& velocity,
                         Vec3* d_position, Vec3* d_velocity) {
  *d_position = velocity;
  Vec3 acceleration_itrf{};
  NumericalAccelerationItrf(itrf2gcrf.Transposed() * position, &acceleration_itrf);
  *d_velocity = itrf2gcrf * acceleration_itrf;
}

void NumericalRk4Step(Vec3* position, Vec3* velocity, const Dcm& itrf2gcrf, double dt) {
  Vec3 k1_pos, k1_vel, k2_pos, k2_vel, k3_pos, k3_vel, k4_pos, k4_vel;
  NumericalDerivative(itrf2gcrf, *position, *velocity, &k1_pos, &k1_vel);
  NumericalDerivative(itrf2gcrf, *position + k1_pos * (0.5 * dt), *velocity + k1_vel * (0.5 * dt),
                      &k2_pos, &k2_vel);
  NumericalDerivative(itrf2gcrf, *position + k2_pos * (0.5 * dt), *velocity + k2_vel * (0.5 * dt),
                      &k3_pos, &k3_vel);
  NumericalDerivative(itrf2gcrf, *position + k3_pos * dt, *velocity + k3_vel * dt, &k4_pos, &k4_vel);
  *position = *position + (k1_pos + 2.0 * (k2_pos + k3_pos) + k4_pos) * (dt / 6.0);
  *velocity = *velocity + (k1_vel + 2.0 * (k2_vel + k3_vel) + k4_vel) * (dt / 6.0);
}

// Интегрирование из текущего состояния на span секунд (span < 0 не
// поддерживается: шаг сетки и календарь монотонны). itrf2gcrf_at получает долю
// шага [0, 1) для вычисления матрицы вращения на промежуточном моменте.
void IntegrateNumerical(Vec3* position, Vec3* velocity, double span_seconds,
                        const std::function<Dcm(double)>& itrf2gcrf_at) {
  if (span_seconds <= 0.0) {
    return;
  }
  const int steps = static_cast<int>(span_seconds / kNumericalMaxStepSeconds) + 1;
  const double dt = span_seconds / static_cast<double>(steps);
  for (int step = 0; step < steps; ++step) {
    const Dcm itrf2gcrf =
        itrf2gcrf_at(static_cast<double>(step) / static_cast<double>(steps));
    NumericalRk4Step(position, velocity, itrf2gcrf, dt);
  }
}

}  // namespace

// === Истории состояний ===

void Simulator::CalculateSatelliteTranslationalStateHistory() {
  const int n = num_time_samples;
  const Matrix omega_itrf_history = ComputeOmegaITRFHistory(itrf2tirf_transform_history);

  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    const int type = satellite->propagator_type();
    if (type == kPropagatorInitialState) {
      // calculateSatelliteTranslationalStateHistory.jl:
      // _advance_numerical_propagators_history! — интегрирование от эпохи
      // (StartTime) по всей сетке времени (RK4, см. шапку файла).
      Matrix position_history(3, static_cast<std::size_t>(n));
      Matrix velocity_history(3, static_cast<std::size_t>(n));
      Vec3 position = satellite->epoch_position();
      Vec3 velocity = satellite->epoch_velocity();
      for (int t = 0; t < n; ++t) {
        const std::size_t index = static_cast<std::size_t>(t);
        if (t > 0) {
          const double span_seconds =
              static_cast<double>(time_history[index] - time_history[index - 1]) / 1000.0;
          IntegrateNumerical(&position, &velocity, span_seconds, [&](double fraction) {
            const DateTime step_time =
                time_history[index - 1] +
                static_cast<std::int64_t>(span_seconds * 1000.0 * fraction);
            return ItrfToGCRFTransform(step_time, 0.0, cip_tables).itrf2gcrf;
          });
        }
        SetColumn(&position_history, index, position);
        SetColumn(&velocity_history, index, velocity);
      }

      Matrix position_itrf_history(3, static_cast<std::size_t>(n));
      Matrix velocity_itrf_history(3, static_cast<std::size_t>(n));
      TransformStatesHistory(position_itrf_history, velocity_itrf_history, position_history,
                             velocity_history, itrf2gcrf_transform_history, n,
                             Rotation::kTranspose, &omega_itrf_history, nullptr, 1);

      const Matrix geographic = ITRFToGeographic(position_itrf_history);
      for (int t = 0; t < n; ++t) {
        if (geographic.at(2, static_cast<std::size_t>(t)) < 0.0) {
          throw ScenarioError(
              "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory "
              "satellite with ID " +
              std::to_string(satellite->id()));
        }
      }

      *satellite->mutable_position_history() = position_history;
      *satellite->mutable_velocity_history() = velocity_history;
      *satellite->mutable_position_itrf_history() = position_itrf_history;
      *satellite->mutable_velocity_itrf_history() = velocity_itrf_history;

      EnsureHistoryLength(satellite->mutable_latitude_history(), static_cast<std::size_t>(n));
      EnsureHistoryLength(satellite->mutable_longitude_history(), static_cast<std::size_t>(n));
      EnsureHistoryLength(satellite->mutable_altitude_history(), static_cast<std::size_t>(n));
      for (int t = 0; t < n; ++t) {
        const std::size_t index = static_cast<std::size_t>(t);
        satellite->mutable_latitude_history()->at(index) = geographic.at(0, index) * kRad2Deg;
        satellite->mutable_longitude_history()->at(index) = geographic.at(1, index) * kRad2Deg;
        satellite->mutable_altitude_history()->at(index) = geographic.at(2, index);
      }
      continue;
    }
    if (type == kPropagatorNone) {
      continue;
    }

    // calculateSatelliteTranslationalStateHistory.jl: _step_single_satellite_history!
    Matrix position_history(3, static_cast<std::size_t>(n));
    Matrix velocity_history(3, static_cast<std::size_t>(n));
    Matrix position_itrf_history(3, static_cast<std::size_t>(n));
    Matrix velocity_itrf_history(3, static_cast<std::size_t>(n));

    if (type == kPropagatorTBK || type == kPropagatorEphemeris) {
      StepSatelliteAnalytical(satellite.get(), time_history, &position_history, &velocity_history);
      TransformStatesHistory(position_itrf_history, velocity_itrf_history, position_history,
                             velocity_history, itrf2gcrf_transform_history, n,
                             Rotation::kTranspose, &omega_itrf_history, nullptr, 1);
    } else if (type == kPropagatorSGP4 || type == kPropagatorSDP4) {
      Matrix pos_prop(3, static_cast<std::size_t>(n));
      Matrix vel_prop(3, static_cast<std::size_t>(n));
      try {
        StepSatelliteAnalytical(satellite.get(), time_history, &pos_prop, &vel_prop);
      } catch (...) {
        throw ScenarioError("shared_orbit:orbitPropagator:SGP4PropagationFailedInScenario " +
                            std::to_string(satellite->id()) +
                            (type == kPropagatorSGP4 ? " SGP4" : " SDP4"));
      }
      Matrix inertial_vel_itrf(3, static_cast<std::size_t>(n));
      TransformStatesHistoryTEME(position_itrf_history, inertial_vel_itrf, pos_prop, vel_prop,
                                 time_history, n);
      TransformStatesHistory(position_history, velocity_history, position_itrf_history,
                             inertial_vel_itrf, itrf2gcrf_transform_history, n, Rotation::kDirect,
                             nullptr, nullptr, 1);
      AddOmegaCrossITRF(velocity_itrf_history, inertial_vel_itrf, omega_itrf_history,
                        position_itrf_history, n, -1);
    } else if (type == kPropagatorGPS) {
      Matrix pos_itrf(3, static_cast<std::size_t>(n));
      Matrix vel_itrf(3, static_cast<std::size_t>(n));
      StepSatelliteAnalytical(satellite.get(), time_history, &pos_itrf, &vel_itrf);
      position_itrf_history = pos_itrf;
      velocity_itrf_history = vel_itrf;

      Matrix inertial_vel_itrf(3, static_cast<std::size_t>(n));
      AddOmegaCrossITRF(inertial_vel_itrf, velocity_itrf_history, omega_itrf_history,
                        position_itrf_history, n, 1);
      TransformStatesHistory(position_history, velocity_history, position_itrf_history,
                             inertial_vel_itrf, itrf2gcrf_transform_history, n, Rotation::kDirect,
                             nullptr, nullptr, 1);
    } else if (type == kPropagatorTrajectory) {
      continue;
    }

    const Matrix geographic = ITRFToGeographic(position_itrf_history);
    for (int t = 0; t < n; ++t) {
      if (geographic.at(2, static_cast<std::size_t>(t)) < 0.0) {
        const std::string message =
            type == kPropagatorEphemeris
                ? "shared_orbit:orbitPropagator:EphemerisSimulationEarthCollisionTrajectory"
                : "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory";
        throw ScenarioError(message + " satellite with ID " + std::to_string(satellite->id()));
      }
    }

    *satellite->mutable_position_history() = position_history;
    *satellite->mutable_velocity_history() = velocity_history;
    *satellite->mutable_position_itrf_history() = position_itrf_history;
    *satellite->mutable_velocity_itrf_history() = velocity_itrf_history;

    EnsureHistoryLength(satellite->mutable_latitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(satellite->mutable_longitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(satellite->mutable_altitude_history(), static_cast<std::size_t>(n));
    for (int t = 0; t < n; ++t) {
      const std::size_t index = static_cast<std::size_t>(t);
      satellite->mutable_latitude_history()->at(index) = geographic.at(0, index) * kRad2Deg;
      satellite->mutable_longitude_history()->at(index) = geographic.at(1, index) * kRad2Deg;
      satellite->mutable_altitude_history()->at(index) = geographic.at(2, index);
    }
  }
}

void Simulator::CalculatePlatformTranslationalStateHistory() {
  const int n = num_time_samples;
  const Matrix omega_itrf_history = ComputeOmegaITRFHistory(itrf2tirf_transform_history);

  for (const std::shared_ptr<Platform>& platform : platforms) {
    Matrix geographic_position(3, static_cast<std::size_t>(n));
    Matrix geographic_velocity(3, static_cast<std::size_t>(n));
    platform->propagator_trajectory()->Step(time_history, &geographic_position,
                                            &geographic_velocity);

    for (int t = 0; t < n; ++t) {
      if (geographic_position.at(2, static_cast<std::size_t>(t)) < 0.0) {
        throw ScenarioError(
            "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory platform "
            "with ID " +
            std::to_string(platform->id()));
      }
    }

    const Matrix position_itrf_history = GeographicToITRF(geographic_position);
    Matrix position_history(3, static_cast<std::size_t>(n));
    Matrix velocity_history(3, static_cast<std::size_t>(n));
    Matrix inertial_velocity_itrf(3, static_cast<std::size_t>(n));

    AddOmegaCrossITRF(inertial_velocity_itrf, geographic_velocity, omega_itrf_history,
                      position_itrf_history, n, 1);
    TransformVectorsHistory(position_history, position_itrf_history, itrf2gcrf_transform_history, n,
                            Rotation::kDirect);
    TransformVectorsHistory(velocity_history, inertial_velocity_itrf, itrf2gcrf_transform_history,
                            n, Rotation::kDirect);

    *platform->mutable_position_history() = position_history;
    *platform->mutable_velocity_history() = velocity_history;
    *platform->mutable_position_itrf_history() = position_itrf_history;
    *platform->mutable_velocity_itrf_history() = geographic_velocity;

    EnsureHistoryLength(platform->mutable_latitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(platform->mutable_longitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(platform->mutable_altitude_history(), static_cast<std::size_t>(n));
    for (int t = 0; t < n; ++t) {
      const std::size_t index = static_cast<std::size_t>(t);
      platform->mutable_latitude_history()->at(index) =
          Rad2Deg(geographic_position.at(0, index));
      platform->mutable_longitude_history()->at(index) =
          Rad2Deg(geographic_position.at(1, index));
      platform->mutable_altitude_history()->at(index) = geographic_position.at(2, index);
    }
  }
}

void Simulator::CalculateGroundStationStateHistory() {
  const int n = num_time_samples;
  const Matrix omega_itrf_history = ComputeOmegaITRFHistory(itrf2tirf_transform_history);

  for (const std::shared_ptr<GroundStation>& ground_station : ground_stations) {
    const double latitude = ground_station->latitude();
    const double longitude = ground_station->longitude();
    const double altitude = ground_station->altitude();
    const Vec3 position_itrf =
        GeographicToITRF(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), altitude});

    const Dcm itrf2ned =
        Itrf2NEDTransformLocal(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), 0.0});
    ground_station->set_itrf2body_transform(itrf2ned);
    ground_station->set_position_itrf(position_itrf);

    ground_station->set_position_itrf_history(
        Matrix::Zeros(3, static_cast<std::size_t>(n)));
    Matrix position_history = Matrix::Zeros(3, static_cast<std::size_t>(n));
    Matrix velocity_history = Matrix::Zeros(3, static_cast<std::size_t>(n));

    for (int t = 0; t < n; ++t) {
      const std::size_t index = static_cast<std::size_t>(t);
      ground_station->mutable_position_itrf_history()->at(0, index) = position_itrf[0];
      ground_station->mutable_position_itrf_history()->at(1, index) = position_itrf[1];
      ground_station->mutable_position_itrf_history()->at(2, index) = position_itrf[2];

      const Dcm transform = itrf2gcrf_transform_history.At(index);
      SetColumn(&position_history, index, transform * position_itrf);

      const Vec3 omega_itrf{omega_itrf_history.at(0, index), omega_itrf_history.at(1, index),
                            omega_itrf_history.at(2, index)};
      SetColumn(&velocity_history, index, transform * Cross(omega_itrf, position_itrf));
    }

    EnsureHistoryLength(ground_station->mutable_latitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(ground_station->mutable_longitude_history(), static_cast<std::size_t>(n));
    EnsureHistoryLength(ground_station->mutable_altitude_history(), static_cast<std::size_t>(n));
    for (int t = 0; t < n; ++t) {
      ground_station->mutable_latitude_history()->at(static_cast<std::size_t>(t)) = latitude;
      ground_station->mutable_longitude_history()->at(static_cast<std::size_t>(t)) = longitude;
      ground_station->mutable_altitude_history()->at(static_cast<std::size_t>(t)) = altitude;
    }

    *ground_station->mutable_position_history() = position_history;
    *ground_station->mutable_velocity_history() = velocity_history;
    *ground_station->mutable_velocity_itrf_history() = Matrix::Zeros(3, static_cast<std::size_t>(n));
    *ground_station->mutable_attitude_history() = Matrix::Zeros(3, static_cast<std::size_t>(n));
    ground_station->mutable_itrf2body_transform_history()->Resize(static_cast<std::size_t>(n));
    ground_station->mutable_ned2body_transform_history()->Resize(static_cast<std::size_t>(n));
    for (int t = 0; t < n; ++t) {
      ground_station->mutable_itrf2body_transform_history()->SetAt(static_cast<std::size_t>(t),
                                                                   itrf2ned);
      ground_station->mutable_ned2body_transform_history()->SetAt(
          static_cast<std::size_t>(t), ground_station->ned2body_transform());
    }
  }
}

void Simulator::ResetRotationalHistories() {
  const std::size_t n = static_cast<std::size_t>(num_time_samples);
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    satellite->mutable_attitude_history()->Resize(3, n);
    satellite->mutable_itrf2body_transform_history()->Resize(n);
    satellite->mutable_ned2body_transform_history()->Resize(n);
  }
  for (const std::shared_ptr<Platform>& platform : platforms) {
    platform->mutable_attitude_history()->Resize(3, n);
    platform->mutable_itrf2body_transform_history()->Resize(n);
    platform->mutable_ned2body_transform_history()->Resize(n);
  }
  const auto reset_mounted = [&](MountedStates* states, bool with_ned2body,
                                 bool with_pointing) {
    states->position_history = Matrix::Zeros(3, n);
    states->position_itrf_history = Matrix::Zeros(3, n);
    states->velocity_history = Matrix::Zeros(3, n);
    states->velocity_itrf_history = Matrix::Zeros(3, n);
    states->attitude_history = Matrix::Zeros(3, n);
    states->itrf2body_transform_history.Resize(n);
    if (with_ned2body) {
      states->ned2body_transform_history.Resize(n);
    }
    if (with_pointing) {
      states->pointing_direction_history = Matrix::Zeros(2, n);
    }
    EnsureHistoryLength(&states->latitude_history, n);
    EnsureHistoryLength(&states->longitude_history, n);
    EnsureHistoryLength(&states->altitude_history, n);
  };
  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    reset_mounted(&gimbal->states(), true, false);
    EnsureHistoryLength(gimbal->mutable_gimbal_azimuth_history(), n);
    EnsureHistoryLength(gimbal->mutable_gimbal_elevation_history(), n);
  }
  for (const std::shared_ptr<ConicalSensor>& sensor : conical_sensors) {
    reset_mounted(&sensor->states(), false, false);
  }
  for (const std::shared_ptr<Transmitter>& transmitter : transmitters) {
    reset_mounted(&transmitter->states(), false, true);
  }
  for (const std::shared_ptr<Receiver>& receiver : receivers) {
    reset_mounted(&receiver->states(), false, true);
  }
  for (const std::shared_ptr<Access>& access : accesses) {
    access->status_history().assign(static_cast<std::size_t>(n), false);
  }
  for (const std::shared_ptr<Link>& link : links) {
    link->status_history().assign(static_cast<std::size_t>(n), false);
    link->eb_no_history.assign(static_cast<std::size_t>(n), 0.0);
    link->tx_eirp_history.assign(static_cast<std::size_t>(n), 0.0);
    link->received_isotropic_power_history.assign(static_cast<std::size_t>(n), 0.0);
    link->power_at_receiver_input_history.assign(static_cast<std::size_t>(n), 0.0);
  }
  for (const std::shared_ptr<FieldOfView>& field_of_view : fields_of_view) {
    field_of_view->status_history().assign(static_cast<std::size_t>(n), false);
    // _reset_field_of_view_histories!: ContourHistory = zeros(num, 3, n)
    field_of_view->contour_history().assign(
        static_cast<std::size_t>(n),
        Matrix::Zeros(static_cast<std::size_t>(field_of_view->num_contour_points()), 3));
  }
  for (const std::shared_ptr<Eclipse>& eclipse : eclipses) {
    eclipse->earth_status_history().assign(static_cast<std::size_t>(n), 0.0);
    eclipse->lunar_status_history().assign(static_cast<std::size_t>(n), 0.0);
    eclipse->earth_eclipse_type_history().assign(static_cast<std::size_t>(n), EclipseType::kUmbra);
    eclipse->lunar_eclipse_type_history().assign(static_cast<std::size_t>(n), EclipseType::kUmbra);
  }
}

// calculateSatelliteRotationalStates.jl: _compute_satellite_rotational_histories!
void Simulator::ComputeSatelliteRotationalHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    Matrix* attitude_history = satellite->mutable_attitude_history();
    DcmHistory* itrf2body_history = satellite->mutable_itrf2body_transform_history();
    DcmHistory* ned2body_history = satellite->mutable_ned2body_transform_history();

    const int pointing_mode = satellite->pointing_mode();
    Matrix target_history = Matrix::Zeros(3, count);
    if (pointing_mode != kPointingNone && pointing_mode != kPointingTable) {
      BuildTargetPositionHistory(*this, pointing_mode, satellite->pointing_target_id(),
                                 satellite->pointing_coordinates(), satellite->latitude_history(),
                                 satellite->longitude_history(), &target_history);
    }

    for (std::size_t t = 0; t < count; ++t) {
      const Vec3 pos_itrf = ColumnAt(satellite->position_itrf_history(), t);
      const Vec3 pos_geo{Deg2Rad(satellite->latitude_history()[t]),
                         Deg2Rad(satellite->longitude_history()[t]),
                         satellite->altitude_history()[t]};
      // satInertialVelocityITRFHistory = itrf2gcrfTransforms' * VelocityHistory
      const Vec3 inertial_vel_itrf = itrf2gcrf_transform_history.At(t).Transposed() *
                                     ColumnAt(satellite->velocity_history(), t);

      Dcm itrf2body = Dcm::Identity();
      Dcm ned2body = Dcm::Identity();
      Vec3 angles{0.0, 0.0, 0.0};

      if (pointing_mode == kPointingNone || pointing_mode == kPointingTable) {
        // simulate.jl (_compute_custom_attitude_history): таблица CustomAttitude
        // в Julia — заглушка (_prepare_custom_attitude_data всегда возвращает
        // CoordFrame2body = I), поэтому ориентация определяется только системой
        // координат CustomAttitudeCoordFrame.
        const std::string& coord_frame = satellite->custom_attitude_coord_frame();
        if (coord_frame == "inertial") {
          itrf2body = Dcm::Zeros();
          ned2body = Dcm::Zeros();
        } else if (coord_frame == "ecef") {
          itrf2body = Dcm::Identity();
          ned2body = Dcm::Zeros();
        } else {
          itrf2body = Dcm::Zeros();
          ned2body = Dcm::Identity();
        }
        // roll/pitch/yaw из ned2BodyTransformHistory (как в simulate.jl)
        angles = AttitudeFromNed2Body(ned2body);
      } else {
        angles = ComputeAttitudePoint(pos_itrf, pos_geo, inertial_vel_itrf,
                                      ColumnAt(target_history, t), &ned2body, &itrf2body);
      }

      attitude_history->at(0, t) = angles[0];
      attitude_history->at(1, t) = angles[1];
      attitude_history->at(2, t) = angles[2];
      itrf2body_history->SetAt(t, itrf2body);
      ned2body_history->SetAt(t, ned2body);
    }
  }
}

// simulate.jl: _compute_platform_rotational_histories! (ned2body =
// toDCM(conj(q)), itrf2body = ned2body * itrf2ned).
void Simulator::ComputePlatformRotationalHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Platform>& platform : platforms) {
    Trajectory* trajectory = platform->propagator_trajectory();
    if (trajectory == nullptr) {
      continue;
    }

    Matrix* attitude_history = platform->mutable_attitude_history();
    DcmHistory* itrf2body_history = platform->mutable_itrf2body_transform_history();
    DcmHistory* ned2body_history = platform->mutable_ned2body_transform_history();

    for (std::size_t t = 0; t < count; ++t) {
      const std::array<double, 4> quat = trajectory->AttitudeAt(time_history[t]);
      const Dcm ned2body = QuatConjToDCM(quat);
      const Vec3 pos_geo{Deg2Rad(platform->latitude_history()[t]),
                         Deg2Rad(platform->longitude_history()[t]),
                         platform->altitude_history()[t]};
      const Dcm itrf2ned = Itrf2NEDTransformLocal(pos_geo);
      const Dcm itrf2body = ned2body * itrf2ned;

      const Vec3 angles = AttitudeFromNed2Body(ned2body);
      attitude_history->at(0, t) = angles[0];
      attitude_history->at(1, t) = angles[1];
      attitude_history->at(2, t) = angles[2];
      itrf2body_history->SetAt(t, itrf2body);
      ned2body_history->SetAt(t, ned2body);
    }
  }
}

// simulate.jl: _compute_gimbal_histories!
void Simulator::ComputeGimbalHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    ParentHistories parent;
    if (!ResolveGimbalParentHistories(*this, gimbal->parent_type(), gimbal->parent_simulator_id(),
                                      &parent)) {
      continue;
    }

    const int pointing_mode = gimbal->pointing_mode();
    int need_to_steer = 1;
    Matrix target_history = Matrix::Zeros(3, count);
    if (pointing_mode == kPointingSatellite || pointing_mode == kPointingPlatform ||
        pointing_mode == kPointingGroundStation || pointing_mode == kPointingCoordinates ||
        pointing_mode == kPointingNadir) {
      BuildTargetPositionHistory(*this, pointing_mode, gimbal->pointing_target_id(),
                                 gimbal->pointing_coordinates(), *parent.latitude,
                                 *parent.longitude, &target_history);
    } else if (pointing_mode == kPointingTable) {
      // Julia: needToSteer = -1, цель = таблица CustomAngles; история цели = zeros
      need_to_steer = -1;
    } else {
      need_to_steer = 0;
    }

    MountedStates& states = gimbal->states();
    for (std::size_t t = 0; t < count; ++t) {
      const GimbalPose pose = GetPoseAndSteeringAngles(
          gimbal->mounting_location(), gimbal->mounting_angles(), parent.itrf2body->At(t),
          ColumnAt(*parent.position_itrf, t), parent.ned2body->At(t), ColumnAt(target_history, t),
          need_to_steer);

      states.position_itrf_history.SetColumn(t, pose.position_itrf);
      states.position_history.SetColumn(t, itrf2gcrf_transform_history.At(t) * pose.position_itrf);
      states.latitude_history[t] = pose.position_geographic[0];
      states.longitude_history[t] = pose.position_geographic[1];
      states.altitude_history[t] = pose.position_geographic[2];
      states.attitude_history.at(0, t) = pose.attitude[0];
      states.attitude_history.at(1, t) = pose.attitude[1];
      states.attitude_history.at(2, t) = pose.attitude[2];
      states.itrf2body_transform_history.SetAt(t, pose.itrf2body);
      states.ned2body_transform_history.SetAt(t, pose.ned2body);
      gimbal->mutable_gimbal_azimuth_history()->at(t) = pose.steering_angles[0];
      gimbal->mutable_gimbal_elevation_history()->at(t) = pose.steering_angles[1];
    }
    states.velocity_history = *parent.velocity;
    states.velocity_itrf_history = *parent.velocity_itrf;
  }
}

// simulate.jl: _compute_conical_sensor_histories!
void Simulator::ComputeConicalSensorHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<ConicalSensor>& sensor : conical_sensors) {
    ParentHistories parent;
    if (!ResolveMountedParentHistories(*this, sensor->parent_type(), sensor->parent_simulator_id(),
                                       &parent)) {
      continue;
    }

    MountedStates& states = sensor->states();
    for (std::size_t t = 0; t < count; ++t) {
      const MountedPose pose = GetPositionAndOrientation(
          sensor->mounting_location(), sensor->mounting_angles(), parent.itrf2body->At(t),
          ColumnAt(*parent.position_itrf, t), parent.ned2body->At(t));

      states.position_itrf_history.SetColumn(t, pose.position_itrf);
      states.position_history.SetColumn(t, itrf2gcrf_transform_history.At(t) * pose.position_itrf);
      states.latitude_history[t] = pose.position_geographic[0];
      states.longitude_history[t] = pose.position_geographic[1];
      states.altitude_history[t] = pose.position_geographic[2];
      states.attitude_history.at(0, t) = pose.attitude[0];
      states.attitude_history.at(1, t) = pose.attitude[1];
      states.attitude_history.at(2, t) = pose.attitude[2];
      states.itrf2body_transform_history.SetAt(t, pose.itrf2body);
    }
  }
}

// simulate.jl: _compute_pointing_direction_history — [az; el] (deg) цели в
// системе координат антенны (матрица 2 x n).
void ComputePointingDirectionHistory(const Simulator& sim, const AntennaBlock& antenna,
                                     const Matrix& position_itrf_history,
                                     const DcmHistory& itrf2body_history,
                                     const std::vector<double>& parent_latitude,
                                     const std::vector<double>& parent_longitude, Matrix* out) {
  const std::size_t count = out->cols();
  Matrix target_history = Matrix::Zeros(3, count);
  BuildTargetPositionHistory(sim, antenna.pointing_mode, antenna.pointing_target_id,
                             antenna.pointing_coordinates, parent_latitude, parent_longitude,
                             &target_history);

  for (std::size_t t = 0; t < count; ++t) {
    const Vec3 rel_pos_body =
        itrf2body_history.At(t) * (ColumnAt(target_history, t) - ColumnAt(position_itrf_history, t));
    const double mag = Norm(rel_pos_body);
    const double z = mag > 0.0 ? rel_pos_body[2] / mag : std::numeric_limits<double>::quiet_NaN();
    double el = -Rad2Deg(std::asin(std::clamp(z, -1.0, 1.0)));
    if (std::isnan(el)) {
      el = 0.0;
    }
    out->at(0, t) = PointingAzimuthHistoryConvention(rel_pos_body[0], rel_pos_body[1]);
    out->at(1, t) = el;
  }
}

// simulate.jl: _compute_transmitter_histories!
void Simulator::ComputeTransmitterHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Transmitter>& transmitter : transmitters) {
    ParentHistories parent;
    if (!ResolveMountedParentHistories(*this, transmitter->parent_type(),
                                       transmitter->parent_simulator_id(), &parent)) {
      continue;
    }

    MountedStates& states = transmitter->states();
    for (std::size_t t = 0; t < count; ++t) {
      const MountedPose pose = GetPositionAndOrientation(
          transmitter->mounting_location(), transmitter->mounting_angles(), parent.itrf2body->At(t),
          ColumnAt(*parent.position_itrf, t), parent.ned2body->At(t));

      states.position_itrf_history.SetColumn(t, pose.position_itrf);
      states.position_history.SetColumn(t, itrf2gcrf_transform_history.At(t) * pose.position_itrf);
      states.latitude_history[t] = pose.position_geographic[0];
      states.longitude_history[t] = pose.position_geographic[1];
      states.altitude_history[t] = pose.position_geographic[2];
      states.attitude_history.at(0, t) = pose.attitude[0];
      states.attitude_history.at(1, t) = pose.attitude[1];
      states.attitude_history.at(2, t) = pose.attitude[2];
      states.itrf2body_transform_history.SetAt(t, pose.itrf2body);
    }
    states.velocity_history = *parent.velocity;
    states.velocity_itrf_history = *parent.velocity_itrf;

    const AntennaBlock& antenna = transmitter->antenna_block();
    if (antenna.antenna_type == 2 && antenna.pointing_mode != kPointingNone &&
        antenna.pointing_mode != kPointingTable) {
      ComputePointingDirectionHistory(*this, antenna, states.position_itrf_history,
                                      states.itrf2body_transform_history, *parent.latitude,
                                      *parent.longitude, &states.pointing_direction_history);
    }
  }
}

// simulate.jl: _compute_receiver_histories!
void Simulator::ComputeReceiverHistories() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Receiver>& receiver : receivers) {
    ParentHistories parent;
    if (!ResolveMountedParentHistories(*this, receiver->parent_type(),
                                       receiver->parent_simulator_id(), &parent)) {
      continue;
    }

    MountedStates& states = receiver->states();
    for (std::size_t t = 0; t < count; ++t) {
      const MountedPose pose = GetPositionAndOrientation(
          receiver->mounting_location(), receiver->mounting_angles(), parent.itrf2body->At(t),
          ColumnAt(*parent.position_itrf, t), parent.ned2body->At(t));

      states.position_itrf_history.SetColumn(t, pose.position_itrf);
      states.position_history.SetColumn(t, itrf2gcrf_transform_history.At(t) * pose.position_itrf);
      states.latitude_history[t] = pose.position_geographic[0];
      states.longitude_history[t] = pose.position_geographic[1];
      states.altitude_history[t] = pose.position_geographic[2];
      states.attitude_history.at(0, t) = pose.attitude[0];
      states.attitude_history.at(1, t) = pose.attitude[1];
      states.attitude_history.at(2, t) = pose.attitude[2];
      states.itrf2body_transform_history.SetAt(t, pose.itrf2body);
    }
    states.velocity_history = *parent.velocity;
    states.velocity_itrf_history = *parent.velocity_itrf;

    const AntennaBlock& antenna = receiver->antenna_block();
    if (antenna.antenna_type == 2 && antenna.pointing_mode != kPointingNone &&
        antenna.pointing_mode != kPointingTable) {
      ComputePointingDirectionHistory(*this, antenna, states.position_itrf_history,
                                      states.itrf2body_transform_history, *parent.latitude,
                                      *parent.longitude, &states.pointing_direction_history);
    }
  }
}

// simulate.jl: вызовы _compute_*_histories! из simulate!
void Simulator::ComputeRotationalStateHistories() {
  ComputeSatelliteRotationalHistories();
  ComputePlatformRotationalHistories();
  ComputeGimbalHistories();
  ComputeConicalSensorHistories();
  ComputeTransmitterHistories();
  ComputeReceiverHistories();
}
// advance.jl: _advance_analytical_satellites!
void Simulator::AdvanceAnalyticalSatellites(const DateTime& time, const Vec3& omega_itrf) {
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    const int type = satellite->propagator_type();
    if (type == kPropagatorInitialState || type == kPropagatorNone) {
      continue;
    }

    Vec3 pos{};
    Vec3 vel{};
    Vec3 pos_itrf{};
    Vec3 vel_itrf{};
    Vec3 inertial_vel_itrf{};

    if (type == kPropagatorTBK) {
      TwoBodyKeplerian* tbk = satellite->propagator_tbk();
      tbk->Propagate(time);
      pos = tbk->position();
      vel = tbk->velocity();
      pos_itrf = itrf2gcrf_transform.Transposed() * pos;
      vel_itrf = itrf2gcrf_transform.Transposed() * vel - Cross(omega_itrf, pos_itrf);
    } else if (type == kPropagatorSGP4) {
      SGP4* sgp4 = satellite->propagator_sgp4();
      sgp4->Propagate(time);
      pos = sgp4->position();
      vel = sgp4->velocity();
      pos_itrf = TemeToITRF(pos, time.JulianDateValue());
      inertial_vel_itrf = TemeToITRF(vel, time.JulianDateValue());
      vel_itrf = inertial_vel_itrf - Cross(omega_itrf, pos_itrf);
      pos = itrf2gcrf_transform * pos_itrf;
      vel = itrf2gcrf_transform * inertial_vel_itrf;
    } else if (type == kPropagatorSDP4) {
      SDP4* sdp4 = satellite->propagator_sdp4();
      sdp4->Propagate(time);
      pos = sdp4->position();
      vel = sdp4->velocity();
      pos_itrf = TemeToITRF(pos, time.JulianDateValue());
      inertial_vel_itrf = TemeToITRF(vel, time.JulianDateValue());
      vel_itrf = inertial_vel_itrf - Cross(omega_itrf, pos_itrf);
      pos = itrf2gcrf_transform * pos_itrf;
      vel = itrf2gcrf_transform * inertial_vel_itrf;
    } else if (type == kPropagatorEphemeris) {
      Ephemeris* ephemeris = satellite->propagator_ephemeris();
      ephemeris->Step(time);
      pos = ephemeris->position();
      vel = ephemeris->velocity();
      pos_itrf = itrf2gcrf_transform.Transposed() * pos;
      vel_itrf = itrf2gcrf_transform.Transposed() * vel - Cross(omega_itrf, pos_itrf);
    } else if (type == kPropagatorGPS) {
      const GpsState state = satellite->propagator_gps()->Step(time);
      pos_itrf = state.position;
      vel_itrf = state.velocity;
      inertial_vel_itrf = vel_itrf + Cross(omega_itrf, pos_itrf);
      pos = itrf2gcrf_transform * pos_itrf;
      vel = itrf2gcrf_transform * inertial_vel_itrf;
    }

    const Vec3 geo = ITRFToGeographic(pos_itrf);
    *satellite->mutable_position() = pos;
    *satellite->mutable_velocity() = vel;
    *satellite->mutable_position_itrf() = pos_itrf;
    *satellite->mutable_velocity_itrf() = vel_itrf;
    *satellite->mutable_latitude() = Rad2Deg(geo[0]);
    *satellite->mutable_longitude() = Rad2Deg(geo[1]);
    *satellite->mutable_altitude() = geo[2];

    if (geo[2] < 0.0) {
      const std::string message =
          type == kPropagatorEphemeris
              ? "shared_orbit:orbitPropagator:EphemerisSimulationEarthCollisionTrajectory"
              : "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory";
      throw ScenarioError(message + " satellite with ID " + std::to_string(satellite->id()));
    }
  }
}

// advance.jl: _advance_numerical_propagators! — численный пропагатор
// (PropagatorType = 7): RK4 в GCRF (см. шапку файла). Состояние продолжения —
// текущие Position/Velocity спутника (в Julia — NumericalPropagator с
// InitialTime = originalTime).
void Simulator::AdvanceNumericalSatellites(const DateTime& time, const DateTime& previous_time,
                                           const Vec3& omega_itrf) {
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    if (satellite->propagator_type() != kPropagatorInitialState) {
      continue;
    }

    Vec3 pos{};
    Vec3 vel{};
    if (time - start_time <= 1) {
      // Julia: Dates.value(time - StartTime) <= 1 -> состояние эпохи
      pos = satellite->epoch_position();
      vel = satellite->epoch_velocity();
    } else {
      pos = satellite->position();
      vel = satellite->velocity();
      const double span_seconds = static_cast<double>(time - previous_time) / 1000.0;
      IntegrateNumerical(&pos, &vel, span_seconds, [&](double fraction) {
        const DateTime step_time =
            previous_time + static_cast<std::int64_t>(span_seconds * 1000.0 * fraction);
        return ItrfToGCRFTransform(step_time, 0.0, cip_tables).itrf2gcrf;
      });
    }

    const Vec3 pos_itrf = itrf2gcrf_transform.Transposed() * pos;
    // Julia: mul!(velITRF, TIRF2GCRFTransform', vel) — перенесено дословно
    const Vec3 vel_itrf = tirf2gcrf_transform.Transposed() * vel - Cross(omega_itrf, pos_itrf);
    const Vec3 geo = ITRFToGeographic(pos_itrf);

    *satellite->mutable_position() = pos;
    *satellite->mutable_velocity() = vel;
    *satellite->mutable_position_itrf() = pos_itrf;
    *satellite->mutable_velocity_itrf() = vel_itrf;
    *satellite->mutable_latitude() = Rad2Deg(geo[0]);
    *satellite->mutable_longitude() = Rad2Deg(geo[1]);
    *satellite->mutable_altitude() = geo[2];

    if (geo[2] < 0.0) {
      throw ScenarioError(
          "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory satellite "
          "with ID " +
          std::to_string(satellite->id()));
    }
  }
}
// advance.jl: _advance_platforms!
void Simulator::AdvancePlatforms(const DateTime& time, const Vec3& omega_itrf) {
  for (const std::shared_ptr<Platform>& platform : platforms) {
    const auto [geographic_position, geographic_velocity] =
        platform->propagator_trajectory()->Step(time);

    platform->set_latitude(Rad2Deg(geographic_position[0]));
    platform->set_longitude(Rad2Deg(geographic_position[1]));
    if (geographic_position[2] < 0.0) {
      throw ScenarioError(
          "shared_orbit:orbitPropagator:SimulatorSimulationEarthCollisionTrajectory platform "
          "with ID " +
          std::to_string(platform->id()));
    }
    platform->set_altitude(geographic_position[2]);

    const Vec3 pos_itrf = GeographicToITRF(geographic_position);
    const Vec3 vel_itrf = geographic_velocity;
    const Vec3 pos = itrf2gcrf_transform * pos_itrf;
    const Vec3 vel = itrf2gcrf_transform * (vel_itrf + Cross(omega_itrf, pos_itrf));

    *platform->mutable_position() = pos;
    *platform->mutable_velocity() = vel;
    *platform->mutable_position_itrf() = pos_itrf;
    *platform->mutable_velocity_itrf() = vel_itrf;
  }
}

// advance.jl: _advance_ground_stations!
void Simulator::AdvanceGroundStations(const Vec3& omega_itrf) {
  for (const std::shared_ptr<GroundStation>& ground_station : ground_stations) {
    const double latitude = ground_station->latitude();
    const double longitude = ground_station->longitude();
    const double altitude = ground_station->altitude();
    const Vec3 position_itrf =
        GeographicToITRF(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), altitude});
    ground_station->set_position_itrf(position_itrf);
    ground_station->set_itrf2body_transform(
        Itrf2NEDTransformLocal(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), 0.0}));

    ground_station->set_position(itrf2gcrf_transform * position_itrf);
    *ground_station->mutable_velocity() = itrf2gcrf_transform * Cross(omega_itrf, position_itrf);
  }
}

// calculateSatelliteRotationalStates.jl: calculateSatelliteRotationalStates!
void Simulator::CalculateSatelliteRotationalStates() {
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    ComputeSatelliteRotation(*this, itrf2gcrf_transform, time, satellite.get());
  }
}

// calculatePlatformRotationalStates.jl: _compute_platform_rotation!
// (ned2body = toDCM(conj(q)), itrf2body = ned2body * itrf2ned).
void Simulator::CalculatePlatformRotationalStates() {
  for (const std::shared_ptr<Platform>& platform : platforms) {
    Trajectory* trajectory = platform->propagator_trajectory();
    if (trajectory == nullptr) {
      continue;
    }

    const Vec3 pos_geo{Deg2Rad(platform->latitude()), Deg2Rad(platform->longitude()),
                       platform->altitude()};
    const std::array<double, 4> quat = trajectory->AttitudeAt(time);
    const Dcm ned2body = QuatConjToDCM(quat);
    const Dcm itrf2ned = Itrf2NEDTransformLocal(pos_geo);
    const Dcm itrf2body = ned2body * itrf2ned;

    *platform->mutable_attitude() = AttitudeFromNed2Body(ned2body);
    *platform->mutable_itrf2body_transform() = itrf2body;
    *platform->mutable_ned2body_transform() = ned2body;
  }
}

// calculateGimbalStates.jl: calculateGimbalStates!
void Simulator::CalculateGimbalStates() {
  if (gimbals.empty()) {
    return;
  }
  const Vec3 omega_itrf = itrf2tirf_transform.Transposed() * Vec3{0.0, 0.0, kEarthAngularVelocity};

  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    ParentData parent_data;
    if (!ResolveParentData(*this, gimbal->parent_type(), gimbal->parent_simulator_id(),
                           &parent_data)) {
      continue;
    }

    Vec3 target{};
    const int need_to_steer =
        ComputeGimbalTarget(*this, *gimbal, parent_data.latitude, parent_data.longitude, time,
                            &target);

    const GimbalPose pose =
        GetPoseAndSteeringAngles(gimbal->mounting_location(), gimbal->mounting_angles(),
                                 parent_data.itrf2body, parent_data.position_itrf,
                                 parent_data.ned2body, target, need_to_steer);

    const Vec3 inertial_vel_itrf = itrf2gcrf_transform.Transposed() * parent_data.velocity;
    const Vec3 vel_itrf = inertial_vel_itrf - Cross(omega_itrf, pose.position_itrf);

    MountedStates& states = gimbal->states();
    states.position = itrf2gcrf_transform * pose.position_itrf;
    states.position_itrf = pose.position_itrf;
    states.velocity = parent_data.velocity;
    states.velocity_itrf = vel_itrf;
    states.latitude = pose.position_geographic[0];
    states.longitude = pose.position_geographic[1];
    states.altitude = pose.position_geographic[2];
    states.attitude = pose.attitude;
    states.itrf2body_transform = pose.itrf2body;
    states.ned2body_transform = pose.ned2body;
    *gimbal->mutable_gimbal_azimuth() = pose.steering_angles[0];
    *gimbal->mutable_gimbal_elevation() = pose.steering_angles[1];
  }
}

// calculateConicalSensorStates.jl: calculateConicalSensorStates!
void Simulator::CalculateConicalSensorStates() {
  if (conical_sensors.empty()) {
    return;
  }
  const Vec3 omega_itrf = itrf2tirf_transform.Transposed() * Vec3{0.0, 0.0, kEarthAngularVelocity};

  for (const std::shared_ptr<ConicalSensor>& sensor : conical_sensors) {
    ParentData parent_data;
    if (!ResolveParentData(*this, sensor->parent_type(), sensor->parent_simulator_id(),
                           &parent_data)) {
      continue;
    }
    const MountedPose pose = GetPositionAndOrientation(
        sensor->mounting_location(), sensor->mounting_angles(), parent_data.itrf2body,
        parent_data.position_itrf, parent_data.ned2body);

    const Vec3 inertial_vel_itrf = itrf2gcrf_transform.Transposed() * parent_data.velocity;
    MountedStates& states = sensor->states();
    states.position = itrf2gcrf_transform * pose.position_itrf;
    states.position_itrf = pose.position_itrf;
    states.velocity = parent_data.velocity;
    states.velocity_itrf = inertial_vel_itrf - Cross(omega_itrf, pose.position_itrf);
    states.latitude = pose.position_geographic[0];
    states.longitude = pose.position_geographic[1];
    states.altitude = pose.position_geographic[2];
    states.attitude = pose.attitude;
    states.itrf2body_transform = pose.itrf2body;
  }
}

// calculateTransmitterStates.jl / calculateReceiverStates.jl:
// _compute_transmitter_target_position_itrf — цель наведения антенны в ITRF
// (мгновенно): 1/7/2 — объект, 3 — координаты, иначе — надир родителя.
bool AntennaTargetPositionITRF(const Simulator& sim, const AntennaBlock& antenna,
                               double parent_latitude, double parent_longitude, Vec3* target) {
  const int mode = antenna.pointing_mode;
  if (mode == kPointingSatellite) {
    const int index = sim.FindSatelliteIndex(antenna.pointing_target_id);
    if (index >= 0) {
      *target = sim.satellites[static_cast<std::size_t>(index)]->position_itrf();
    }
    return true;
  }
  if (mode == kPointingPlatform) {
    const int index = sim.FindPlatformIndex(antenna.pointing_target_id);
    if (index >= 0) {
      *target = sim.platforms[static_cast<std::size_t>(index)]->position_itrf();
    }
    return true;
  }
  if (mode == kPointingGroundStation) {
    const int index = sim.FindGroundStationIndex(antenna.pointing_target_id);
    if (index >= 0) {
      *target = sim.ground_stations[static_cast<std::size_t>(index)]->position_itrf();
    }
    return true;
  }
  if (mode == kPointingCoordinates) {
    *target = antenna.pointing_coordinates;
    return true;
  }
  *target = GeographicToITRF(Vec3{Deg2Rad(parent_latitude), Deg2Rad(parent_longitude), 0.0});
  return true;
}

// calculateTransmitterStates.jl: _compute_transmitter_pointing_direction —
// [az; el] (deg): el = -asin(-z/r), az = mod(atan(y, x) + 180, 360) - 180.
Vec3 AntennaPointingDirection(const Simulator& sim, const AntennaBlock& antenna,
                              const Vec3& position_itrf, const Dcm& itrf2body,
                              double parent_latitude, double parent_longitude) {
  Vec3 target{};
  AntennaTargetPositionITRF(sim, antenna, parent_latitude, parent_longitude, &target);

  const Vec3 rel_pos_body = itrf2body * (target - position_itrf);
  const double r = Norm(rel_pos_body);
  const double z = r > 0.0 ? rel_pos_body[2] / r : std::numeric_limits<double>::quiet_NaN();
  double el = -Rad2Deg(std::asin(std::clamp(z, -1.0, 1.0)));
  double az = Mod360(std::atan2(rel_pos_body[1], rel_pos_body[0]) * kRad2Deg + 180.0) - 180.0;
  if (std::isnan(el)) {
    el = 0.0;
  }
  if (std::isnan(az)) {
    az = 0.0;
  }
  return Vec3{az, el, 0.0};
}

// calculateTransmitterStates.jl: _compute_transmitter_state!
void Simulator::CalculateTransmitterStates() {
  if (transmitters.empty()) {
    return;
  }
  const Vec3 omega_itrf = itrf2tirf_transform.Transposed() * Vec3{0.0, 0.0, kEarthAngularVelocity};

  for (const std::shared_ptr<Transmitter>& transmitter : transmitters) {
    ParentData parent_data;
    if (!ResolveParentData(*this, transmitter->parent_type(), transmitter->parent_simulator_id(),
                           &parent_data)) {
      continue;
    }
    const MountedPose pose = GetPositionAndOrientation(
        transmitter->mounting_location(), transmitter->mounting_angles(), parent_data.itrf2body,
        parent_data.position_itrf, parent_data.ned2body);

    const Vec3 inertial_vel_itrf = itrf2gcrf_transform.Transposed() * parent_data.velocity;
    MountedStates& states = transmitter->states();
    states.position_itrf = pose.position_itrf;
    states.position = itrf2gcrf_transform * pose.position_itrf;
    states.velocity = parent_data.velocity;
    states.velocity_itrf = inertial_vel_itrf - Cross(omega_itrf, pose.position_itrf);
    states.latitude = pose.position_geographic[0];
    states.longitude = pose.position_geographic[1];
    states.altitude = pose.position_geographic[2];
    states.attitude = pose.attitude;
    states.itrf2body_transform = pose.itrf2body;

    const AntennaBlock& antenna = transmitter->antenna_block();
    if (antenna.antenna_type == 2 && antenna.pointing_mode != kPointingNone &&
        antenna.pointing_mode != kPointingTable) {
      states.pointing_direction = AntennaPointingDirection(*this, antenna, pose.position_itrf,
                                                           pose.itrf2body, parent_data.latitude,
                                                           parent_data.longitude);
    } else {
      states.pointing_direction = Vec3{0.0, 0.0, 0.0};
    }
  }
}

// calculateReceiverStates.jl: calculateReceiverStates!
void Simulator::CalculateReceiverStates() {
  if (receivers.empty()) {
    return;
  }
  const Vec3 omega_itrf = itrf2tirf_transform.Transposed() * Vec3{0.0, 0.0, kEarthAngularVelocity};

  for (const std::shared_ptr<Receiver>& receiver : receivers) {
    ParentData parent_data;
    if (!ResolveParentData(*this, receiver->parent_type(), receiver->parent_simulator_id(),
                           &parent_data)) {
      continue;
    }
    const MountedPose pose = GetPositionAndOrientation(
        receiver->mounting_location(), receiver->mounting_angles(), parent_data.itrf2body,
        parent_data.position_itrf, parent_data.ned2body);

    const Vec3 inertial_vel_itrf = itrf2gcrf_transform.Transposed() * parent_data.velocity;
    MountedStates& states = receiver->states();
    states.position_itrf = pose.position_itrf;
    states.position = itrf2gcrf_transform * pose.position_itrf;
    states.velocity = parent_data.velocity;
    states.velocity_itrf = inertial_vel_itrf - Cross(omega_itrf, pose.position_itrf);
    states.latitude = pose.position_geographic[0];
    states.longitude = pose.position_geographic[1];
    states.altitude = pose.position_geographic[2];
    states.attitude = pose.attitude;
    states.itrf2body_transform = pose.itrf2body;

    const AntennaBlock& antenna = receiver->antenna_block();
    if (antenna.antenna_type == 2 && antenna.pointing_mode != kPointingNone &&
        antenna.pointing_mode != kPointingTable) {
      states.pointing_direction = AntennaPointingDirection(*this, antenna, pose.position_itrf,
                                                           pose.itrf2body, parent_data.latitude,
                                                           parent_data.longitude);
    } else {
      states.pointing_direction = Vec3{0.0, 0.0, 0.0};
    }
  }
}

// calculateAccessStates.jl: calculateAccessStates! (мгновенный статус: пары
// узлов последовательности, calculateStatus; статусом трассы является
// последняя пара Julia — здесь статус true, если все пары доступны).
void Simulator::CalculateAccessStates() {
  for (const std::shared_ptr<Access>& access : accesses) {
    const std::vector<std::int64_t>& sequence = access->sequence();
    const std::vector<std::int64_t>& node_type = access->node_type();

    bool status = false;
    for (std::size_t i = 0; i + 1 < sequence.size(); ++i) {
      const AccessNode source =
          FillAccessNode(*this, static_cast<int>(node_type[i]), sequence[i], 0,
                         /*from_history=*/false);
      const AccessNode target =
          FillAccessNode(*this, static_cast<int>(node_type[i + 1]), sequence[i + 1], 0,
                         /*from_history=*/false);
      const AccessGrandParent source_grand_parent =
          FillAccessGrandParent(*this, source.grand_parent_type, source.grand_parent_simulator_id, 0,
                                /*from_history=*/false);
      const AccessGrandParent target_grand_parent =
          FillAccessGrandParent(*this, target.grand_parent_type, target.grand_parent_simulator_id, 0,
                                /*from_history=*/false);

      status = AccessPairStatus(source, target, source_grand_parent, target_grand_parent);
      if (!status) {
        break;
      }
    }
    access->set_status(status);
  }
}

// calculateLinkStates.jl: _process_links! (одна выборка = Time): последний
// передатчик и последний приёмник последовательности (_link_status_single).
void Simulator::CalculateLinkStates() {
  for (const std::shared_ptr<Link>& link : links) {
    const std::vector<std::int64_t>& sequence = link->sequence();
    const std::vector<std::int64_t>& node_type = link->node_type();

    const Transmitter* tx = nullptr;
    const Receiver* rx = nullptr;
    Vec3 tx_position{};
    Vec3 rx_position{};
    for (std::size_t i = 0; i < sequence.size(); ++i) {
      if (static_cast<int>(node_type[i]) == kTransmitter) {
        const int index = FindTransmitterIndex(sequence[i]);
        if (index >= 0) {
          tx = transmitters[static_cast<std::size_t>(index)].get();
          tx_position = tx->states().position_itrf;
        }
      } else {
        const int index = FindReceiverIndex(sequence[i]);
        if (index >= 0) {
          rx = receivers[static_cast<std::size_t>(index)].get();
          rx_position = rx->states().position_itrf;
        }
      }
    }

    LinkBudgetResult budget;
    if (tx != nullptr && rx != nullptr) {
      budget = OneWayLinkBudget(tx_position, rx_position, *tx, *rx);
    }
    link->set_status(budget.status);
    link->eb_no = budget.eb_no;
    link->received_isotropic_power = budget.received_isotropic_power;
    link->power_at_receiver_input = budget.power_at_receiver_input;
    link->tx_eirp = budget.tx_eirp;
  }
}

// calculateFieldOfViewStates.jl: calculateFieldOfViewStates! — контур конуса
// над эллипсоидом (Contour) и статус (impl_getContour / calculateContour!).
void Simulator::CalculateFieldOfViewStates() {
  for (const std::shared_ptr<FieldOfView>& field_of_view : fields_of_view) {
    const int index = FindConicalSensorIndex(field_of_view->source_id());
    if (index < 0) {
      continue;
    }
    const ConicalSensor& sensor = *conical_sensors[static_cast<std::size_t>(index)];
    const MountedStates& states = sensor.states();
    const Vec3 pos_geo{Deg2Rad(states.latitude), Deg2Rad(states.longitude), states.altitude};
    const Vec3 orientation = FovOrientationFromAttitude(states.attitude);

    Matrix& contour = field_of_view->contour();
    contour.Resize(static_cast<std::size_t>(field_of_view->num_contour_points()), 3);
    // calculateFieldOfViewStates.jl: coneHalfAngle = deg2rad(MaxViewAngle) / 2.
    const bool status = FovContour(states.position, pos_geo, itrf2gcrf_transform.Transposed(),
                                   Deg2Rad(sensor.max_view_angle()) / 2.0, orientation,
                                   field_of_view->num_contour_points(), &contour);
    field_of_view->set_status(status);
  }
}

// calculateEclipseStateHistory.jl: истории затмений (упрощение: источники
// эфемерид Солнца/Луны недоступны, статус = 0 / Umbra).
void Simulator::CalculateEclipseStateHistory() {
  const std::size_t n = static_cast<std::size_t>(num_time_samples);
  for (const std::shared_ptr<Eclipse>& eclipse : eclipses) {
    eclipse->earth_status_history().assign(n, 0.0);
    eclipse->lunar_status_history().assign(n, 0.0);
    eclipse->earth_eclipse_type_history().assign(n, EclipseType::kUmbra);
    eclipse->lunar_eclipse_type_history().assign(n, EclipseType::kUmbra);
    eclipse->set_num_intervals(0);
  }
}
// advanceForManualSim.jl: _load_eclipse_states! (истории затмений обнулены —
// см. шапку файла), SunPosition/MoonPosition — из историй.
void Simulator::LoadEclipseStates(std::size_t index) {
  if (!sun_position_history.empty() && index < sun_position_history.cols()) {
    sun_position = ColumnAt(sun_position_history, index);
  }
  if (!moon_position_history.empty() && index < moon_position_history.cols()) {
    moon_position = ColumnAt(moon_position_history, index);
  }

  for (const std::shared_ptr<Eclipse>& eclipse : eclipses) {
    if (index < eclipse->earth_status_history().size()) {
      eclipse->set_earth_status(eclipse->earth_status_history()[index]);
      eclipse->set_earth_eclipse_type(eclipse->earth_eclipse_type_history()[index]);
      eclipse->set_lunar_status(eclipse->lunar_status_history()[index]);
      eclipse->set_lunar_eclipse_type(eclipse->lunar_eclipse_type_history()[index]);
    }
  }
}

// resetStateHistory.jl: resetStateHistory! — истории вращений только
// сбрасываются (_reset_*_histories!), расчёты ориентаций, доступа и трасс в
// Julia здесь не вызываются.
void Simulator::ResetStateHistory() {
  if (need_to_memoize_sim_id) {
    MemoizeSimID();
  }

  BuildTimeHistory(false);
  // Julia: simObj.TimeIndex = 0
  time_index = 0;

  const RotationHistories histories = ItrfToGCRFTransformHistory(time_history, 0.0, cip_tables);
  itrf2gcrf_transform_history = histories.itrf2gcrf;
  itrf2tirf_transform_history = histories.itrf2tirf;
  tirf2gcrf_transform_history = histories.tirf2gcrf;

  CalculateSatelliteTranslationalStateHistory();
  ResetRotationalHistories();
  CalculatePlatformTranslationalStateHistory();
  CalculateGroundStationStateHistory();
  CalculateEclipseStateHistory();
}

// updateStateHistory.jl: updateStateHistory! — мгновенные состояния
// (AdvanceForManualSim) пишутся в выборку TimeIndex; в C++ time_index
// хранится в соглашении Julia (1-based, 0 = ничего не загружено), выборки
// адресуются как index = time_index - 1.
void Simulator::UpdateStateHistory(bool do_not_add_new_sample) {
  bool need_to_update = false;
  if (!do_not_add_new_sample) {
    time_index += 1;
    need_to_update = true;
  } else if (time_index != 0) {
    need_to_update = true;
  }

  if (!need_to_update) {
    return;
  }

  AdvanceForManualSim();

  const std::size_t index = static_cast<std::size_t>(time_index - 1);

  // _update_satellite_histories!: только AttitudeHistory + DCM-истории
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    satellite->mutable_attitude_history()->at(0, index) = satellite->attitude()[0];
    satellite->mutable_attitude_history()->at(1, index) = satellite->attitude()[1];
    satellite->mutable_attitude_history()->at(2, index) = satellite->attitude()[2];
    satellite->mutable_itrf2body_transform_history()->SetAt(index, satellite->itrf2body_transform());
    satellite->mutable_ned2body_transform_history()->SetAt(index, satellite->ned2body_transform());
  }

  // _update_platform_histories!
  for (const std::shared_ptr<Platform>& platform : platforms) {
    platform->mutable_position_history()->SetColumn(index, platform->position());
    platform->mutable_position_itrf_history()->SetColumn(index, platform->position_itrf());
    platform->mutable_velocity_history()->SetColumn(index, platform->velocity());
    platform->mutable_velocity_itrf_history()->SetColumn(index, platform->velocity_itrf());
    platform->mutable_attitude_history()->at(0, index) = platform->attitude()[0];
    platform->mutable_attitude_history()->at(1, index) = platform->attitude()[1];
    platform->mutable_attitude_history()->at(2, index) = platform->attitude()[2];
    platform->mutable_itrf2body_transform_history()->SetAt(index, platform->itrf2body_transform());
    platform->mutable_ned2body_transform_history()->SetAt(index, platform->ned2body_transform());
    platform->mutable_latitude_history()->at(index) = platform->latitude();
    platform->mutable_longitude_history()->at(index) = platform->longitude();
    platform->mutable_altitude_history()->at(index) = platform->altitude();
  }

  // _update_gimbal_histories! (Pozition/Velocity/Attitude/DCM + Ned2Body +
  // углы подвески)
  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    MountedStates& states = gimbal->states();
    states.position_history.SetColumn(index, states.position);
    states.position_itrf_history.SetColumn(index, states.position_itrf);
    states.velocity_history.SetColumn(index, states.velocity);
    states.velocity_itrf_history.SetColumn(index, states.velocity_itrf);
    states.attitude_history.at(0, index) = states.attitude[0];
    states.attitude_history.at(1, index) = states.attitude[1];
    states.attitude_history.at(2, index) = states.attitude[2];
    states.itrf2body_transform_history.SetAt(index, states.itrf2body_transform);
    states.ned2body_transform_history.SetAt(index, states.ned2body_transform);
    states.latitude_history[index] = states.latitude;
    states.longitude_history[index] = states.longitude;
    states.altitude_history[index] = states.altitude;
    gimbal->mutable_gimbal_azimuth_history()->at(index) = gimbal->gimbal_azimuth();
    gimbal->mutable_gimbal_elevation_history()->at(index) = gimbal->gimbal_elevation();
  }

  // _update_conical_sensor_histories! / _update_{transmitter,receiver}_histories!
  const auto update_mounted = [&](auto& collection) {
    for (auto& object : collection) {
      MountedStates& states = object->states();
      states.position_history.SetColumn(index, states.position);
      states.position_itrf_history.SetColumn(index, states.position_itrf);
      states.velocity_history.SetColumn(index, states.velocity);
      states.velocity_itrf_history.SetColumn(index, states.velocity_itrf);
      states.latitude_history[index] = states.latitude;
      states.longitude_history[index] = states.longitude;
      states.altitude_history[index] = states.altitude;
      states.attitude_history.at(0, index) = states.attitude[0];
      states.attitude_history.at(1, index) = states.attitude[1];
      states.attitude_history.at(2, index) = states.attitude[2];
      states.itrf2body_transform_history.SetAt(index, states.itrf2body_transform);
    }
  };
  update_mounted(conical_sensors);
  update_mounted(transmitters);
  update_mounted(receivers);

  for (const std::shared_ptr<Access>& access : accesses) {
    access->status_history()[index] = access->status();
  }

  // _update_link_histories!
  for (const std::shared_ptr<Link>& link : links) {
    link->status_history()[index] = link->status();
    link->eb_no_history[index] = link->eb_no;
    link->tx_eirp_history[index] = link->tx_eirp;
    link->received_isotropic_power_history[index] = link->received_isotropic_power;
    link->power_at_receiver_input_history[index] = link->power_at_receiver_input;
  }

  // _update_fov_histories!: ContourHistory[.., time_idx] = Contour
  for (const std::shared_ptr<FieldOfView>& field_of_view : fields_of_view) {
    std::vector<Matrix>& contour_history = field_of_view->contour_history();
    if (index < contour_history.size()) {
      const Matrix& contour = field_of_view->contour();
      Matrix& sample = contour_history[index];
      const std::size_t rows = std::min(contour.rows(), sample.rows());
      for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < 3 && j < contour.cols() && j < sample.cols(); ++j) {
          sample.at(i, j) = contour.at(i, j);
        }
      }
    }
    field_of_view->status_history()[index] = field_of_view->status();
  }
}

// advanceForManualSim.jl: advanceForManualSim!
void Simulator::AdvanceForManualSim() {
  if (time_index < 1) {
    return;
  }

  const std::size_t index = static_cast<std::size_t>(time_index - 1);
  time = time_history[index];

  if (need_to_memoize_sim_id) {
    MemoizeSimID();
  }

  itrf2gcrf_transform = itrf2gcrf_transform_history.At(index);
  itrf2tirf_transform = itrf2tirf_transform_history.At(index);
  tirf2gcrf_transform = tirf2gcrf_transform_history.At(index);

  // _load_satellite_states!
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    *satellite->mutable_position() = ColumnAt(satellite->position_history(), index);
    *satellite->mutable_position_itrf() = ColumnAt(satellite->position_itrf_history(), index);
    *satellite->mutable_velocity() = ColumnAt(satellite->velocity_history(), index);
    *satellite->mutable_velocity_itrf() = ColumnAt(satellite->velocity_itrf_history(), index);
    *satellite->mutable_latitude() = satellite->latitude_history()[index];
    *satellite->mutable_longitude() = satellite->longitude_history()[index];
    *satellite->mutable_altitude() = satellite->altitude_history()[index];
  }

  CalculateSatelliteRotationalStates();

  // _load_platform_states!
  for (const std::shared_ptr<Platform>& platform : platforms) {
    *platform->mutable_position() = ColumnAt(platform->position_history(), index);
    *platform->mutable_position_itrf() = ColumnAt(platform->position_itrf_history(), index);
    *platform->mutable_velocity() = ColumnAt(platform->velocity_history(), index);
    *platform->mutable_velocity_itrf() = ColumnAt(platform->velocity_itrf_history(), index);
    platform->set_latitude(platform->latitude_history()[index]);
    platform->set_longitude(platform->longitude_history()[index]);
    platform->set_altitude(platform->altitude_history()[index]);
  }

  CalculatePlatformRotationalStates();

  // _load_ground_station_states!
  for (const std::shared_ptr<GroundStation>& ground_station : ground_stations) {
    ground_station->set_position(ColumnAt(ground_station->position_history(), index));
    *ground_station->mutable_velocity() = ColumnAt(ground_station->velocity_history(), index);
  }

  CalculateGimbalStates();
  CalculateConicalSensorStates();
  CalculateTransmitterStates();
  CalculateReceiverStates();

  CalculateAccessStates();
  CalculateLinkStates();
  CalculateFieldOfViewStates();

  if (!eclipses.empty()) {
    LoadEclipseStates(index);
  }
}

// advance.jl: advance!
void Simulator::Advance(const DateTime& new_time) {
  if (need_to_memoize_sim_id) {
    MemoizeSimID();
  }

  // originalTime = simObj.Time (начальное состояние численного пропагатора)
  const DateTime previous_time = time;
  time = new_time;

  const RotationTriple transforms = ItrfToGCRFTransform(new_time, 0.0, cip_tables);
  itrf2gcrf_transform = transforms.itrf2gcrf;
  itrf2tirf_transform = transforms.itrf2tirf;
  tirf2gcrf_transform = transforms.tirf2gcrf;

  const Vec3 omega_itrf = itrf2tirf_transform.Transposed() * Vec3{0.0, 0.0, kEarthAngularVelocity};

  AdvanceNumericalSatellites(new_time, previous_time, omega_itrf);
  AdvanceAnalyticalSatellites(new_time, omega_itrf);
  CalculateSatelliteRotationalStates();
  AdvancePlatforms(new_time, omega_itrf);
  CalculatePlatformRotationalStates();
  AdvanceGroundStations(omega_itrf);

  CalculateGimbalStates();
  CalculateConicalSensorStates();
  CalculateTransmitterStates();
  CalculateReceiverStates();

  CalculateAccessStates();
  CalculateLinkStates();
  CalculateFieldOfViewStates();
}

// simulate.jl: simulate!
void Simulator::Simulate() {
  if (need_to_memoize_sim_id) {
    MemoizeSimID();
  }
  if (!need_to_simulate || simulation_mode == kModeManual) {
    return;
  }
  if (stop_time < start_time) {
    throw ScenarioError("shared_orbit:orbitPropagator:SimulatorInvalidStopTime");
  }

  BuildTimeHistory(true);
  // Julia: simObj.TimeIndex = num_time_samples
  time_index = num_time_samples;

  const RotationHistories histories = ItrfToGCRFTransformHistory(time_history, 0.0, cip_tables);
  itrf2gcrf_transform_history = histories.itrf2gcrf;
  itrf2tirf_transform_history = histories.itrf2tirf;
  tirf2gcrf_transform_history = histories.tirf2gcrf;

  CalculateSatelliteTranslationalStateHistory();
  CalculatePlatformTranslationalStateHistory();
  CalculateGroundStationStateHistory();
  ResetRotationalHistories();
  ComputeRotationalStateHistories();

  CalculateAccessStateHistory();
  CalculateLinkStateHistory();
  CalculateFieldOfViewStateHistory();

  CalculateEclipseStateHistory();

  need_to_simulate = false;
}

// simulate.jl: _compute_access_histories! (getStatus по всем выборкам сетки).
void Simulator::CalculateAccessStateHistory() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Access>& access : accesses) {
    const std::vector<std::int64_t>& sequence = access->sequence();
    const std::vector<std::int64_t>& node_type = access->node_type();

    std::vector<bool>& status_history = access->status_history();
    status_history.assign(count, false);
    access->intervals().start_time.clear();
    access->intervals().end_time.clear();
    int num_intervals = 0;

    for (std::size_t t = 0; t < count; ++t) {
      bool status = false;
      for (std::size_t i = 0; i + 1 < sequence.size(); ++i) {
        const AccessNode source =
            FillAccessNode(*this, static_cast<int>(node_type[i]), sequence[i], t,
                           /*from_history=*/true);
        const AccessNode target =
            FillAccessNode(*this, static_cast<int>(node_type[i + 1]), sequence[i + 1], t,
                           /*from_history=*/true);
        const AccessGrandParent source_grand_parent = FillAccessGrandParent(
            *this, source.grand_parent_type, source.grand_parent_simulator_id, t,
            /*from_history=*/true);
        const AccessGrandParent target_grand_parent = FillAccessGrandParent(
            *this, target.grand_parent_type, target.grand_parent_simulator_id, t,
            /*from_history=*/true);

        status = AccessPairStatus(source, target, source_grand_parent, target_grand_parent);
        if (!status) {
          break;
        }
      }

      status_history[t] = status;
      const bool previous_status = t > 0 ? status_history[t - 1] : false;
      ApplyIntervalRules(status, previous_status, time_history, t, kDatetimeComparisonTolerance,
                         &access->intervals(), &num_intervals);
    }
    access->set_num_intervals(num_intervals);
  }
}

// simulate.jl: _compute_link_histories! (getLinkStatus по всем выборкам).
void Simulator::CalculateLinkStateHistory() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<Link>& link : links) {
    const std::vector<std::int64_t>& sequence = link->sequence();
    const std::vector<std::int64_t>& node_type = link->node_type();

    std::vector<bool>& status_history = link->status_history();
    status_history.assign(count, false);
    link->eb_no_history.assign(count, 0.0);
    link->tx_eirp_history.assign(count, 0.0);
    link->received_isotropic_power_history.assign(count, 0.0);
    link->power_at_receiver_input_history.assign(count, 0.0);
    link->intervals().start_time.clear();
    link->intervals().end_time.clear();
    int num_intervals = 0;

    for (std::size_t t = 0; t < count; ++t) {
      // _link_status_single: последний передатчик и последний приёмник
      const Transmitter* tx = nullptr;
      const Receiver* rx = nullptr;
      Vec3 tx_position{};
      Vec3 rx_position{};
      for (std::size_t i = 0; i < sequence.size(); ++i) {
        if (static_cast<int>(node_type[i]) == kTransmitter) {
          const int index = FindTransmitterIndex(sequence[i]);
          if (index >= 0) {
            tx = transmitters[static_cast<std::size_t>(index)].get();
            tx_position = ColumnAt(tx->states().position_itrf_history, t);
          }
        } else {
          const int index = FindReceiverIndex(sequence[i]);
          if (index >= 0) {
            rx = receivers[static_cast<std::size_t>(index)].get();
            rx_position = ColumnAt(rx->states().position_itrf_history, t);
          }
        }
      }

      LinkBudgetResult budget;
      if (tx != nullptr && rx != nullptr) {
        budget = OneWayLinkBudget(tx_position, rx_position, *tx, *rx);
      }

      status_history[t] = budget.status;
      link->eb_no_history[t] = budget.eb_no;
      link->received_isotropic_power_history[t] = budget.received_isotropic_power;
      link->power_at_receiver_input_history[t] = budget.power_at_receiver_input;
      link->tx_eirp_history[t] = budget.tx_eirp;

      const bool previous_status = t > 0 ? status_history[t - 1] : false;
      ApplyIntervalRules(budget.status, previous_status, time_history, t,
                         kDatetimeComparisonTolerance, &link->intervals(), &num_intervals);
    }
    link->set_num_intervals(num_intervals);
  }
}

// simulate.jl: _compute_fov_histories! (impl_getContour по всем выборкам).
void Simulator::CalculateFieldOfViewStateHistory() {
  const std::size_t count = static_cast<std::size_t>(num_time_samples);

  for (const std::shared_ptr<FieldOfView>& field_of_view : fields_of_view) {
    std::vector<bool>& status_history = field_of_view->status_history();
    status_history.assign(count, false);
    field_of_view->intervals().start_time.clear();
    field_of_view->intervals().end_time.clear();
    int num_intervals = 0;

    const std::size_t num_contour_points =
        static_cast<std::size_t>(field_of_view->num_contour_points());
    std::vector<Matrix>& contour_history = field_of_view->contour_history();
    contour_history.clear();
    contour_history.reserve(count);
    for (std::size_t t = 0; t < count; ++t) {
      contour_history.emplace_back(num_contour_points, 3);
    }

    const int index = FindConicalSensorIndex(field_of_view->source_id());
    if (index < 0) {
      field_of_view->set_num_intervals(0);
      continue;
    }
    const MountedStates& states = conical_sensors[static_cast<std::size_t>(index)]->states();
    // calculateFieldOfViewStates.jl: coneHalfAngle = deg2rad(MaxViewAngle) / 2.
    const double cone_half_angle =
        Deg2Rad(conical_sensors[static_cast<std::size_t>(index)]->max_view_angle()) / 2.0;

    for (std::size_t t = 0; t < count; ++t) {
      const Vec3 position = ColumnAt(states.position_history, t);
      const Vec3 pos_geo{Deg2Rad(states.latitude_history[t]), Deg2Rad(states.longitude_history[t]),
                         states.altitude_history[t]};
      const Vec3 attitude{states.attitude_history.at(0, t), states.attitude_history.at(1, t),
                          states.attitude_history.at(2, t)};
      const Vec3 orientation = FovOrientationFromAttitude(attitude);

      const bool status = FovContour(position, pos_geo, itrf2gcrf_transform_history.At(t).Transposed(),
                                     cone_half_angle, orientation,
                                     field_of_view->num_contour_points(), &contour_history[t]);

      status_history[t] = status;
      const bool previous_status = t > 0 ? status_history[t - 1] : false;
      ApplyIntervalRules(status, previous_status, time_history, t, kDatetimeComparisonTolerance,
                         &field_of_view->intervals(), &num_intervals);
    }
    field_of_view->set_num_intervals(num_intervals);
  }
}

// so_satellite.jl: updateSatelliteEpochStates! — при смене StartTime начальное
// состояние численных спутников (PropagatorType = 7) пересчитывается
// интегрированием от старой эпохи к новой.
void UpdateSatelliteEpochStates(Simulator* simulator, const DateTime& old_start_time) {
  if (old_start_time == simulator->start_time) {
    return;
  }

  bool has_numerical = false;
  for (const std::shared_ptr<Satellite>& satellite : simulator->satellites) {
    if (satellite->propagator_type() == kPropagatorInitialState) {
      has_numerical = true;
      break;
    }
  }
  if (!has_numerical) {
    return;
  }

  const double span_seconds =
      static_cast<double>(simulator->start_time - old_start_time) / 1000.0;

  for (const std::shared_ptr<Satellite>& satellite : simulator->satellites) {
    if (satellite->propagator_type() != kPropagatorInitialState) {
      continue;
    }
    Vec3 position = satellite->epoch_position();
    Vec3 velocity = satellite->epoch_velocity();
    IntegrateNumerical(&position, &velocity, span_seconds, [&](double fraction) {
      const DateTime step_time =
          old_start_time + static_cast<std::int64_t>(span_seconds * 1000.0 * fraction);
      return ItrfToGCRFTransform(step_time, 0.0, simulator->cip_tables).itrf2gcrf;
    });
    satellite->set_epoch_position(position);
    satellite->set_epoch_velocity(velocity);
  }
}
}  // namespace scenario
