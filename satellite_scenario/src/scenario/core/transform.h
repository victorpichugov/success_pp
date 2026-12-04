// Перенос src/core/transform/itrf2gcrfTransform.jl и
// src/core/simulator/transformStatesHistory.jl.
//
// ЗАМЕТКА о переносе: исходник берёт коэффициенты прецессии-нутации из
// бинарного JLD2-файла src/core/transform/aeroCIP2006.jld2 (1600 строк Ax).
// В C++ этот файл недоступен, поэтому реализация принимает набор
// коэффициентов (CipCoefficients) из внешнего источника; функция
// ItrfToGCRFTransformScalar использует их по той же формуле, что и Julia.
#ifndef SCENARIO_CORE_TRANSFORM_H_
#define SCENARIO_CORE_TRANSFORM_H_

#include <cstdint>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/core/time.h"

namespace scenario {

// Строка таблицы CIP: sin-й и cos-й коэффициенты и 14 множителей при
// аргументах нутации (Julia: _Ax_sin, _Ax_cos, _Ax_nut[:, 4:17]).
struct CipRow {
  double sin_coeff = 0.0;
  double cos_coeff = 0.0;
  std::array<double, 14> multipliers{};
};

// Полный набор таблиц aeroCIP2006: строки X, Y, s и границы сегментов
// по степеням tTT (Julia: _AX_SEGMENTS, _AY_SEGMENTS, _AS_SEGMENTS).
struct CipTables {
  std::vector<CipRow> x_rows;
  std::vector<CipRow> y_rows;
  std::vector<CipRow> s_rows;
  // Сегменты: индексы [begin, end) строк для степеней tTT^1..tTT^5.
  std::vector<std::pair<std::size_t, std::size_t>> x_segments;
  std::vector<std::pair<std::size_t, std::size_t>> y_segments;
  std::vector<std::pair<std::size_t, std::size_t>> s_segments;

  // Пустой набор (все коэффициенты нулевые): даёт CIP-модель без
  // прецессии-нутации, ERA и s' сохраняются. Используется в тестах и там,
  // где данные аэрометрических таблиц не загружены.
  static CipTables Empty();
  bool empty() const { return x_rows.empty(); }
};

struct RotationTriple {
  Dcm itrf2gcrf;
  Dcm itrf2tirf;
  Dcm tirf2gcrf;
};

// _itrf2gcrfTransform_scalar! по юлианской дате UT1.
RotationTriple ItrfToGCRFTransformScalar(double jd_ut1, double leap_seconds,
                                         const CipTables& tables);

// itrf2gcrfTransform(time::DateTime, leapSeconds)
RotationTriple ItrfToGCRFTransform(const DateTime& time, double leap_seconds,
                                   const CipTables& tables);

// itrf2gcrfTransform(times::AbstractVector{DateTime}) — истории.
struct RotationHistories {
  DcmHistory itrf2gcrf;
  DcmHistory itrf2tirf;
  DcmHistory tirf2gcrf;
};
RotationHistories ItrfToGCRFTransformHistory(const std::vector<DateTime>& times,
                                             double leap_seconds,
                                             const CipTables& tables);

// calculateGroundStationStateHistory.jl: _compute_omega_itrf_history —
// omega = [0; 0; kEarthAngularVelocity], omegaITRF[t] = ITRF2TIRF[t]' * omega.
Matrix ComputeOmegaITRFHistory(const DcmHistory& itrf2tirf);

// transformStatesHistory.jl: _transform_states_history! c поворотом на
//_history_operator (DCM-история либо TEME->ITRF по времени).
//   direction: Rotation::kDirect (M * v) либо Rotation::kTranspose (M' * v).
//   omega_itrf/inertial_vel могут быть пусты (Nothing в Julia).
enum class Rotation { kDirect, kTranspose };

void TransformStatesHistory(Matrix& out_pos, Matrix& out_vel,
                            const Matrix& in_pos, const Matrix& in_vel,
                            const DcmHistory& history, int num_time_samples,
                            Rotation direction, const Matrix* omega_itrf,
                            Matrix* inertial_vel, int num_blocks);

// То же, но оператор — TEME->ITRF по моментам времени
// (_rotate_history_column! с Val{false} и AbstractVector{DateTime}).
void TransformStatesHistoryTEME(Matrix& out_pos, Matrix& out_vel,
                                const Matrix& in_pos, const Matrix& in_vel,
                                const std::vector<DateTime>& time_history,
                                int num_time_samples);

// _transform_vectors_history! (только векторы, без omega-поправки).
void TransformVectorsHistory(Matrix& out_history, const Matrix& in_history,
                             const DcmHistory& history, int num_time_samples,
                             Rotation direction);

// _add_omega_cross_itrf!: outVel = inVel + sign * omegaITRF x posITRF.
void AddOmegaCrossITRF(Matrix& out_vel, const Matrix& in_vel,
                       const Matrix& omega_itrf, const Matrix& pos_itrf,
                       int num_time_samples, int sign);

// teme2itrfTransform.jl: поворот TEME -> ITRF на угол GMST (используется
// пропагаторами SGP4/SDP4 в advance.jl).
Vec3 TemeToITRF(const Vec3& teme, double jd_ut1);

}  // namespace scenario

#endif  // SCENARIO_CORE_TRANSFORM_H_
