// Перенос MakimaSpline из src/core/propagators/ephemeris.jl (интерполяция
// эфемерид, Akima/Makima с экстраполяцией по касательной на концах) и
// src/core/simulator/pchip.jl в части, используемой историями состояний.
#ifndef SCENARIO_PROPAGATORS_MAKIMA_H_
#define SCENARIO_PROPAGATORS_MAKIMA_H_

#include <vector>

#include "scenario/core/tables.h"
#include "scenario/core/time.h"

namespace scenario {

class MakimaSpline {
 public:
  MakimaSpline() = default;

  // Julia: MakimaSpline(ref, times, x, y, slopes, tderiv). Проверяет длины
  // (сообщения об ошибках — как в исходнике), x[1] == 0, сортировку times.
  MakimaSpline(const DateTime& ref, std::vector<DateTime> times,
               std::vector<double> x, Matrix y);

  // Julia: MakimaSpline(df::DataFrame) — ref = first(times), x в секундах от ref.
  explicit MakimaSpline(const Table& table);

  bool empty() const { return x_.empty(); }

  // Значение j-й колонки в момент t (Julia: _makimaAt).
  double At(std::size_t column, const DateTime& t) const;
  // _makimaFill!: все колонки в вектор.
  std::vector<double> Fill(const DateTime& t) const;

  std::size_t ncolumns() const { return ncolumns_; }

 private:
  double Time(const DateTime& t) const;
  double AtInternal(std::size_t column, double t_sec) const;

  DateTime ref_;
  std::vector<DateTime> times_;
  std::vector<double> x_;
  Matrix y_;             // n x ncols
  Matrix slopes_;        // (n-1) x ncols
  Matrix tderiv_;        // n x ncols
  std::size_t ncolumns_ = 0;
};

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_MAKIMA_H_
