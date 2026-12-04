// Перенос MakimaSpline из ephemeris.jl (интерполяция Akima/Makima с
// экстраполяцией по касательной на концах, узлы x в секундах от ref).
#include "scenario/propagators/makima.h"

#include <algorithm>
#include <cmath>
#include <string>

#include "scenario/core/validation.h"

namespace scenario {
namespace {

std::string SizeString(std::size_t rows, std::size_t cols) {
  return "(" + std::to_string(rows) + ", " + std::to_string(cols) + ")";
}

}  // namespace

MakimaSpline::MakimaSpline(const DateTime& ref, std::vector<DateTime> times,
                           std::vector<double> x, Matrix y) {
  // MakimaSpline(ref, times, x, y, slopes, tderiv): проверки размеров.
  const std::size_t n = times.size();
  const std::size_t ncols = y.cols();

  if (x.size() != n) {
    throw ScenarioError("`x` имеет длину " + std::to_string(x.size()) +
                        ", ожидалось n=" + std::to_string(n) +
                        " (число узлов `times`)");
  }
  if (y.rows() != n) {
    throw ScenarioError("`y` имеет размер " + SizeString(y.rows(), y.cols()) +
                        ", ожидалось " + SizeString(n, ncols));
  }

  const std::size_t nslopes = n >= 1 ? n - 1 : 0;
  slopes_.Resize(nslopes, ncols);
  tderiv_.Resize(n, ncols);
  ncolumns_ = ncols;

  if (n >= 2 && !std::is_sorted(times.begin(), times.end())) {
    throw ScenarioError(
        "`times` должен быть упорядочен по возрастанию: интерполяция идёт через "
        "searchsorted");
  }
  if (n >= 1 && x[0] != 0.0) {
    throw ScenarioError(
        "`x` должен начинаться с 0 (узлы отсчитаны от `ref`), получено x[1]=" +
        std::to_string(x[0]));
  }

  ref_ = ref;
  times_ = std::move(times);
  x_ = std::move(x);
  y_ = std::move(y);

  // Значения slopes/tdderiv — как в конструкторе от DataFrame (n >= 3).
  if (n >= 3) {
    for (std::size_t j = 0; j < ncols; ++j) {
      for (std::size_t i = 0; i + 1 < n; ++i) {
        slopes_.at(i, j) = (y_.at(i + 1, j) - y_.at(i, j)) / (x_[i + 1] - x_[i]);
      }
      std::vector<double> m_ext(n + 3);
      for (std::size_t i = 0; i + 1 < n; ++i) {
        m_ext[i + 2] = slopes_.at(i, j);
      }
      m_ext[1] = 2 * slopes_.at(0, j) - slopes_.at(1, j);
      m_ext[0] = 2 * m_ext[1] - m_ext[2];
      m_ext[n + 1] = 2 * slopes_.at(n - 2, j) - slopes_.at(n - 3, j);
      m_ext[n + 2] = 2 * m_ext[n + 1] - m_ext[n];

      for (std::size_t i = 0; i < n; ++i) {
        const double w1 = std::abs(m_ext[i + 3] - m_ext[i + 2]) +
                          0.5 * std::abs(m_ext[i + 3] + m_ext[i + 2]);
        const double w2 =
            std::abs(m_ext[i + 1] - m_ext[i]) + 0.5 * std::abs(m_ext[i + 1] + m_ext[i]);
        if (w1 + w2 < 1e-30) {
          tderiv_.at(i, j) = (m_ext[i + 1] + m_ext[i + 2]) / 2;
        } else {
          tderiv_.at(i, j) = (w1 * m_ext[i + 1] + w2 * m_ext[i + 2]) / (w1 + w2);
        }
      }
    }
  }
}

MakimaSpline::MakimaSpline(const Table& table) {
  // MakimaSpline(df::DataFrame)
  const std::vector<DateTime>& times = table.time();
  const std::size_t n = times.size();

  std::vector<std::string> coord_cols;
  for (const std::string& name : table.column_names()) {
    if (name != "Time") {
      coord_cols.push_back(name);
    }
  }
  const std::size_t ncols = coord_cols.size();

  DateTime ref = n > 0 ? times[0] : DateTime(2000, 1, 1);

  std::vector<double> x(n);
  for (std::size_t i = 0; i < n; ++i) {
    x[i] = static_cast<double>(times[i] - ref) / 1000.0;
  }

  Matrix y(n, ncols);
  for (std::size_t j = 0; j < ncols; ++j) {
    const std::vector<double>& column = table.Column(coord_cols[j]);
    for (std::size_t i = 0; i < n; ++i) {
      y.at(i, j) = column[i];
    }
  }

  *this = MakimaSpline(ref, times, x, y);
}

double MakimaSpline::Time(const DateTime& t) const {
  return static_cast<double>(t - ref_) / 1000.0;
}

double MakimaSpline::At(std::size_t column, const DateTime& t) const {
  return AtInternal(column, Time(t));
}

double MakimaSpline::AtInternal(std::size_t j, double t_sec) const {
  // _makimaAt
  const std::size_t n = x_.size();
  if (n == 0) {
    return 0.0;
  }
  if (n == 1) {
    return y_.at(0, j);
  }
  if (n == 2) {
    const double h = x_[1] - x_[0];
    const double slope = h > 0 ? (y_.at(1, j) - y_.at(0, j)) / h : 0.0;
    return y_.at(0, j) + slope * (t_sec - x_[0]);
  }

  if (t_sec <= x_[0]) {
    return y_.at(0, j) + tderiv_.at(0, j) * (t_sec - x_[0]);
  }
  if (t_sec >= x_[n - 1]) {
    const double h = x_[n - 1] - x_[n - 2];
    const double m_last = slopes_.at(n - 2, j);
    const double c = (3 * m_last - 2 * tderiv_.at(n - 2, j) - tderiv_.at(n - 1, j)) / h;
    const double d =
        (tderiv_.at(n - 2, j) + tderiv_.at(n - 1, j) - 2 * m_last) / (h * h);
    const double deriv_end = tderiv_.at(n - 2, j) + 2 * c * h + 3 * d * h * h;
    return y_.at(n - 1, j) + deriv_end * (t_sec - x_[n - 1]);
  }

  std::size_t idx =
      static_cast<std::size_t>(std::lower_bound(x_.begin(), x_.end(), t_sec) - x_.begin());
  if (idx == 0) {
    idx = 1;
  }
  const std::size_t i = idx - 1;

  const double h = x_[i + 1] - x_[i];
  const double m_i = slopes_.at(i, j);

  const double a = y_.at(i, j);
  const double b = tderiv_.at(i, j);
  const double c = (3 * m_i - 2 * tderiv_.at(i, j) - tderiv_.at(i + 1, j)) / h;
  const double d = (tderiv_.at(i, j) + tderiv_.at(i + 1, j) - 2 * m_i) / (h * h);

  const double dt = t_sec - x_[i];
  return a + b * dt + c * dt * dt + d * dt * dt * dt;
}

std::vector<double> MakimaSpline::Fill(const DateTime& t) const {
  // _makimaFill!
  std::vector<double> out(ncolumns_);
  if (ncolumns_ == 0) {
    return out;
  }

  const auto it = std::upper_bound(times_.begin(), times_.end(), t);
  if (it != times_.begin()) {
    const std::size_t k = static_cast<std::size_t>(it - times_.begin()) - 1;
    if (times_[k] == t) {
      for (std::size_t j = 0; j < ncolumns_; ++j) {
        out[j] = y_.at(k, j);
      }
      return out;
    }
  }

  const double t_sec = Time(t);
  for (std::size_t j = 0; j < ncolumns_; ++j) {
    out[j] = AtInternal(j, t_sec);
  }
  return out;
}

}  // namespace scenario
