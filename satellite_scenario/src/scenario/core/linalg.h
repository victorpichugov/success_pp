// Линейно-алгебраические типы, заменяющие StaticArrays (SVector{3}, SMatrix{3,3},
// Matrix{Float64}, Array{Float64,3}) из Julia-реализации.
//
// Соответствие исходнику:
//   SVector{3,Float64}           -> Vec3
//   SMatrix{3,3,Float64,9}       -> Dcm (матрица направляющих косинусов)
//   Matrix{Float64} (3 x n)      -> Mat3N (истории состояний: колонка = момент)
//   Array{Float64,3} (3 x 3 x n) -> DcmHistory
#ifndef SCENARIO_CORE_LINALG_H_
#define SCENARIO_CORE_LINALG_H_

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace scenario {

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  constexpr Vec3() = default;
  constexpr Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}

  double& operator[](std::size_t i) { return (&x)[i]; }
  double operator[](std::size_t i) const { return (&x)[i]; }

  Vec3& operator+=(const Vec3& rhs) {
    x += rhs.x;
    y += rhs.y;
    z += rhs.z;
    return *this;
  }
  Vec3& operator-=(const Vec3& rhs) {
    x -= rhs.x;
    y -= rhs.y;
    z -= rhs.z;
    return *this;
  }

  friend Vec3 operator+(Vec3 a, const Vec3& b) { return a += b; }
  friend Vec3 operator-(Vec3 a, const Vec3& b) { return a -= b; }
  friend Vec3 operator*(double s, Vec3 a) { return Vec3{a.x * s, a.y * s, a.z * s}; }
  friend Vec3 operator*(Vec3 a, double s) { return s * a; }

  friend bool operator==(const Vec3& lhs, const Vec3& rhs) {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
  }
};

inline double Dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 Cross(const Vec3& a, const Vec3& b) {
  return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double SquaredNorm(const Vec3& v) { return Dot(v, v); }
inline double Norm(const Vec3& v) { return std::sqrt(Dot(v, v)); }
inline double Deg2Rad(double degrees) { return degrees * M_PI / 180.0; }
inline double Rad2Deg(double radians) { return radians * 180.0 / M_PI; }

// Матрица 3x3, row-major: m[row * 3 + col].
struct Dcm {
  std::array<double, 9> m{};

  double& at(int row, int col) { return m[static_cast<std::size_t>(row * 3 + col)]; }
  double at(int row, int col) const {
    return m[static_cast<std::size_t>(row * 3 + col)];
  }

  static inline Dcm Identity() {
    Dcm out;
    out.m = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    return out;
  }
  static inline Dcm Zeros() { return Dcm{}; }

  // Julia: A' (transpose)
  inline Dcm Transposed() const {
    Dcm out;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        out.at(r, c) = at(c, r);
      }
    }
    return out;
  }
};

// Умножение матрицы на вектор (Julia: M * v).
inline Vec3 operator*(const Dcm& matrix, const Vec3& v) {
  return Vec3{matrix.at(0, 0) * v.x + matrix.at(0, 1) * v.y + matrix.at(0, 2) * v.z,
              matrix.at(1, 0) * v.x + matrix.at(1, 1) * v.y + matrix.at(1, 2) * v.z,
              matrix.at(2, 0) * v.x + matrix.at(2, 1) * v.y + matrix.at(2, 2) * v.z};
}

inline bool operator==(const Dcm& lhs, const Dcm& rhs) { return lhs.m == rhs.m; }

inline bool operator!=(const Dcm& lhs, const Dcm& rhs) { return !(lhs == rhs); }

inline Dcm operator*(const Dcm& lhs, const Dcm& rhs) {
  Dcm out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) {
        sum += lhs.at(r, k) * rhs.at(k, c);
      }
      out.at(r, c) = sum;
    }
  }
  return out;
}

// Плоская матрица rows x cols, row-major: истории Position/Velocity (3 x n),
// таблицы эфемерид.
class Matrix {
 public:
  Matrix() = default;
  Matrix(std::size_t rows, std::size_t cols)
      : rows_(rows), cols_(cols), data_(rows * cols, 0.0) {}

  static Matrix Zeros(std::size_t rows, std::size_t cols) { return Matrix(rows, cols); }

  std::size_t rows() const { return rows_; }
  std::size_t cols() const { return cols_; }
  bool empty() const { return rows_ == 0 || cols_ == 0; }

  double& at(std::size_t row, std::size_t col) { return data_[row * cols_ + col]; }
  double at(std::size_t row, std::size_t col) const { return data_[row * cols_ + col]; }

  const double* data() const { return data_.data(); }

  void Resize(std::size_t rows, std::size_t cols) {
    rows_ = rows;
    cols_ = cols;
    data_.assign(rows * cols, 0.0);
  }

  // Julia: copy(A[:, 1:n]) — первые n колонок.
  inline Matrix FirstColumns(std::size_t n) const {
    Matrix out(3, n);
    for (std::size_t c = 0; c < n && c < cols_; ++c) {
      for (std::size_t r = 0; r < 3 && r < rows_; ++r) {
        out.at(r, c) = at(r, c);
      }
    }
    return out;
  }

  inline std::vector<double> Column(std::size_t col) const {
    std::vector<double> out(rows_);
    for (std::size_t r = 0; r < rows_; ++r) {
      out[r] = at(r, col);
    }
    return out;
  }

  inline void SetColumn(std::size_t col, const Vec3& value) {
    for (std::size_t r = 0; r < 3 && r < rows_; ++r) {
      at(r, col) = value[r];
    }
  }

  friend bool operator==(const Matrix& lhs, const Matrix& rhs) {
    return lhs.rows_ == rhs.rows_ && lhs.cols_ == rhs.cols_ && lhs.data_ == rhs.data_;
  }

 private:
  std::size_t rows_ = 0;
  std::size_t cols_ = 0;
  std::vector<double> data_;
};

// История DCM: n матриц 3x3 (Julia Array{Float64,3} размера 3x3xn).
class DcmHistory {
 public:
  DcmHistory() = default;
  explicit DcmHistory(std::size_t n) : n_(n), data_(n * 9, 0.0) {}

  std::size_t size() const { return n_; }
  bool empty() const { return n_ == 0; }

  inline Dcm At(std::size_t index) const {
    Dcm out;
    for (std::size_t i = 0; i < 9; ++i) {
      out.m[i] = data_[index * 9 + i];
    }
    return out;
  }

  inline void SetAt(std::size_t index, const Dcm& value) {
    for (std::size_t i = 0; i < 9; ++i) {
      data_[index * 9 + i] = value.m[i];
    }
  }

  void Resize(std::size_t n) {
    n_ = n;
    data_.assign(n * 9, 0.0);
  }

 private:
  std::size_t n_ = 0;
  std::vector<double> data_;
};

}  // namespace scenario

#endif  // SCENARIO_CORE_LINALG_H_
