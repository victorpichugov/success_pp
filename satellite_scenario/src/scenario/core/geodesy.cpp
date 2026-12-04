// Перенос geographic2itrf.jl, itrf2geographic.jl, itrf2nedTransform.jl,
// wraplongitude.jl (src/core/transform, src/core/spaceweather).
#include "scenario/core/geodesy.h"

#include <cmath>

#include "scenario/core/constants.h"
#include "scenario/core/time.h"

namespace scenario {
namespace {

constexpr double kPi = M_PI;

// transform.jl: _objectiveFunctionToCalculateGeodeticLatitude
double ObjectiveFunctionToCalculateGeodeticLatitude(double latitude, double radius,
                                                    double radius_delta, double radius_e,
                                                    double eccentricity,
                                                    double latitude_spherical) {
  const double sin_latitude = std::sin(latitude);
  const double sin_spherical = std::sin(latitude_spherical);
  return (radius * sin_spherical +
          (radius_e / std::sqrt(1.0 - std::pow(eccentricity * sin_latitude, 2)) *
           (eccentricity * eccentricity) * sin_latitude)) /
             radius_delta -
         std::tan(latitude);
}

// itrf2geographic.jl: _fzero_bisect_geodetic (maxiter = 100, tol = 1e-15).
double FZeroBisectGeodetic(double a, double b, double tol, double radius,
                           double radius_delta, double radius_e, double eccentricity,
                           double latitude_spherical) {
  double fa = ObjectiveFunctionToCalculateGeodeticLatitude(
      a, radius, radius_delta, radius_e, eccentricity, latitude_spherical);
  for (int iteration = 0; iteration < 100; ++iteration) {
    const double c = (a + b) / 2;
    const double fc = ObjectiveFunctionToCalculateGeodeticLatitude(
        c, radius, radius_delta, radius_e, eccentricity, latitude_spherical);
    if (std::abs(fc) < tol || (b - a) / 2 < tol) {
      return c;
    }
    if (fa * fc < 0) {
      b = c;
    } else {
      a = c;
      fa = fc;
    }
  }
  return (a + b) / 2;
}

}  // namespace

Vec3 GeographicToITRF(const Vec3& geographic_coordinates) {
  // f, R = _wgs84model; e2 = 2f - f^2
  const double f = kWgs84Flattening;
  const double radius = kWgs84Radius;
  const double e2 = 2 * f - f * f;

  const double latitude = geographic_coordinates[0];
  const double longitude = geographic_coordinates[1];
  const double altitude = geographic_coordinates[2];

  const double sin_latitude = std::sin(latitude);
  const double cos_latitude = std::cos(latitude);
  const double sin_longitude = std::sin(longitude);
  const double cos_longitude = std::cos(longitude);

  const double prime_vertical = radius / std::sqrt(1 - e2 * sin_latitude * sin_latitude);

  return Vec3{(prime_vertical + altitude) * cos_latitude * cos_longitude,
              (prime_vertical + altitude) * cos_latitude * sin_longitude,
              (prime_vertical * (1 - e2) + altitude) * sin_latitude};
}

Matrix GeographicToITRF(const Matrix& geographic_coordinates) {
  Matrix result(3, geographic_coordinates.cols());
  for (std::size_t column = 0; column < geographic_coordinates.cols(); ++column) {
    const Vec3 point = GeographicToITRF(Vec3{geographic_coordinates.at(0, column),
                                             geographic_coordinates.at(1, column),
                                             geographic_coordinates.at(2, column)});
    result.SetColumn(column, point);
  }
  return result;
}

Vec3 ITRFToGeographic(const Vec3& itrf) {
  const double radius = kEarthEquatorialRadiusTransform;
  const double eccentricity = kEarthEccentricity;

  const double x = itrf[0];
  const double y = itrf[1];
  const double z = itrf[2];

  const double r = std::sqrt(x * x + y * y + z * z);
  const double latitude_spherical =
      std::asin(std::fmin(1.0, std::fmax(-1.0, z / r)));
  const double longitude_spherical = std::atan2(y, x);

  if (std::abs(latitude_spherical) == kPi / 2) {
    const double b = radius * std::sqrt(1 - eccentricity * eccentricity);
    return Vec3{kPi / 2, longitude_spherical, r - b};
  }

  const double radius_delta = r * std::cos(latitude_spherical);
  const double latitude_geodetic = FZeroBisectGeodetic(
      -kPi / 2, kPi / 2, 1e-15, r, radius_delta, radius, eccentricity, latitude_spherical);

  const double c =
      radius / std::sqrt(1 - std::pow(eccentricity * std::sin(latitude_geodetic), 2));
  const double altitude = radius_delta / std::cos(latitude_geodetic) - c;

  return Vec3{latitude_geodetic, longitude_spherical, altitude};
}

Matrix ITRFToGeographic(const Matrix& itrf) {
  Matrix result(3, itrf.cols());
  for (std::size_t column = 0; column < itrf.cols(); ++column) {
    const Vec3 point = ITRFToGeographic(
        Vec3{itrf.at(0, column), itrf.at(1, column), itrf.at(2, column)});
    result.SetColumn(column, point);
  }
  return result;
}

Dcm ITRFToNEDTransform(const Vec3& geographic_coordinates) {
  const double latitude = geographic_coordinates[0];
  const double longitude = geographic_coordinates[1];

  const double sin_longitude = std::sin(longitude);
  const double cos_longitude = std::cos(longitude);
  const double sin_phi = std::sin(latitude);
  const double cos_phi = std::cos(latitude);

  Dcm out;
  // Julia SMatrix заполняется по колонкам (столбец 1: -cl*s_phi, -sl, -cl*c_phi),
  // в векторизованной версии это явно: [1,1]=-cl*s_phi, [2,1]=-sl, [3,1]=-cl*c_phi,
  // [1,2]=-sl*s_phi, [2,2]=cl, [3,2]=-sl*c_phi, [1,3]=c_phi, [2,3]=0, [3,3]=-s_phi.
  out.at(0, 0) = -cos_longitude * sin_phi;
  out.at(1, 0) = -sin_longitude;
  out.at(2, 0) = -cos_longitude * cos_phi;
  out.at(0, 1) = -sin_longitude * sin_phi;
  out.at(1, 1) = cos_longitude;
  out.at(2, 1) = -sin_longitude * cos_phi;
  out.at(0, 2) = cos_phi;
  out.at(1, 2) = 0.0;
  out.at(2, 2) = -sin_phi;
  return out;
}

WrapResult WrapLongitude(double longitude, double max_lon) {
  bool wrapped = false;
  double value = longitude;

  // Julia: maxLon in (180, pi) / maxLon in (360, 2pi)
  if (max_lon == 180.0 || max_lon == M_PI) {
    if (value > max_lon || value < -max_lon) {
      const double remainder = std::fmod(value, 2 * max_lon);
      // fix(x) = x > 0 ? floor(x) : ceil(x)
      const double divisor = remainder / max_lon;
      const double fixed = divisor > 0 ? std::floor(divisor) : std::ceil(divisor);
      value = remainder - (2 * max_lon) * fixed;
      wrapped = true;
    }
  } else if (max_lon == 360.0 || max_lon == 2 * M_PI) {
    if (value > max_lon || value < 0) {
      value = std::fmod(value, max_lon);
      if (value < 0) {
        value += max_lon;
      }
      wrapped = true;
    }
  }
  return WrapResult{wrapped, value};
}

double WrapLongitude180(double longitude) {
  return WrapLongitude(longitude, 180.0).value;
}

}  // namespace scenario
