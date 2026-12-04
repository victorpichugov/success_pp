// Перенос src/core/transform/geographic2itrf.jl, itrf2geographic.jl,
// itrf2nedTransform.jl, src/core/spaceweather/wraplongitude.jl.
#ifndef SCENARIO_CORE_GEODESY_H_
#define SCENARIO_CORE_GEODESY_H_

#include <vector>

#include "scenario/core/linalg.h"

namespace scenario {

// geographic2itrf.jl: [lat(rad); lon(rad); alt(m)] -> ITRF (m).
Vec3 GeographicToITRF(const Vec3& geographic_coordinates);
Matrix GeographicToITRF(const Matrix& geographic_coordinates);

// itrf2geographic.jl: ITRF (m) -> [lat(rad); lon(rad); alt(m)].
// Широта ищется бисекцией (_fzero_bisect_geodetic, maxiter=100, tol=1e-15).
Vec3 ITRFToGeographic(const Vec3& itrf);
Matrix ITRFToGeographic(const Matrix& itrf);

// itrf2nedTransform.jl: DCM ITRF -> NED по [lat(rad); lon(rad)].
Dcm ITRFToNEDTransform(const Vec3& geographic_coordinates);

// wraplongitude.jl: перевод долготы в диапазон (-maxLon, maxLon].
// Возвращает {was_wrapped, value}.
struct WrapResult {
  bool wrapped = false;
  double value = 0.0;
};
WrapResult WrapLongitude(double longitude, double max_lon);

// _wrap_longitude из so_satellite.jl (обёртка в [-180, 180]).
double WrapLongitude180(double longitude);

}  // namespace scenario

#endif  // SCENARIO_CORE_GEODESY_H_
