// Физические и численные константы, перенесённые из Julia-реализации:
// src/core/simulator/sim_constants.jl, src/core/transform/transform.jl,
// src/core/propagators/propagators.jl, src/core/numericalpropagator/
// so_numericalpropagator.jl.
//
// Значения сохранены дословно, включая расхождения между файлами
// (например Eccentricity в sim_constants.jl и transform.jl различаются в
// последнем разряде — сохранено так, как в источнике).
#ifndef SCENARIO_CORE_CONSTANTS_H_
#define SCENARIO_CORE_CONSTANTS_H_

#include <cmath>

namespace scenario {

// sim_constants.jl
inline constexpr double kEquatorialRadius = 6378137.0;
inline constexpr double kEarthEquatorialRadius = kEquatorialRadius;
inline constexpr double kEarthEccentricitySim = 0.0818191908426;
inline constexpr double kEarthPolarRadius =
    kEarthEquatorialRadius * std::sqrt(1.0 - kEarthEccentricitySim * kEarthEccentricitySim);
inline constexpr double kEarthRa2 = kEarthEquatorialRadius * kEarthEquatorialRadius;
inline constexpr double kEarthRb2 = kEarthPolarRadius * kEarthPolarRadius;
inline constexpr double kEarthRa4 = kEarthRa2 * kEarthRa2;

// transform.jl: константы, используемые geographic2itrf / itrf2geographic
inline constexpr double kEarthEquatorialRadiusTransform = 6378137.0;
inline constexpr double kEarthEccentricity = 0.081819221456;

// spaceweather.jl: _wgs84model = 1/298.257223563, 6378137
inline constexpr double kWgs84Flattening = 1.0 / 298.257223563;
inline constexpr double kWgs84Radius = 6378137.0;

// propagators.jl
inline constexpr double kMuEarth = 3.986005e14;
inline constexpr double kOmegaEDot = 7.2921151467e-5;
inline constexpr double kInclinationRef = 54.0 * M_PI / 180.0;
inline constexpr double kTleMeanMotionToRadPerMin = M_PI / 3.0;

// so_numericalpropagator.jl
inline constexpr double kEarthAngularVelocity = 0.0000729211585530;

// so_satellite_scenario.jl
inline constexpr double kSscMu = 398600.4418e9;
inline constexpr int kSscDefaultNumSamples = 100;
inline constexpr double kSscDefaultTrajSampleSeconds = 60.0;
inline constexpr double kSscTleMeanMotionRevPerDay = 240.0;
inline constexpr double kSscDeepSpaceMeanMotion = 1440.0 / 225.0;

// sim_constants.jl: допуски сравнения DateTime (секунды)
inline constexpr double kDatetimeComparisonTolerance = 1e-3;
inline constexpr double kDatetimeTolerance = 1e-3;

// Julia eps() = eps(Float64): нижняя граница @between :MarkerSize в
// so_groundstation.jl / _satellite_range(:MarkerSize, ..., eps(), 30).
inline constexpr double kJuliaEps = 2.220446049250313e-16;

// Координатные рамки историй состояний (objectStateHistory.jl: AssetStateFrames)
inline constexpr const char* const kAssetStateFrames[] = {"inertial", "geographic",
                                                          "ecef"};

}  // namespace scenario

#endif  // SCENARIO_CORE_CONSTANTS_H_
