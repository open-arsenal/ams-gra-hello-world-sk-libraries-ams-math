#include <cassert>
#include <cmath>
#include <iostream>

#include "math/linearalgebra/CovarianceMatrix.h"
#include "math/linearalgebra/Vector.h"
#include "math/utilities/CoordinateTransformUtils.h"

int main() {
    std::cout << "Running test_dcm_transforms..." << std::endl;

    using namespace ams::util::math;
    using namespace ams::util::math::coordinateTransform;

    constexpr double lat = 0.5; // ~28.6 degrees
    constexpr double lon = -1.4; // ~-80.2 degrees

    // 1. Round-trip covariance transformation: NED -> ECEF -> NED
    linearalgebra::CovarianceMatrix<double, 6> covNED;
    for (size_t i = 0; i < 6; ++i) {
        covNED(i, i) = 10.0 * (static_cast<double>(i) + 1.0);
    }
    // Add off-diagonal correlation
    covNED(0, 1) = 2.0;
    covNED(1, 0) = 2.0;
    covNED(3, 4) = 0.5;
    covNED(4, 3) = 0.5;

    linearalgebra::CovarianceMatrix<double, 6> covRoundTrip = covNED;
    nedToECEFCovariance(covRoundTrip, lat, lon);
    ecefToNEDCovariance(covRoundTrip, lat, lon);

    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            assert(std::abs(covRoundTrip(i, j) - covNED(i, j)) < 1e-6);
        }
    }

    // 2. Verify getSphericalCovarianceFromECEF uses valid DCM
    linearalgebra::Vector<double, 6> observerECEF;
    observerECEF.at(0) = 6378137.0; // on equator at prime meridian
    observerECEF.at(1) = 0.0;
    observerECEF.at(2) = 0.0;
    observerECEF.at(3) = 0.0;
    observerECEF.at(4) = 0.0;
    observerECEF.at(5) = 0.0;

    linearalgebra::Vector<double, 6> targetECEF = observerECEF;
    targetECEF.at(1) += 1000.0; // 1km East offset
    targetECEF.at(2) += 1000.0; // 1km North offset

    linearalgebra::CovarianceMatrix<double, 6> covECEF;
    for (size_t i = 0; i < 6; ++i) {
        covECEF(i, i) = 25.0;
    }

    auto covSpherical = getSphericalCovarianceFromECEF(observerECEF, targetECEF, covECEF);

    // Variances on diagonal must be positive and finite
    for (size_t i = 0; i < 6; ++i) {
        assert(std::isfinite(covSpherical(i, i)));
        assert(covSpherical(i, i) > 0.0);
    }

    std::cout << "test_dcm_transforms passed." << std::endl;
    return 0;
}
