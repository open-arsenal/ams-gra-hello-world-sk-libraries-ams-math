#include <cassert>
#include <cmath>
#include <iostream>

#include "math/geometry/Geometry.h"
#include "math/utilities/Constants.h"

int main() {
    std::cout << "Running test_aspect_lead_angle..." << std::endl;

    using namespace ams::util::math;
    using namespace ams::util::math::geometry;
    using namespace ams::util::math::constants;

    constexpr double deg2rad = PI / 180.0;
    constexpr double rad2deg = 180.0 / PI;

    // Direct circular separation across the +/- 180 degree seam
    double diff1 = std::abs(wrap_pi_pi((-170.0 * deg2rad) - (170.0 * deg2rad))) * rad2deg;
    assert(std::abs(diff1 - 20.0) < 1e-6);

    double diff2 = std::abs(wrap_pi_pi((-179.0 * deg2rad) - (179.0 * deg2rad))) * rad2deg;
    assert(std::abs(diff2 - 2.0) < 1e-6);

    // wrap_0_pi normalization
    assert(std::abs(wrap_0_pi(200.0 * deg2rad) * rad2deg - 160.0) < 1e-6);
    assert(std::abs(wrap_0_pi(-30.0 * deg2rad) * rad2deg - 30.0) < 1e-6);

    // computeAspectAndLeadAngle across seam
    double heading1 = 170.0 * deg2rad;
    double heading2 = -170.0 * deg2rad;
    double bearing = 170.0 * deg2rad;
    double aspect = 0.0;
    double lead = 0.0;

    computeAspectAndLeadAngle(heading1, heading2, bearing, aspect, lead);
    // Lead angle is angular difference between bearing (170 deg) and heading2 (-170 deg) = 20 deg
    assert(std::abs(lead * rad2deg - 20.0) < 1e-6);

    std::cout << "test_aspect_lead_angle passed." << std::endl;
    return 0;
}
