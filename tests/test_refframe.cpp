#include <cassert>
#include <cmath>
#include <iostream>

#include "math/geometry/Geometry.h"
#include "math/geometry/RefFrame.h"
#include "math/utilities/Constants.h"

int main() {
    std::cout << "Running test_refframe..." << std::endl;

    using namespace ams::util::math;
    using namespace ams::util::math::geometry;
    using namespace ams::util::math::constants;

    constexpr double deg2rad = PI / 180.0;

    // Platform at latitude 0, longitude 0, altitude 1000m, heading North (0 rad)
    RefFrame frame;
    frame.set_LLA_RPH(0.0, 0.0, 1000.0, 0.0, 0.0, 0.0);

    // 1. Zero-displacement sensor frame preserves platform ECEF origin
    RangeAzEl zero_rae{0.0, 0.0, 0.0, 0.0};
    EcefPoint origin = frame.project(zero_rae);
    EcefPoint expected_origin = lla2ecef(0.0, 0.0, 1000.0);

    assert(std::abs(origin[0] - expected_origin[0]) < 1e-6);
    assert(std::abs(origin[1] - expected_origin[1]) < 1e-6);
    assert(std::abs(origin[2] - expected_origin[2]) < 1e-6);

    // 2. Round-trip conversion fidelity: ecefToRefFrame / refFrameToECEF
    Vector3d local_offset = makeVector({500.0, -200.0, 100.0});
    EcefPoint world_pt = frame.refFrameToECEF(local_offset);
    Vector3d recovered = frame.ecefToRefFrame(world_pt);

    assert(std::abs(recovered[0] - local_offset[0]) < 1e-6);
    assert(std::abs(recovered[1] - local_offset[1]) < 1e-6);
    assert(std::abs(recovered[2] - local_offset[2]) < 1e-6);

    // 3. Project with 1000m range straight North (az=0, el=0)
    RangeAzEl north_rae{1000.0, 0.0, 0.0, 0.0};
    EcefPoint north_ecef = frame.project(north_rae);
    Vector3d north_local = frame.ecefToRefFrame(north_ecef);

    assert(std::abs(north_local[0] - 1000.0) < 1e-6);
    assert(std::abs(north_local[1] - 0.0) < 1e-6);
    assert(std::abs(north_local[2] - 0.0) < 1e-6);

    std::cout << "test_refframe passed." << std::endl;
    return 0;
}
