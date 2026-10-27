#include <cassert>
#include <cmath>
#include <iostream>

#include "math/geometry/LLAPoint.h"
#include "math/geometry/RangeAzEl.h"
#include "math/units/Degree.h"
#include "math/units/Meters.h"
#include "math/units/Radian.h"
#include "math/units/UTCTime.h"

int main() {
    std::cout << "Running ams-math baseline verification test..." << std::endl;

    ams::util::math::Meters m1(100.0);
    assert(m1.valueMeters() == 100.0);

    ams::util::math::Degree deg(180.0);
    double rad = deg.valueRadians();
    assert(std::abs(rad - 3.141592653589793) < 1e-6);

    std::cout << "Baseline verification test passed." << std::endl;
    return 0;
}
