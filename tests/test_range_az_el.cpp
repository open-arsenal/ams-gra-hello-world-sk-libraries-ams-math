#include <cassert>
#include <iostream>
#include <stdexcept>

#include "math/geometry/RangeAzEl.h"

int main() {
    std::cout << "Running test_range_az_el..." << std::endl;

    // AzEl indexed read and mutation
    AzEl ae{1.25, -0.75};
    assert(ae[AzEl::Az] == 1.25);
    assert(ae[AzEl::El] == -0.75);

    ae[AzEl::Az] = 2.5;
    ae[AzEl::El] = 0.5;
    assert(ae.az == 2.5);
    assert(ae.el == 0.5);

    bool threw = false;
    try {
        [[maybe_unused]] double val = ae[AzEl::N];
    } catch (const std::out_of_range&) {
        threw = true;
    }
    assert(threw);

    // RangeAzEl indexed read and mutation
    RangeAzEl rae{1000.0, 0.1, -0.2, 50.0};
    assert(rae[RangeAzEl::Range] == 1000.0);
    assert(rae[RangeAzEl::Az] == 0.1);
    assert(rae[RangeAzEl::El] == -0.2);
    assert(rae[RangeAzEl::RangeRate] == 50.0);

    rae[RangeAzEl::Range] = 2000.0;
    rae[RangeAzEl::RangeRate] = -10.0;
    assert(rae.range == 2000.0);
    assert(rae.rangerate == -10.0);

    threw = false;
    try {
        [[maybe_unused]] double val = rae[RangeAzEl::N];
    } catch (const std::out_of_range&) {
        threw = true;
    }
    assert(threw);

    std::cout << "test_range_az_el passed." << std::endl;
    return 0;
}
