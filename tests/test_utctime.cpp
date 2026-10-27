#include <cassert>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include "math/units/UTCTime.h"

int main() {
    std::cout << "Running test_utctime..." << std::endl;

    // Normal operation with subsecond overflow
    ams::util::math::UTCTime t1{
        std::chrono::seconds{10},
        ams::util::math::Femtoseconds{1'500'000'000'000'000LL}
    };
    assert(t1.getIntegralSeconds().count() == 11);
    assert(t1.getFractionalFemtoseconds().count() == 500'000'000'000'000LL);

    // Negative fractional part shifts 1s
    ams::util::math::UTCTime t2{
        std::chrono::seconds{10},
        ams::util::math::Femtoseconds{-500'000'000'000'000LL}
    };
    assert(t2.getIntegralSeconds().count() == 9);
    assert(t2.getFractionalFemtoseconds().count() == 500'000'000'000'000LL);

    // Checked overflow when integral seconds is max and fraction overflows
    bool caught_overflow = false;
    try {
        ams::util::math::UTCTime t_overflow{
            std::chrono::seconds::max(),
            ams::util::math::Femtoseconds{std::femto::den}
        };
    } catch (const std::overflow_error&) {
        caught_overflow = true;
    }
    assert(caught_overflow);

    // Checked underflow when integral seconds is min and negative fraction borrows
    bool caught_underflow = false;
    try {
        ams::util::math::UTCTime t_underflow{
            std::chrono::seconds::min(),
            ams::util::math::Femtoseconds{-1}
        };
    } catch (const std::underflow_error&) {
        caught_underflow = true;
    }
    assert(caught_underflow);

    std::cout << "test_utctime passed." << std::endl;
    return 0;
}
