/// \file MathUtils.cpp
/// \brief Implementation of MathUtils.h

// Related includes
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

// C/C++ includes
#include <cmath>
#include <limits>
#include <algorithm>

// External Library Headers
#include <iostream>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	bool isNearZero(const double value, const double margin)
	{
		return std::abs(value) <= margin * std::max(1.0, std::abs(value));
	}

	// ------------------------------------------------------------------------------------------------
	bool isNearZero(const float value, const float margin)
	{
		return std::abs(value) <= margin * std::max(1.0f, std::abs(value));
	}

	// ------------------------------------------------------------------------------------------------
	bool isBetween(const double value, const double minValue, const double maxValue)
	{
		return (minValue <= value && value <= maxValue);
	}

	// ------------------------------------------------------------------------------------------------
	bool isNear(const double x, const double y, const double margin)
	{
		return std::abs(x - y) <= margin * std::max(1.0, std::max(std::abs(x), std::abs(y)));
	}

	// ------------------------------------------------------------------------------------------------
	bool isNear(const float x, const float y, const float margin)
	{
		return std::abs(x - y) <= margin * std::max(1.0f, std::max(std::abs(x), std::abs(y)));
	}

	// ------------------------------------------------------------------------------------------------
	double areaOfIntersectionOfTwoCircles(double r1, double r2, double d)
	{
		// This function computes the area of intersection of two circles given
		// their radii and center - to - center separation.Follows method of :
		// https://diego.assencio.com/?index=8d6ca3d82151bad815f78addf9b5c1c6

		// Define default return value
		double area = 0.0;

		// All values must be non-negative
		if(r1 < 0.0 || r2 < 0.0 || d < 0.0)
		{
			std::cerr << "WARNING: " << constants::NEGATIVE_DIMENSION_MSG << "\n";
		}
		else
		{
			// The only assumption for this problem is that r1 >= r2
			// make sure r1 >= r2
			if(r1 < r2)
			{
				const double temp = r1;
				r1 = r2;
				r2 = temp;
			}

			// If the circles are far enough apart they don't intersect, area = 0
			if(d >= (r1 + r2))
			{
				// Do nothing, keep area at 0
			}
			// If one circle encompasses the other, use the area of the smaller circle
			else if(d <= (r1 - r2))
			{
				area = constants::PI * r2 * r2;
			}
			// Otherwise, need to do real math.
			else
			{
				const double r1Squared = r1 * r1;
				const double r2Squared = r2 * r2;
				const double d1 = (r1Squared - r2Squared + d * d) / constants::DOUBLE / d; // always positive. Division by zero protected by else if
				const double d2 = d - d1;												   // may be negative
				const double r1SquaredMinusd1Squared = r1Squared - d1 * d1;
				const double r2SquaredMinusd2Squared = r2Squared - d2 * d2;

				// Guard against imaginary numbers (should never happen)
				if(r1SquaredMinusd1Squared >= 0.0 && r2SquaredMinusd2Squared >= 0.0)
				{
					area = r1Squared * std::acos(d1 / r1) - d1 * std::sqrt(r1SquaredMinusd1Squared) + r2Squared * std::acos(d2 / r2)
						   - d2 * std::sqrt(r2SquaredMinusd2Squared);
				}
				else
				{
					std::cerr << "WARNING: " << constants::IMAGINARY_AREA_MSG << "\n";
				}
			}
		}

		return area;
	}
} // namespace ams::util::math
