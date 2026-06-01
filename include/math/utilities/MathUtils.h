/// \file MathUtils.h
/// \brief A file containing generic math utilities that don't have a specific place.
/// This file contains generic math utilities that don't have a specific place.

#ifndef MATH_UTILS_H_
#define MATH_UTILS_H_

// C/C++ includes
#include <limits>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \brief Determine if value is close enough to zero. Intended to prevent precision errors.
	/// This was placed here because build dependencies require it to be outside the MathUtil.h file.
	/// \param[in] value Value to be tested for near zero.
	/// \param[in] margin Margin of error to accept as zero.
	/// \return True if value is within margin to zero, otherwise returns false.
	bool isNearZero(const double value, const double margin = std::numeric_limits<double>::epsilon());

	/// \brief Determine if value is close enough to zero. Intended to prevent precision errors.
	/// This was placed here because build dependencies require it to be outside the MathUtil.h file.
	/// \param[in] value Value to be tested for near zero.
	/// \param[in] margin Margin of error to accept as zero.
	/// \return True if value is within margin to zero, otherwise returns false.
	bool isNearZero(const float value, const float margin = std::numeric_limits<float>::epsilon());

	/// \brief Determines if value is in between 2 values inclusively.
	/// \param[in] value Value to test if it is in between the min and max.
	/// \param[in] minValue The lower boundary of the range.
	/// \param[in] maxValue The upper boundary of the range.
	/// \return Returns true if the value is equal to or in between the min and max values, otherwise returns false.
	bool isBetween(const double value, const double minValue, const double maxValue);

	/// \brief Determine if x is close enough to y. Intended to prevent precision errors.
	/// \param[in] x Value suspected of precision error.
	/// \param[in] y Targeted value.
	/// \param[in] margin The margin of error that is acceptable.
	/// \return Returns true if x is within the margin of y, otherwise false is returned.
	bool isNear(const double x, const double y, const double margin = std::numeric_limits<double>::epsilon());

	/// \brief Determine if x is close enough to y. Intended to prevent precision errors.
	/// \param[in] x Value suspected of precision error.
	/// \param[in] y Targeted value.
	/// \param[in] margin The margin of error that is acceptable.
	/// \return Returns true if x is within the margin of y, otherwise false is returned.
	bool isNear(const float x, const float y, const float margin = std::numeric_limits<float>::epsilon());

	/// \brief Computes the area of intersection of two circles
	/// \param[in] r1 the radius of the first circle
	/// \param[in] r2 the radius of the second circle
	/// \param[in] d the center-to-center separation of the two cirecles
	/// \return the area of intersection
	double areaOfIntersectionOfTwoCircles(double r1, double r2, double d);
} // namespace ams::util::math

#endif
