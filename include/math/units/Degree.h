/// \file Degree.h
/// \brief Defines the interface for Degrees.
/// This file contains the interface for Degrees. It allows
/// conversion between Degrees and Radians.

#ifndef _DEGREE_H_
#define _DEGREE_H_

// C/C++ includes
#include <cmath>

// Project Includes
#include <math/units/IAngle.h>
#include <math/units/UnitConversions.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Degree
	/// \brief a class of operations and functions for angles in Degrees
	class Degree : public IAngle
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in degrees.
		/// \param[in] aOther The angle as a double.
		explicit Degree(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IAngle constructor
		/// \param[in] aOther The angle value as an IAngle.
		explicit Degree(const IAngle& aOther) : mValue(aOther.valueDegrees())
		{
		}

		/// \brief Returns the value of the current angle as a degree.
		/// \return A double representing the angle in degrees.
		double valueDegrees() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current angle as a degree.
		/// \return A double representing the angle in radians.
		double valueRadians() const override
		{
			return DegToRad(mValue);
		}

		/// \brief Converts the angle to one thats between 0 and 360 degrees.
		/// \remark Implementation specific.
		/// \return An angle thats normalized.
		IAngle& normalize() override
		{
			if(mValue < 0)
			{
				mValue = constants::DEGREES_IN_CIRCLE - fmod(fabs(mValue), constants::DEGREES_IN_CIRCLE);
			}
			else
			{
				mValue = fmod(mValue, constants::DEGREES_IN_CIRCLE);
			}
			return *this;
		}

		/// \brief Operator equals for Degree and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Degree object.
		Degree& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be set.
		/// \return This as a Degree object.
		Degree& operator=(const IAngle& aOther)
		{
			mValue = aOther.valueDegrees();
			return *this;
		}

		/// \brief Positive operator for Degree.
		/// \return This as a Degree object.
		const Degree& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Degree.
		/// \return This as a Degree object.
		Degree operator-() const
		{
			return Degree(-mValue);
		}

		/// \brief Addition operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be added.
		/// \return The result as a Degree object.
		Degree operator+(const IAngle& aOther) const
		{
			return Degree(mValue + aOther.valueDegrees());
		}

		/// \brief Addition equals operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be added.
		/// \return This as a Degree object.
		Degree& operator+=(const IAngle& aOther)
		{
			mValue += aOther.valueDegrees();
			return *this;
		}

		/// \brief Subtraction operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be subtracted.
		/// \return The result as a Degree object.
		Degree operator-(const IAngle& aOther) const
		{
			return Degree(mValue - aOther.valueDegrees());
		}

		/// \brief Subtraction equals operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be subtracted.
		/// \return This as a Degree object.
		Degree& operator-=(const IAngle& aOther)
		{
			mValue -= aOther.valueDegrees();
			return *this;
		}

		/// \brief Multiplication operator for Degree and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Degree object.
		Degree operator*(double aOther) const
		{
			return Degree(mValue * aOther);
		}

		/// \brief Multiplication operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be multiplied.
		/// \return This as a Degree object.
		Degree operator*(const IAngle& aOther) const
		{
			return Degree(mValue * aOther.valueDegrees());
		}

		/// \brief Multiplication equals operator for Degree and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Degree object.
		Degree& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be multiplied.
		/// \return This as a Degree object.
		Degree& operator*=(const IAngle& aOther)
		{
			mValue *= aOther.valueDegrees();
			return *this;
		}

		/// \brief Division operator for Degree and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Degree object.
		Degree operator/(double aOther) const
		{
			return Degree(mValue / aOther);
		}

		/// \brief Division operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be divided.
		/// \return This as a Degree object.
		Degree operator/(const IAngle& aOther) const
		{
			return Degree(mValue / aOther.valueDegrees());
		}

		/// \brief Division equals operator for Degree and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Degree object.
		Degree& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be divided.
		/// \return This as a Degree object.
		Degree& operator/=(const IAngle& aOther)
		{
			mValue /= aOther.valueDegrees();
			return *this;
		}

		/// \brief Less than operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IAngle& aOther) const
		{
			return mValue < aOther.valueDegrees();
		}

		/// \brief Less than or equal to operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IAngle& aOther) const
		{
			return mValue <= aOther.valueDegrees();
		}

		/// \brief Equality function for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IAngle& aOther) const
		{
			return isNearZero(mValue - aOther.valueDegrees(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IAngle& aOther) const
		{
			return mValue > aOther.valueDegrees();
		}

		/// \brief Greater than or equal to operator for Degree and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IAngle& aOther) const
		{
			return mValue >= aOther.valueDegrees();
		}

	private:
		/// \brief The value of the angle in degrees.
		double mValue;
	};
	// Extension to CONSTANTS namespace to include constant Degree values
	namespace CONSTANTS
	{
		// Some constant degree values
		const Degree DEGREE_0(0);
		const Degree DEGREE_MINUTE(1.0 / 60.0);
		const Degree DEGREE_90(90);
		const Degree DEGREE_180(180);
		const Degree DEGREE_270(270);
		const Degree DEGREE_360(360);
	} // namespace CONSTANTS
} // namespace ams::util::math
#endif // _DEGREE_H_
