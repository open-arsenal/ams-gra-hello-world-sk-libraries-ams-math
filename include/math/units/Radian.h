/// \file Radian.h
/// \brief Defines the interface for Radians.
/// This file contains the interface for Radians. It allows
/// conversion between Degrees and Radians.

#ifndef RADIAN_H_
#define RADIAN_H_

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
	/// \class Radian
	/// \brief a class of operations and functions for angles in Radian
	class Radian : public IAngle
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in Radians.
		/// \param[in] aOther The angle value as a double.
		explicit Radian(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IAngle constructor
		/// \param[in] aOther The angle value as an IAngle.
		explicit Radian(const IAngle& aOther) : mValue(aOther.valueRadians())
		{
		}

		/// \brief Returns the value of the current angle as a Radian.
		/// \return A double representing the angle in Radians.
		[[nodiscard]] double valueDegrees() const override
		{
			return RadToDeg(mValue);
		}

		/// \brief Returns the value of the current angle as a Radian.
		/// \return A double representing the angle in radians.
		[[nodiscard]] double valueRadians() const override
		{
			return mValue;
		}

		/// \brief Converts the angle to one thats between 0 and 2PI Radians.
		/// \remark Implementation specific.
		/// \return An angle thats normalized.
		IAngle& normalize() override
		{
			if(mValue < 0)
			{
				mValue = constants::TWO_PI - fmod(std::abs(mValue), constants::TWO_PI);
			}
			else
			{
				mValue = fmod(mValue, constants::TWO_PI);
			}
			return *this;
		}

		/// \brief Operator equals for Radian and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Radian object.
		Radian& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be set.
		/// \return This as a Radian object.
		Radian& operator=(const IAngle& aOther)
		{
			mValue = aOther.valueRadians();
			return *this;
		}

		/// \brief Positive operator for Radian.
		/// \return This as a Radian object.
		const Radian& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Radian.
		/// \return This as a Radian object.
		Radian operator-() const
		{
			return Radian(-mValue);
		}

		/// \brief Addition operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be added.
		/// \return The result as a Radian object.
		Radian operator+(const IAngle& aOther) const
		{
			return Radian(mValue + aOther.valueRadians());
		}

		/// \brief Addition equals operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be added.
		/// \return This as a Radian object.
		Radian& operator+=(const IAngle& aOther)
		{
			mValue += aOther.valueRadians();
			return *this;
		}

		/// \brief Subtraction operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be subtracted.
		/// \return The result as a Radian object.
		Radian operator-(const IAngle& aOther) const
		{
			return Radian(mValue - aOther.valueRadians());
		}

		/// \brief Subtraction equals operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be subtracted.
		/// \return This as a Radian object.
		Radian& operator-=(const IAngle& aOther)
		{
			mValue -= aOther.valueRadians();
			return *this;
		}

		/// \brief Multiplication operator for Radian and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Radian object.
		Radian operator*(double aOther) const
		{
			return Radian(mValue * aOther);
		}

		/// \brief Multiplication operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be multiplied.
		/// \return This as a Radian object.
		Radian operator*(const IAngle& aOther) const
		{
			return Radian(mValue * aOther.valueRadians());
		}

		/// \brief Multiplication equals operator for Radian and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Radian object.
		Radian& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be multiplied.
		/// \return This as a Radian object.
		Radian& operator*=(const IAngle& aOther)
		{
			mValue *= aOther.valueRadians();
			return *this;
		}

		/// \brief Division operator for Radian and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Radian object.
		Radian operator/(double aOther) const
		{
			return Radian(mValue / aOther);
		}

		/// \brief Division operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be divided.
		/// \return This as a Radian object.
		Radian operator/(const IAngle& aOther) const
		{
			return Radian(mValue / aOther.valueRadians());
		}

		/// \brief Division equals operator for Radian and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Radian object.
		Radian& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be divided.
		/// \return This as a Radian object.
		Radian& operator/=(const IAngle& aOther)
		{
			mValue /= aOther.valueRadians();
			return *this;
		}

		/// \brief Less than operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IAngle& aOther) const
		{
			return mValue < aOther.valueRadians();
		}

		/// \brief Less than or equal to operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IAngle& aOther) const
		{
			return mValue <= aOther.valueRadians();
		}

		/// \brief Equality operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IAngle& aOther) const
		{
			return isNearZero(mValue - aOther.valueRadians(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IAngle& aOther) const
		{
			return mValue > aOther.valueRadians();
		}

		/// \brief Greater than or equal to operator for Radian and IAngle.
		/// \param[in] aOther The IAngle that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IAngle& aOther) const
		{
			return mValue >= aOther.valueRadians();
		}

	private:
		double mValue;
	};

	// Extension to CONSTANTS namespace to include constant Radian values
	namespace constants
	{
		const Radian RADIAN_0(0);
		const Radian RADIAN_PI_OVER_2(constants::PI_OVER_TWO);
		const Radian RADIAN_PI(constants::PI);
		const Radian RADIAN_3_PI_OVER_2(3 * constants::PI_OVER_TWO);
		const Radian RADIAN_2_PI(constants::TWO_PI);
	} // namespace constants
} // namespace ams::util::math

#endif // _RADIAN_H_
