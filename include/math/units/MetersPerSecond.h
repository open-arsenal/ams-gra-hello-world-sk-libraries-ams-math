/// \file MetersPerSecond.h
/// \brief Defines the interface for Meters Per Second.
/// This file contains the interface for Meters Per Second. It allows
/// conversion between Meters Per Second, Knots and Feet Per Second.

#ifndef _METERSPERSECOND_H_
#define _METERSPERSECOND_H_

#include <math/units/IVelocity.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class MetersPerSecond
	/// \brief a class with functions and operations for Velocity in the units of Knots.
	class MetersPerSecond : public IVelocity
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in MetersPerSecond.
		/// \param[in] aOther The velocity value as a double.
		explicit MetersPerSecond(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IVelocity constructor
		/// \param[in] aOther The velocity value as an IVelocity.
		explicit MetersPerSecond(const IVelocity& aOther) : mValue(aOther.valueMetersPerSecond())
		{
		}

		/// \brief Returns the value of the current velocity in feet per second.
		/// \return A double representing the velocity in feet per second.
		double valueFeetPerSecond() const override
		{
			return mValue * constants::METERS_TO_FEET;
		}

		/// \brief Returns the value of the current velocity in meters per second.
		/// \return A double representing the velocity in meters per second.
		double valueMetersPerSecond() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current velocity in Knots.
		/// \return A double representing the velocity in Knots.
		double valueKnots() const override
		{
			return mValue * constants::MPS_TO_KNOTS;
		}

		/// \brief Operator equals for MetersPerSecond and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be set.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator=(const IVelocity& aOther)
		{
			mValue = aOther.valueMetersPerSecond();
			return *this;
		}

		/// \brief Positive operator for MetersPerSecond.
		/// \return This as a MetersPerSecond object.
		const MetersPerSecond& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for MetersPerSecond.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond operator-() const
		{
			return MetersPerSecond(-mValue);
		}

		/// \brief Addition operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return The result as a MetersPerSecond object.
		MetersPerSecond operator+(const IVelocity& aOther) const
		{
			return MetersPerSecond(mValue + aOther.valueMetersPerSecond());
		}

		/// \brief Addition equals operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator+=(const IVelocity& aOther)
		{
			mValue += aOther.valueMetersPerSecond();
			return *this;
		}

		/// \brief Subtraction operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return The result as a MetersPerSecond object.
		MetersPerSecond operator-(const IVelocity& aOther) const
		{
			return MetersPerSecond(mValue - aOther.valueMetersPerSecond());
		}

		/// \brief Subtraction equals operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator-=(const IVelocity& aOther)
		{
			mValue -= aOther.valueMetersPerSecond();
			return *this;
		}

		/// \brief Multiplication operator for MetersPerSecond and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a MetersPerSecond object.
		MetersPerSecond operator*(double aOther) const
		{
			return MetersPerSecond(mValue * aOther);
		}

		/// \brief Multiplication operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond operator*(const IVelocity& aOther) const
		{
			return MetersPerSecond(mValue * aOther.valueMetersPerSecond());
		}

		/// \brief Multiplication equals operator for MetersPerSecond and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator*=(const IVelocity& aOther)
		{
			mValue *= aOther.valueMetersPerSecond();
			return *this;
		}

		/// \brief Division operator for MetersPerSecond and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a MetersPerSecond object.
		MetersPerSecond operator/(double aOther) const
		{
			return MetersPerSecond(mValue / aOther);
		}

		/// \brief Division operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond operator/(const IVelocity& aOther) const
		{
			return MetersPerSecond(mValue / aOther.valueMetersPerSecond());
		}

		/// \brief Division equals operator for MetersPerSecond and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a MetersPerSecond object.
		MetersPerSecond& operator/=(const IVelocity& aOther)
		{
			mValue /= aOther.valueMetersPerSecond();
			return *this;
		}

		/// \brief Less than operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IVelocity& aOther) const
		{
			return mValue < aOther.valueMetersPerSecond();
		}

		/// \brief Less than or equal to operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IVelocity& aOther) const
		{
			return mValue <= aOther.valueMetersPerSecond();
		}

		/// \brief Equality operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IVelocity& aOther) const
		{
			return isNearZero(mValue - aOther.valueMetersPerSecond(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IVelocity& aOther) const
		{
			return mValue > aOther.valueMetersPerSecond();
		}

		/// \brief Greater than or equal to operator for MetersPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IVelocity& aOther) const
		{
			return mValue >= aOther.valueMetersPerSecond();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math

#endif // _METERSPERSECOND_H_
