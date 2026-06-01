/// \file IAngle.h
/// \brief Defines the abstract interface for angles.
/// This file contains the abstract interface for angles. It allows
/// conversion between Degrees and Radians.

#ifndef I_ANGLE_H
#define I_ANGLE_H

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class IAngle
	/// \brief an interface class with functions and operations for Angles that are common between Degrees and Radians
	class IAngle
	{
	public:
		IAngle() = default;

		virtual ~IAngle() = default;

		///@brief Explicitly copy constructor
		IAngle(const IAngle&) = default;

		///@brief Explicitly delete copy constructor
		IAngle& operator=(const IAngle&) = default;

		///@brief Explicitly delete move constructor
		IAngle(IAngle&&) = default;

		/// @brief Explicitly delete move assignment operator
		IAngle& operator=(IAngle&&) = default;

		/// \brief Returns the value of the current angle as a degree.
		/// \return A double representing the angle in degrees.
		[[nodiscard]] virtual double valueDegrees() const = 0;

		/// \brief Returns the value of the current angle as a degree.
		/// \return A double representing the angle in radians.
		[[nodiscard]] virtual double valueRadians() const = 0;

		/// \brief Converts the angle to one thats between two angles as specified by the implementing class.
		/// \remark Implementation specific.
		/// \return An angle thats normalized.
		virtual IAngle& normalize() = 0;
	};
} // namespace ams::util::math

#endif // _I_ANGLE_H
