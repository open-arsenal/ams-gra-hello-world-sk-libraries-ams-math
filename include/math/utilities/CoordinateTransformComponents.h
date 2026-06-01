/// \file CoordinateTransformComponents.h
/// \brief Contains templates of all component coordinate transformations.
/// Any coordinate transform should be expressed as a sequence of the transforms present in this file.

#ifndef COORDINATE_TRANSFORM_COMPONENTS_H
#define COORDINATE_TRANSFORM_COMPONENTS_H

// C/C++ includes
#include <algorithm>

// Project includes
#include <math/linearalgebra/Matrix.h>
#include <math/linearalgebra/Vector.h>
#include <math/utilities/CoordinateTransformUtils.h>
#include <math/utilities/LinearAlgebraUtils.h>
#include <cmath>
#include <stdexcept>

// External Project includes

namespace ams::util::math::coordinateTransform
{
	// |---------------------------------------------------------------------------
	// LINEAR COORDINATE TRANSFORMATIONS

	/// \brief Linearly converts a state using the transformation Rx + o
	/// \param[in] inputState -> The input vector x.  Must have a length that's a multiple of 3
	/// \param[in] rotation -> a 3x3 rotation matrix, R
	/// \param[in] origin -> a vector representing the origin, o.  Missing values in origin are taken to be 0.  Extra values are ignored.
	/// \tparam inputSize -> length of the inputState vector
	/// \tparam originSize -> length of the origin vector
	/// \return Returns the state in the R2 representation
	/// \throw std::invalid_argument if the rotation matrix provided is not orthonormal
	template <int inputSize, int originSize>
	linearalgebra::Vector<double, inputSize> relativeToAbsoluteLinearTransform(const linearalgebra::Vector<double, inputSize>& inputState,
																			   const linearalgebra::Matrix<double, 3, 3>& rotation,
																			   const linearalgebra::Vector<double, originSize>& origin)
	{
		// Assert that inputState and origin have dimensions compatible with a 3x3 rotation matrix
		static_assert(inputSize % 3 == 0 && inputSize > 0,
					  "relativeToAbsoluteLinearTransform can only be used on inputStates that have a length that's a multiple of 3");
		static_assert(originSize % 3 == 0,
					  "relativeToAbsoluteLinearTransform can only be used with origins that have a length that's a multiple of 3");

		// Assert that the provided rotation matrix must be valid proper rotation (determinant = 1 and orthonormal)
		if(!linearalgebra::isValidAsRotation(rotation, constants::TOLERANCE))
		{
			throw std::invalid_argument("Rotation matrix must be proper rotation matrix to use relativeToAbsoluteLinearTransform");
		}

		// Create an empty object to hold the output
		linearalgebra::Vector<double, inputSize> outputState;

		linearalgebra::Vector<double, 3> stateComponent;
		linearalgebra::Vector<double, 3> rotatedStateComponent;

		// We are going to do the linear transformation in chunks of 3.  This corresponds to transforming the position, velocity,
		// acceleration, etc... states separately, which I believe should be computationally more efficient.
		for(int i = 0; i < inputSize / 3; i++)
		{
			// Compute the difference between the inputState and the origin of R2
			stateComponent.at(0) = inputState.at(3 * i);
			stateComponent.at(1) = inputState.at(3 * i + 1);
			stateComponent.at(2) = inputState.at(3 * i + 2);

			// Rotate the relative state into the R2 coordinate frame
			rotatedStateComponent = rotation * stateComponent;

			// Translate the state
			if(originSize / 3 <= i)
			{
				// If there are no remaining origin sections, assume the origin states to be 0
				outputState.at(3 * i) = rotatedStateComponent.at(0);
				outputState.at(3 * i + 1) = rotatedStateComponent.at(1);
				outputState.at(3 * i + 2) = rotatedStateComponent.at(2);
			}
			else
			{
				// Otherwise add the origin coordinates to the rotated state
				outputState.at(3 * i) = rotatedStateComponent.at(0) + origin.at(3 * i);
				outputState.at(3 * i + 1) = rotatedStateComponent.at(1) + origin.at(3 * i + 1);
				outputState.at(3 * i + 2) = rotatedStateComponent.at(2) + origin.at(3 * i + 2);
			}
		}

		// Return the fully populated output
		return outputState;
	}

	/// \brief Linearly transforms a vector with the transform R(x - o).
	/// \param[in] inputState -> a vector representing the state, x. Must have a length that's a multiple of 3
	/// \param[in] rotation -> a 3x3 rotation matrix, R
	/// \param[in] origin -> a vector representing the origin, o. Missing values in origin are taken to be 0.  Extra values are ignored.
	/// \tparam inputSize -> length of the inputState vector
	/// \tparam originSize -> length of the origin vector
	/// \return Returns the state in the R2 representation
	/// \throw std::invalid_argument if the rotation matrix provided is not orthonormal
	template <int inputSize, int originSize>
	linearalgebra::Vector<double, inputSize> absoluteToRelativeLinearTransform(const linearalgebra::Vector<double, inputSize>& inputState,
																			   const linearalgebra::Matrix<double, 3, 3>& rotation,
																			   const linearalgebra::Vector<double, originSize>& origin)
	{
		// Assert that inputState and origin have dimensions compatible with a 3x3 rotation matrix
		static_assert(inputSize % 3 == 0 && inputSize > 0,
					  "absoluteToRelativeLinearTransform can only be used on inputStates that have a length that's a multiple of 3");
		static_assert(originSize % 3 == 0,
					  "absoluteToRelativeLinearTransform can only be used with origins that have a length that's a multiple of 3");

		// Assert that the provided rotation matrix must be orthonormal
		if(!linearalgebra::isValidAsRotation(rotation, constants::TOLERANCE))
		{
			throw std::invalid_argument("Rotation matrix must be proper rotation matrix to use absoluteToRelativeLinearTransform");
		}

		// Create an empty object to hold the output
		linearalgebra::Vector<double, inputSize> outputState;

		// Create empty vectors to hold intermediate transform components
		linearalgebra::Vector<double, 3> relativeStateComponent;
		linearalgebra::Vector<double, 3> rotatedStateComponent;

		// We are going to do the linear transformation in chunks of 3.  This corresponds to transforming the position, velocity,
		// acceleration, etc... states separately, which I believe should be computationally more efficient.
		for(int i = 0; i < inputSize / 3; i++)
		{
			// Compute the difference between the inputState and the origin of R2
			linearalgebra::Vector<double, 3> relState;
			if(originSize / 3 <= i)
			{
				// If there are no remaining origin sections, assume the origin states to be 0
				relativeStateComponent.at(0) = inputState.at(3 * i);
				relativeStateComponent.at(1) = inputState.at(3 * i + 1);
				relativeStateComponent.at(2) = inputState.at(3 * i + 2);
			}
			else
			{
				// Otherwise subtract the origin coordinates from the input state
				relativeStateComponent.at(0) = inputState.at(3 * i) - origin.at(3 * i);
				relativeStateComponent.at(1) = inputState.at(3 * i + 1) - origin.at(3 * i + 1);
				relativeStateComponent.at(2) = inputState.at(3 * i + 2) - origin.at(3 * i + 2);
			}

			// Rotate the relative state into the R2 coordinate frame
			rotatedStateComponent = rotation * relativeStateComponent;

			// Populate the appropriate entries in the output
			outputState.at(3 * i) = rotatedStateComponent.at(0);
			outputState.at(3 * i + 1) = rotatedStateComponent.at(1);
			outputState.at(3 * i + 2) = rotatedStateComponent.at(2);
		}

		// Return the fully populated output
		return outputState;
	}

	// |---------------------------------------------------------------------------
	// NONLINEAR COORDINATE TRANSFORMATIONS
	// This section contains templated coordinate transformations that are nonlinear.
	// Each coordinate transformation shall be paired with a Jacobian function that can evaluate the Jacobian of the transform at a
	// specified point.

	/// \brief Converts a NED vector to a vector in spherical coordinates
	/// \param[in] NEDState -> The state vector in a NED coordinate system
	/// \tparam stateSize -> the length of the NEDState vector, allowed to be either 3 or 6
	/// \return The state vector given in spherical coords [az, el, R], w.r.t. the original NED axes. 0 <= az < 2PI, -PI < el < PI, 0 < r
	/// \throw std::domain_error if both North and East components are zero and stateSize is 6
	template <int stateSize>
	linearalgebra::Vector<double, stateSize> NEDToSpherical(const linearalgebra::Vector<double, stateSize>& NEDState)
	{
		static_assert(stateSize == 3 || stateSize == 6, "stateSize must be either 3 or 6 to convert from NED to spherical");

		// Initialize return vector
		linearalgebra::Vector<double, stateSize> sphericalState;

		// Extract posiition components
		const double north = NEDState.at(0);
		const double east = NEDState.at(1);
		const double down = NEDState.at(2);

		// Throw an error if this calculation can't be carried out safely
		if(isNearZero(north, constants::TOLERANCE) && isNearZero(east, constants::TOLERANCE) && stateSize == 6)
		{
			throw std::domain_error("Rates cannot be calculated without dividing by zero, because North and East components are both zero.");
		}

		// Calculate useful references
		const double planarSquared = north * north + east * east;
		const double planarDist = std::sqrt(planarSquared);
		const double rangeSquared = planarSquared + down * down;
		const double range = std::sqrt(rangeSquared);

		// Compute azimuth and elevation
		double azimuth = std::atan2(east, north);
		const double elevation = std::atan2(-1.0 * down, planarDist);

		// Make sure that azimuth is bounded between 0 and 2PI
		// std::atan2 returns between -pi and pi, so just need to check for negativity
		azimuth = azimuth < 0 ? math::constants::TWO_PI + azimuth : azimuth;

		// Populate spherical coordinates
		sphericalState.at(0) = azimuth;
		sphericalState.at(1) = elevation;
		sphericalState.at(2) = range;

		// If input state includes NED velocities, then we can and will include spherical velocities in the output
		if(stateSize == 6)
		{
			// Extract velocity components
			const double northRate = NEDState.at(3);
			const double eastRate = NEDState.at(4);
			const double downRate = NEDState.at(5);

			// Calculate and populate rates
			// Note, division by zero has already been guarded against by the check above
			// (All denominators are at least as large as North and East components)
			const double azimuthRate = (north * eastRate - east * northRate) / planarSquared;
			const double elevationRate = (down * (north * northRate + east * eastRate) - downRate * planarSquared) / (rangeSquared * planarDist);
			const double rangeRate = (north * northRate + east * eastRate + down * downRate) / range;

			sphericalState.at(3) = azimuthRate;
			sphericalState.at(4) = elevationRate;
			sphericalState.at(5) = rangeRate;
		}

		return sphericalState;
	}

	/// \brief Calculates the Jacobian of the function which converts NED coordinates to [az, el, r] spherical coordinates.
	/// \param[in] NEDState -> The state vector in a NED coordinate system
	/// \tparam stateSize -> The length of the NEDState vector, allowed to be either 3 or 6
	/// \return The Jacobian of the NEDToSpherical function evaluated at the input state vector.
	/// \throw std::domain_error if both North and East components are zero
	template <int stateSize>
	linearalgebra::Matrix<double, stateSize, stateSize> NEDToSphericalJacobian(const linearalgebra::Vector<double, stateSize>& NEDState)
	{
		static_assert(stateSize == 3 || stateSize == 6, "NEDToSphericalJacobian only supports 3-D and 6-D states");

		// Initialize return matrix
		linearalgebra::Matrix<double, stateSize, stateSize> jacobian;

		// Extract position components
		const double north = NEDState.at(0);
		const double east = NEDState.at(1);
		const double down = NEDState.at(2);

		// Calculate useful constants
		const double planarSquared = north * north + east * east;
		const double planarDist = std::sqrt(planarSquared);
		const double rangeSquared = planarSquared + down * down;
		const double range = std::sqrt(rangeSquared);

		// Guard against division by zero
		// planarSquared will be a denominator, and all others, e.g. rangeSquared, are at least as high
		if(isNearZero(planarSquared, constants::TOLERANCE))
		{
			throw std::domain_error("Attempted to divide by zero.");
		}

		// Populate top row with partial derivatives of AZIMUTH with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(0, 0) = -1.0 * east / planarSquared;
		jacobian.at(0, 1) = north / planarSquared;
		jacobian.at(0, 2) = 0.0;

		// Populate next row with partial derivatives of ELEVATION with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(1, 0) = north * down / (rangeSquared * planarDist);
		jacobian.at(1, 1) = east * down / (rangeSquared * planarDist);
		jacobian.at(1, 2) = -1.0 * planarDist / rangeSquared;

		// Populate the next row with partial derivatives of RANGE with respect to
		// North, East and Down, evaluated at the input NED vector
		jacobian.at(2, 0) = north / range;
		jacobian.at(2, 1) = east / range;
		jacobian.at(2, 2) = down / range;

		// If input state includes NED velocities, then we can and will include spherical velocities in the output
		// The user can always extract the upper left 3x3 if they change their mind and only want positions
		if(stateSize == 6)
		{
			// Extract velocity components
			const double northSpeed = NEDState.at(3);
			const double eastSpeed = NEDState.at(4);
			const double downSpeed = NEDState.at(5);

			// Populate zeros in the top right corner (state terms do not depend on derivatives)
			jacobian(0, 3) = 0.0;
			jacobian(0, 4) = 0.0;
			jacobian(0, 5) = 0.0;
			jacobian(1, 3) = 0.0;
			jacobian(1, 4) = 0.0;
			jacobian(1, 5) = 0.0;
			jacobian(2, 3) = 0.0;
			jacobian(2, 4) = 0.0;
			jacobian(2, 5) = 0.0;

			// Populate the next row with partial derivatives of AZIMUTH RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(3, 0) =
				(east * east * eastSpeed + 2.0 * east * north * northSpeed - eastSpeed * north * north) / (planarSquared * planarSquared);
			jacobian.at(3, 1) =
				(east * east * northSpeed - 2.0 * east * eastSpeed * north - north * north * northSpeed) / (planarSquared * planarSquared);
			jacobian.at(3, 2) = 0.0;
			jacobian.at(3, 3) = jacobian(0, 0);
			jacobian.at(3, 4) = jacobian(0, 1);
			jacobian.at(3, 5) = 0.0;

			// Populate next row with partial derivatives of ELEVATION RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(4, 0) = -1.0
								* (rangeSquared * planarDist * (2 * north * downSpeed - down * northSpeed)
								   - (planarSquared * downSpeed - down * (north * northSpeed + east * eastSpeed))
										 * (2 * north * planarDist + rangeSquared * north / planarDist))
								/ std::pow(range, 4) / planarSquared;
			jacobian.at(4, 1) = -1.0
								* (rangeSquared * planarDist * (2 * east * downSpeed - down * eastSpeed)
								   - (planarSquared * downSpeed - down * (north * northSpeed + east * eastSpeed))
										 * (2 * east * planarDist + rangeSquared * east / planarDist))
								/ std::pow(range, 4) / planarSquared;
			jacobian.at(4, 2) = -1.0
								* ((-1.0) * rangeSquared * (north * northSpeed + east * eastSpeed)
								   - (planarSquared * downSpeed - down * (north * northSpeed + east * eastSpeed)) * 2 * down)
								/ std::pow(range, 4) / planarDist;
			jacobian.at(4, 3) = jacobian(1, 0);
			jacobian.at(4, 4) = jacobian(1, 1);
			jacobian.at(4, 5) = jacobian(1, 2);

			// Populate the next row with partial derivatives of RANGE RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(5, 0) =
				(east * east * northSpeed - east * eastSpeed * north - north * down * downSpeed + northSpeed * down * down) / std::pow(range, 3.0);
			jacobian.at(5, 1) =
				-(east * north * northSpeed + east * down * downSpeed - eastSpeed * north * north - eastSpeed * down * down) / std::pow(range, 3.0);
			jacobian.at(5, 2) =
				(east * east * downSpeed - east * eastSpeed * down + north * north * downSpeed - north * northSpeed * down) / std::pow(range, 3.0);
			jacobian.at(5, 3) = north / range;
			jacobian.at(5, 4) = east / range;
			jacobian.at(5, 5) = down / range;
		}

		return jacobian;
	}

	/// \brief Converts an [az, el, r] spherical vector to a NED vector.
	/// \param[in] sphericalState -> a vector that contains spherical coordinates
	/// \tparam stateSize -> the length of the sphericalState vector, allowed to be either 3 or 6
	/// \return Returns a vector the same size as the input that contains NED coordinates
	template <int stateSize>
	linearalgebra::Vector<double, stateSize> sphericalToNED(const linearalgebra::Vector<double, stateSize>& sphericalState)
	{
		static_assert(stateSize == 3 || stateSize == 6, "stateSize must be either 3 or 6 to convert from spherical to NED");

		// Initialize return vector
		linearalgebra::Vector<double, stateSize> NEDState;

		// Get useful constants
		const double azimuth = sphericalState.at(0);
		const double elevation = sphericalState.at(1);
		const double range = sphericalState.at(2);

		const double cosAz = std::cos(azimuth);
		const double sinAz = std::sin(azimuth);
		const double cosEl = std::cos(elevation);
		const double sinEl = std::sin(elevation);

		// Compute NED position components
		NEDState.at(0) = range * cosAz * cosEl;
		NEDState.at(1) = range * sinAz * cosEl;
		NEDState.at(2) = -1.0 * range * sinEl;

		// If input state includes spherical velocities, then we can and will include NED velocities in the output
		if(stateSize == 6)
		{
			// More useful constants
			const double azRate = sphericalState.at(3);
			const double elRate = sphericalState.at(4);
			const double rangeRate = sphericalState.at(5);

			// Calculate NED velocity components
			NEDState.at(3) = (rangeRate * cosAz * cosEl) - range * ((sinAz * cosEl * azRate) + (cosAz * sinEl * elRate));
			NEDState.at(4) = (rangeRate * sinAz * cosEl) + range * ((cosAz * azRate * cosEl) - (sinAz * sinEl * elRate));
			NEDState.at(5) = -1.0 * ((rangeRate * sinEl) + (range * cosEl * elRate));
		}

		return NEDState;
	}

	/// \brief Computes the Jacobian of the function which converts az-el-r spherical coordinates to NED.
	/// \param[in] sphericalState -> The state given in spherical coordinates
	/// \tparam stateSize -> The length of the sphericalState vector, allowed to be either 3 or 6
	/// \return The Jacobian of the sphericalToNED function evaluated at sphericalState.
	template <int stateSize>
	linearalgebra::Matrix<double, stateSize, stateSize> sphericalToNEDJacobian(const linearalgebra::Vector<double, stateSize>& sphericalState)
	{
		static_assert(stateSize == 3 || stateSize == 6, "SphericalToNEDJacobian only supports 3-D and 6-D states");

		// Initialize return matrix
		linearalgebra::Matrix<double, stateSize, stateSize> jacobian;

		// Specify some useful constants
		const double azimuth = sphericalState.at(0);
		const double elevation = sphericalState.at(1);
		const double range = sphericalState.at(2);

		const double cosAz = std::cos(azimuth);
		const double sinAz = std::sin(azimuth);
		const double cosEl = std::cos(elevation);
		const double sinEl = std::sin(elevation);

		// Compute the partial derivatives of North with respect to az, el, r
		// North is range*cos(Az)*cos(El)
		jacobian.at(0, 0) = -1.0 * sinAz * cosEl * range;
		jacobian.at(0, 1) = -1.0 * cosAz * sinEl * range;
		jacobian.at(0, 2) = cosAz * cosEl;

		// Compute the partial derivatives of East with respect to az, el, r
		// East is range*sin(Az)*cos(El)
		jacobian.at(1, 0) = cosAz * cosEl * range;
		jacobian.at(1, 1) = -1.0 * sinAz * sinEl * range;
		jacobian.at(1, 2) = sinAz * cosEl;

		// Compute the partial derivatives of Down with respect to az, el, r
		// Down is -range*sin(el)
		jacobian.at(2, 0) = 0.0;
		jacobian.at(2, 1) = -1.0 * cosEl * range;
		jacobian.at(2, 2) = -1.0 * sinEl;

		// If input state includes spherical velocities, then we can and will include NED velocities in the output
		// The user can always extract the upper left 3x3 if they change their mind and only want positions
		if(stateSize == 6)
		{
			const double az_vel = sphericalState.at(3);
			const double el_vel = sphericalState.at(4);
			const double range_vel = sphericalState.at(5);

			// Populate zeros in the top right corner (state terms do not depend on derivatives)
			jacobian(0, 3) = 0.0;
			jacobian(0, 4) = 0.0;
			jacobian(0, 5) = 0.0;
			jacobian(1, 3) = 0.0;
			jacobian(1, 4) = 0.0;
			jacobian(1, 5) = 0.0;
			jacobian(2, 3) = 0.0;
			jacobian(2, 4) = 0.0;
			jacobian(2, 5) = 0.0;

			// Compute the partial derivatives of North velocity with respect to az, el, r, az_vel, el_vel, r_vel
			// North velocity is -range*(cosAz*sinEl*el_vel + sinAz*cosEl*az_vel) + r_vel*cosAz*cosEl
			jacobian(3, 0) = -range_vel * sinAz * cosEl + range * (sinAz * sinEl * el_vel - cosAz * cosEl * az_vel);
			jacobian(3, 1) = -range_vel * cosAz * sinEl + range * (-cosAz * cosEl * el_vel + sinAz * sinEl * az_vel);
			jacobian(3, 2) = -cosAz * sinEl * el_vel - sinAz * cosEl * az_vel;
			jacobian(3, 3) = jacobian(0, 0);
			jacobian(3, 4) = jacobian(0, 1);
			jacobian(3, 5) = jacobian(0, 2);

			// Compute the partial derivatives of East velocity with respect to az, el, r, az_vel, el_vel, r_vel
			// East velocity is range*(-sinAz*sinEl*el_vel + cosAz*cosEl*az_vel) + r_vel*sinAz*cosEl
			jacobian(4, 0) = range_vel * cosAz * cosEl - range * (cosAz * sinEl * el_vel + sinAz * cosEl * az_vel);
			jacobian(4, 1) = -range_vel * sinAz * sinEl - range * (sinAz * cosEl * el_vel + cosAz * sinEl * az_vel);
			jacobian(4, 2) = -sinAz * sinEl * el_vel + cosAz * cosEl * az_vel;
			jacobian(4, 3) = jacobian(1, 0);
			jacobian(4, 4) = jacobian(1, 1);
			jacobian(4, 5) = jacobian(1, 2);

			// Compute the partial derivatives of Down velocity with respect to az, el, r, az_vel, el_vel, r_vel
			// Down velocity is -r_vel*sinEl - r*cosEl*el_vel
			jacobian(5, 0) = 0.0;
			jacobian(5, 1) = -1.0 * range_vel * cosEl + range * sinEl * el_vel;
			jacobian(5, 2) = -1.0 * cosEl * el_vel;
			jacobian(5, 3) = jacobian(2, 0);
			jacobian(5, 4) = jacobian(2, 1);
			jacobian(5, 5) = jacobian(2, 2);
		}

		return jacobian;
	}

	/// \brief Converts a NED state to a 2-D LOS measurement.  Returns a 2-D output regardless of input size.
	/// \param[in] NEDState -> The state vector in NED coordinates
	/// \tparam stateSize -> The length of the NEDState vector, must be a multiple of 3
	/// \return A 2-D LOS measurement [az, el], 0 <= az < 2PI, -PI < el < PI
	template <int stateSize>
	linearalgebra::Vector<double, 2> NEDToLOS(const linearalgebra::Vector<double, stateSize>& NEDState)
	{
		static_assert(stateSize % 3 == 0 && stateSize > 0, "stateSize must be a multiple of 3 to convert from NED to LOS");

		// Initialize return vector
		linearalgebra::Vector<double, 2> losState;

		// Extract posiition components
		const double north = NEDState.at(0);
		const double east = NEDState.at(1);
		const double down = NEDState.at(2);

		// Calculate useful references
		const double planarDist = std::sqrt(north * north + east * east);

		// Initialize azimuth
		double azimuth;

		// If the target is right above or right below the observer, and we have knowledge of its velocity,
		// then we can get a better estimate of azimuth than arctangent provides
		if(isNearZero(north, constants::TOLERANCE) && isNearZero(east, constants::TOLERANCE) && stateSize > 3)
		{
			const double northSpeed = NEDState.at(3);
			const double eastSpeed = NEDState.at(4);
			azimuth = std::atan2(eastSpeed, northSpeed);
		}
		else
		{
			// Compute azimuth as normal
			azimuth = std::atan2(east, north);
		}

		// Compute elevation
		const double elevation = std::atan2(-1.0 * down, planarDist);

		// Make sure that azimuth is bounded between 0 and 2PI
		// std::atan2 returns between -pi and pi, so just need to check for negativity
		azimuth = azimuth < 0 ? math::constants::TWO_PI + azimuth : azimuth;

		// Populate LOS coordinates
		losState.at(0) = azimuth;
		losState.at(1) = elevation;

		return losState;
	}

	/// \brief Computes the Jacobian for the NED to LOS function evaluated at a given point.
	/// \param[in] NEDState -> The NED state at which the Jacobian will be evaluated
	/// \tparam stateSize -> The length of the NEDState vector, must be a multiple of 3
	/// \return a 2x3 matrix representing the Jacobian evaluated at the input state.
	/// \throw std::domain_error if both North and East components are zero
	template <int stateSize>
	linearalgebra::Matrix<double, 2, stateSize> NEDToLOSJacobian(const linearalgebra::Vector<double, stateSize>& NEDState)
	{
		static_assert(stateSize > 0 && stateSize % 3 == 0, "NEDToLOSJacobian only supports input vectors that are a multiple of 3 in length.");

		linearalgebra::Matrix<double, 2, stateSize> jacobian;

		// Extract position components
		const double north = NEDState.at(0);
		const double east = NEDState.at(1);
		const double down = NEDState.at(2);

		// Calculate useful constants
		const double planarSquared = north * north + east * east;
		const double planarDist = std::sqrt(planarSquared);
		const double rangeSquared = planarSquared + down * down;

		// Guard against division by zero
		// planarSquared will be a denominator, and all others, e.g. rangeSquared, are at least as high
		if(isNearZero(planarSquared, constants::TOLERANCE))
		{
			throw std::domain_error("Attempted to divide by zero.");
		}

		// Populate top row with partial derivatives of AZIMUTH with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(0, 0) = -1.0 * east / planarSquared;
		jacobian.at(0, 1) = north / planarSquared;
		jacobian.at(0, 2) = 0.0;

		// Populate next row with partial derivatives of ELEVATION with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(1, 0) = north * down / (rangeSquared * planarDist);
		jacobian.at(1, 1) = east * down / (rangeSquared * planarDist);
		jacobian.at(1, 2) = -1.0 * planarDist / rangeSquared;

		// The remaining terms in the Jacobian are zero
		for(int i = 3; i < stateSize; i++)
		{
			jacobian(0, i) = 0.0;
			jacobian(1, i) = 0.0;
		}

		return jacobian;
	}

	/// \brief Converts an antenna state to a 2-D ranged conic measurement.  Returns a 2-D output, [cos(theta); range], regardless of
	/// size. -1.0 < cos(theta) < 1.0
	/// \param[in] antennaState -> The state vector in antenna coordinates
	/// \tparam stateSize -> The length of the antennaState vector, must be a multiple of 3
	/// \return Returns a 2-D ranged conic measurement, assuming the antenna baseline is along the x-axis
	/// \throw std::domain_error if the range to target is 0
	template <int stateSize>
	linearalgebra::Vector<double, 2> antennaToRangedConic(const linearalgebra::Vector<double, stateSize>& antennaState)
	{
		static_assert(stateSize % 3 == 0 && stateSize > 0, "stateSize must be a multiple of 3 to convert from antenna to a ranged conic");

		// Compute range
		const double range =
			std::sqrt(antennaState.at(0) * antennaState.at(0) + antennaState.at(1) * antennaState.at(1) + antennaState.at(2) * antennaState.at(2));

		if(isNearZero(range, constants::TOLERANCE))
		{
			throw std::domain_error("Attempted to divide by zero");
		}

		// Return ranged conic
		linearalgebra::Vector<double, 2> rangedConic;
		rangedConic.at(0) =
			std::clamp(antennaState.at(0) / range, -1.0, 1.0); // Clamp between -1.0 and 1.0 to prevent rounding errors outside cosine range
		rangedConic.at(1) = range;

		return rangedConic;
	}

	/// \brief Computes the Jacobian for the antenna to Ranged Conic function evaluated at a given point
	/// \param[in] antennaState -> The antenna state at which the Jacobian is being evaluated.
	/// \tparam stateSize -> The length of the antennaState vector, must be a multiple of 3
	/// \return Returns a 2x3 matrix that is the Jacobian of the antennaToRangedConic function evaluated at the input state.
	///\throw std::domain_error if the range is 0
	template <int stateSize>
	linearalgebra::Matrix<double, 2, stateSize> antennaToRangedConicJacobian(const linearalgebra::Vector<double, stateSize>& antennaState)
	{
		// Assert that the antenna input has an appropriate dimension
		static_assert(stateSize > 0 && stateSize % 3 == 0,
					  "antennaToRangedConicJacobian only supports input vectors that are a multiple of 3 in length.");

		// Retrieve relevant values from the antenna input
		const double x = antennaState.at(0);
		const double y = antennaState.at(1);
		const double z = antennaState.at(2);

		// Compute range, range^2, and range^3
		const double rangeSquared = x * x + y * y + z * z;
		const double range = std::sqrt(rangeSquared);
		const double rangeCubed = range * rangeSquared;

		if(isNearZero(range, constants::TOLERANCE))
		{
			// If range is too close to 0, throw an error
			throw std::domain_error("Range is too close to 0 to compute the Jacobian");
		}

		// Initialize return matrix
		linearalgebra::Matrix<double, 2, stateSize> jacobian;

		// Fill in the jacobian values
		jacobian(0, 0) = (rangeSquared - x * x) / rangeCubed; // dcos(theta)/dx
		jacobian(0, 1) = -1.0 * x * y / rangeCubed;			  // dcos(theta)/dy
		jacobian(0, 2) = -1.0 * x * z / rangeCubed;			  // dcos(theta)/dz

		jacobian(1, 0) = x / range;							  // dr/dx
		jacobian(1, 1) = y / range;							  // dr/dy
		jacobian(1, 2) = z / range;							  // dr/dz

		// The rest of the terms in the jacobian are 0 as the range and conic angle cosine are not dependent on rate terms (or higher order
		// derivatives)
		for(int i = 3; i < stateSize; i++)
		{
			jacobian(0, i) = 0.0;
			jacobian(1, i) = 0.0;
		}

		// Return the jacobian
		return jacobian;
	}

	/// \brief Converts an antenna state to a 1-D conic measurement.  Returns cos(theta), -1.0 < cos(theta) < 1.0
	/// \param[in] antennaState -> The state vector in antenna coordinates
	/// \tparam stateSize -> The length of the antennaState vector, must be a multiple of 3
	/// \return Returns a 1-D vector containing the conic measurement, assuming the antenna baseline is along the x-axis.
	/// \throw std::domain_error if the range to target is 0
	template <int stateSize>
	linearalgebra::Vector<double, 1> antennaToConic(const linearalgebra::Vector<double, stateSize>& antennaState)
	{
		// Assert that antenna input has an appropriate length
		static_assert(stateSize > 0 && stateSize % 3 == 0, "antennaToConic only supports input vectors that are a multiple of 3 in length.");

		// Compute the ranged conic
		const linearalgebra::Vector<double, 2> rangedConic = antennaToRangedConic(antennaState);

		// Extract the conic measurement and return it
		linearalgebra::Vector<double, 1> conic;
		conic.at(0) = rangedConic.at(0);

		return conic;
	}

	/// \brief Computes the Jacobian for the antenna to Conic function evaluated at a given point
	/// \param[in] antennaState -> The antenna state at which the Jacobian is being evaluated
	/// \tparam stateSize -> The length of the antennaState vector, must be a multiple of 3
	/// \return Returns a 1x3 matrix that is the Jacobian of the antennaToRangedConic function evaluated at the input state.
	/// \throw std::domain_error if the range is 0
	template <int stateSize>
	linearalgebra::Matrix<double, 1, stateSize> antennaToConicJacobian(const linearalgebra::Vector<double, stateSize>& antennaState)
	{
		// Assert that antenna input has an appropriate length
		static_assert(stateSize > 0 && stateSize % 3 == 0, "antennaToConicJacobian only supports input vectors that are a multiple of 3 in length.");

		// Retrieve relevant entries from the inputState vector
		const double x = antennaState.at(0);
		const double y = antennaState.at(1);
		const double z = antennaState.at(2);

		// Compute range^2 and range^3
		const double rangeSquared = x * x + y * y + z * z;
		const double rangeCubed = std::pow(rangeSquared, 1.5);

		if(isNearZero(rangeCubed, constants::TOLERANCE))
		{
			// If range is too close to 0, throw an error
			throw std::domain_error("Range is too close to 0 to compute the Jacobian");
		}

		// Initialize return matrix
		linearalgebra::Matrix<double, 1, stateSize> jacobian;

		// Fill in the jacobian values
		jacobian(0, 0) = (rangeSquared - x * x) / rangeCubed; // dcos(theta)/dx
		jacobian(0, 1) = -1.0 * x * y / rangeCubed;			  // dcos(theta)/dy
		jacobian(0, 2) = -1.0 * x * z / rangeCubed;			  // dcos(theta)/dz

		// Remaining Jacobian terms are 0 as the conic angle cosine does not depend on rate terms
		for(int i = 3; i < stateSize; i++)
		{
			jacobian(0, i) = 0.0;
		}

		// Return the jacobian matrix
		return jacobian;
	}

	// |---------------------------------------------------------------------------
	// COVARIANCE TRANSFORMATIONS
	// This section contains templated covariance transformations.
	// Given a sequence of 1 to 4 Jacobians, these templated functions compute the transformed covariance

	/// \brief Produces a Jacobian of the proper dimension given a 3x3 rotation matrix and Jacobian dimension
	/// \param[in] rotationMatrix -> a 3x3 rotation matrix
	/// \tparam jacobianDimension -> The desired size of jacobian matrix
	/// \return A square Jacobian of the appropriate dimension that is block diagonal with rotationMatrix
	template <int jacobianDimension>
	linearalgebra::Matrix<double, jacobianDimension, jacobianDimension> getJacobianFromRotationMatrix(
		const linearalgebra::Matrix<double, 3, 3>& rotationMatrix)
	{
		static_assert(jacobianDimension > 0 && jacobianDimension % 3 == 0,
					  "The expected output jacobian must have a dimension divisible by 3 and greater than 0.");

		// Create an empty matrix to hold the results
		linearalgebra::Matrix<double, jacobianDimension, jacobianDimension> jacobian;
		jacobian.setToZero();

		// Populate rotation matrix along the diagonal as many times as a 3x3 matrix fits in the output
		for(int block = 0; block < jacobianDimension / 3; block++)
		{
			for(int i = 0; i < 3; i++)
			{
				for(int j = 0; j < 3; j++)
				{
					jacobian.at(3 * block + i, 3 * block + j) = rotationMatrix(i, j);
				}
			}
		}

		// Return the populated jacobian
		return jacobian;
	}

	/// \brief Performs a covariance transformation given a single Jacobian matrix
	/// \param[in] inputCovariance -> a covariance matrix in the input representation
	/// \param[in] jacobian -> The cumulative Jacobian of the coordinate transformation
	/// \tparam inputCovDimension -> The size of inputCovariance
	/// \tparam outputCovDimension -> The size of the output covariance matrix
	/// \return The output covariance given by jacobian * inputCovariance * jacobian^T
	template <int inputCovDimension, int outputCovDimension>
	linearalgebra::Matrix<double, outputCovDimension, outputCovDimension> covarianceTransform(
		const linearalgebra::Matrix<double, inputCovDimension, inputCovDimension>& inputCovariance,
		const linearalgebra::Matrix<double, outputCovDimension, inputCovDimension>& jacobian)
	{
		// Transform the covariance using the jacobian
		linearalgebra::Matrix<double, outputCovDimension, outputCovDimension> transformedCovariance =
			jacobian * inputCovariance * linearalgebra::transpose(jacobian);

		// Symmetrize the matrix to prevent roundoff errors
		transformedCovariance.setToSymmetric();

		return transformedCovariance;
	}
} // end ams::util::math::coordinateTransform

#endif
