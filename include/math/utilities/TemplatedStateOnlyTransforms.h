/// \file TemplatedStateOnlyTransforms.h
/// \brief Implements the coordinate transformations

#ifndef TEMPLATED_STATE_ONLY_TRANSFORMS_H
#define TEMPLATED_STATE_ONLY_TRANSFORMS_H

// C/C++ includes

// Project includes
#include <math/utilities/CoordinateTransformComponents.h>
#include <stdexcept>

namespace ams::util::math::coordinateTransform
{
	namespace fromECEF
	{
		/// \brief Converts a state in an ECEF representation to a NED representation
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF coordinates
		/// \param[in] rotationToNED -> a 3x3 rotation matrix from ECEF to NED
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfNEDInECEF vector
		/// \return Returns the state in the NED representation
		/// \throw std::invalid_argument if the rotationToNED matrix is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, inputSize> toNED(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, originSize>& originOfNEDInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationToNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toNED");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toNED");

			// Linearly transform ECEF to NED
			return absoluteToRelativeLinearTransform(inputState, rotationToNED, originOfNEDInECEF);
		}

		/// \brief Converts a state in an ECEF representation to a Spherical representation
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF coordinates
		/// \param[in] rotationToSphericalNED -> a 3x3 rotation matrix that rotates the ECEF axes to the spherical axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfSphericalInECEF vector
		/// \return Returns the state in the spherical representation, [az, el, r] where 0 <= az < 2PI, -PI < el < PI, 0 < r
		/// \throw std::invalid_argument if rotationToSphericalNED is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, inputSize> toSpherical(const linearalgebra::Vector<double, inputSize>& inputState,
															 const linearalgebra::Vector<double, originSize>& originOfSphericalInECEF,
															 const linearalgebra::Matrix<double, 3, 3>& rotationToSphericalNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toSpherical");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toSpherical");

			// Linearly transform ECEF to the spherical frame
			const linearalgebra::Vector<double, inputSize> NEDState =
				absoluteToRelativeLinearTransform(inputState, rotationToSphericalNED, originOfSphericalInECEF);

			// Convert NED coordinates to spherical
			return NEDToSpherical(NEDState);
		}

		/// \brief Converts a state in an ECEF representation to a 2-D LOS representation.
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF coordinates
		/// \param[in] rotationToLOSNED -> a 3x3 rotation matrix that rotates the ECEF axes to the LOS representation axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfLOSInECEF vector
		/// \return Returns a 2-D line of sight measurement.
		/// \throw std::invalid_argument if rotationToLOSNED is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, 2> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
											   const linearalgebra::Vector<double, originSize>& originOfLOSInECEF,
											   const linearalgebra::Matrix<double, 3, 3>& rotationToLOSNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toLOS");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Perform linear conversion to LOS frame
			const linearalgebra::Vector<double, 3>& NEDState = absoluteToRelativeLinearTransform(posOnly, rotationToLOSNED, originOfLOSInECEF);

			// Convert NED coordinates to a LOS measurement
			return NEDToLOS(NEDState);
		}

		/// \brief Converts a state in an ECEF representation to a 2-D Ranged Conic representation, [cos(theta), range]
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF coordinates
		/// \param[in] rotationToAntenna -> a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation
		/// axes. The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef
		/// coordinates.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfRangedConicInECEF vector
		/// \return Returns a 2-D ranged conic measurement, [cos(theta), range], -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, 2> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, originSize>& originOfRangedConicInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toRangedConic");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Perform linear transform to the ranged conic frame
			const linearalgebra::Vector<double, 3>& antennaState =
				absoluteToRelativeLinearTransform(posOnly, rotationToAntenna, originOfRangedConicInECEF);

			// Convert antenna coordinates to a ranged conic measurement
			return antennaToRangedConic(antennaState);
		}

		/// \brief Converts a state in an ECEF representation to a 1-D conic representation, cos(theta)
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the conic representation in ECEF coordinates
		/// \param[in] rotationToAntenna ->  a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation axes.
		/// The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef coordinates.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 1-D conic measurement, cos(theta). -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, 1> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
												 const linearalgebra::Vector<double, originSize>& originOfConicInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toConic");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Perform linear transform to the ranged conic frame
			const linearalgebra::Vector<double, 3>& antennaState = absoluteToRelativeLinearTransform(posOnly, rotationToAntenna, originOfConicInECEF);

			// Convert antenna coordinates to a ranged conic measurement
			return antennaToConic(antennaState);
		}

	} // namespace fromECEF

	namespace fromNED
	{
		/// \brief Converts a state in a NED representation to an ECEF representation
		/// \param[in] inputState -> a vector containing the input state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfNEDInECEF vector
		/// \return Returns the state in ECEF
		/// \throw std::invalid_argument if rotationFromNEDToECEF is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, inputSize> toECEF(const linearalgebra::Vector<double, inputSize>& inputState,
														const linearalgebra::Vector<double, originSize>& originOfNEDInECEF,
														const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toECEF");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromNED::toECEF");

			// Linearly transform from NED to the ECEF frame
			return relativeToAbsoluteLinearTransform(inputState, rotationFromNEDToECEF, originOfNEDInECEF);
		}

		/// \brief Converts a state in a NED representation to another NED representation
		/// \param[in] inputState -> a vector containing the input state in the input NED coords (N1)
		/// \param[in] originOfN1InECEF -> a vector containing the origin of N1 in ECEF coordinates
		/// \param[in] rotationFromN1ToECEF -> a 3x3 rotation matrix that rotates N1 to ECEF
		/// \param[in] originOfN2InECEF -> a vector containing the origin of the output NED coords (N2) in ECEF coordinates
		/// \param[in] rotationFromECEFToN2 -> a 3x3 rotation matrix that rotates from ECEF to N2
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam n1OriginSize -> The length of the originOfN1InECEF vector
		/// \tparam n2OriginSize -> The length of the originOfN2InECEF vector
		/// \return Returns the state in the second NED representation (N2)
		/// \throw std::invalid_argument if rotationFromN1ToECEF or rotationFromECEFToN2 is not orthonormal
		template <int inputSize, int n1OriginSize, int n2OriginSize>
		linearalgebra::Vector<double, inputSize> toNED(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, n1OriginSize>& originOfN1InECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromN1ToECEF,
													   const linearalgebra::Vector<double, n2OriginSize>& originOfN2InECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToN2)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toNED");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(n1OriginSize % 3 == 0 && n1OriginSize > 0, "N1 origin must have a length that's a multiple of 3 for fromNED::toNED");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(n2OriginSize % 3 == 0 && n2OriginSize > 0, "N2 origin must have a length that's a multiple of 3 for fromNED::toNED");

			// Initialize output state
			// If the NED frames have the same origin and axes, it will be unchanged from the input state
			linearalgebra::Vector<double, inputSize> outputState = inputState;

			// If the NED frames are not the same, we will have to go through ECEF
			if(n1OriginSize != n2OriginSize || !isNear(originOfN1InECEF, originOfN2InECEF, constants::TOLERANCE)
			   || !isNear(rotationFromN1ToECEF, linearalgebra::transpose(rotationFromECEFToN2), constants::TOLERANCE))
			{
				// Convert N1 state to ECEF and then ECEF to N2
				const linearalgebra::Vector<double, inputSize>& ecefState =
					relativeToAbsoluteLinearTransform(inputState, rotationFromN1ToECEF, originOfN1InECEF);
				outputState = absoluteToRelativeLinearTransform(ecefState, rotationFromECEFToN2, originOfN2InECEF);
			}

			return outputState;
		}

		/// \brief Converts a state in a NED representation to a spherical representation
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromECEFToSphericalNED -> a 3x3 rotation matrix that rotates from ECEF to spherical
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \return Returns the state in the spherical representation, [az, el, r] where 0 <= az < 2PI, -PI < el < PI, 0 < r
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToSphericalNED is not orthonormal
		template <int inputSize, int nedOriginSize, int sphericalOriginSize>
		linearalgebra::Vector<double, inputSize> toSpherical(const linearalgebra::Vector<double, inputSize>& inputState,
															 const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
															 const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
															 const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
															 const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToSphericalNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toSpherical");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0,
						  "NED origin must have a length that's a multiple of 3 for fromNED::toSpherical");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromNED::toSpherical");

			// Compute the NED state in the spherical frame
			// The toNED() function checks whether this can be done without going through ECEF first
			const linearalgebra::Vector<double, inputSize>& sphericalNEDState =
				fromNED::toNED(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfSphericalInECEF, rotationFromECEFToSphericalNED);

			// Convert those NED coordinates to spherical coordinates
			return NEDToSpherical(sphericalNEDState);
		}

		/// \brief Converts a state in a NED representation to a 2-D LOS representation
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
		/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to LOS
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
		/// \return Returns a 2-D line of sight measurement, [az, el] where 0 <= az < 2PI, -PI < el < PI
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToLOSNED is not orthonormal
		template <int inputSize, int nedOriginSize, int losOriginSize>
		linearalgebra::Vector<double, 2> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
											   const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
											   const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
											   const linearalgebra::Vector<double, losOriginSize>& originOfLOSInECEF,
											   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToLOSNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0, "NED origin must have a length that's a multiple of 3 for fromNED::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(losOriginSize % 3 == 0 && losOriginSize > 0, "LOS origin must have a length that's a multiple of 3 for fromNED::toLOS");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Compute the NED state in the LOS frame
			// The toNED() function checks whether this can be done without going through ECEF first
			const linearalgebra::Vector<double, 3>& losNEDState =
				fromNED::toNED(posOnly, originOfNEDInECEF, rotationFromNEDToECEF, originOfLOSInECEF, rotationFromECEFToLOSNED);

			// Convert those NED coordinates to a LOS measurement
			return NEDToLOS(losNEDState);
		}

		/// \brief Converts a state in a NED representation to a 2-D Ranged Conic representation [cos(theta), range]
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the RangedConic representation
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam rcOriginSize -> The length of the originOfRangedConicInECEF vector
		/// \return Returns a 2-D ranged conic measurement, [cos(theta), range]. -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna is not orthonormal
		template <int inputSize, int nedOriginSize, int rcOriginSize>
		linearalgebra::Vector<double, 2> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
													   const linearalgebra::Vector<double, rcOriginSize>& originOfRangedConicInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0,
						  "NED origin must have a length that's a multiple of 3 for fromNED::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(rcOriginSize % 3 == 0 && rcOriginSize > 0,
						  "Ranged conic origin must have a length that's a multiple of 3 for fromNED::toRangedConic");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Compute the antenna state in the ranged conic frame
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)
			const linearalgebra::Vector<double, 3>& antennaState =
				fromNED::toNED(posOnly, originOfNEDInECEF, rotationFromNEDToECEF, originOfRangedConicInECEF, rotationFromECEFToAntenna);

			// Convert those antenna coordinates to a ranged conic measurement
			return antennaToRangedConic(antennaState);
		}

		/// \brief Converts a state in a NED representation to a 1-D conic representation, cos(theta)
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the Conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic representation
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 1-D conic measurement, cos(theta). -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna is not orthonormal
		template <int inputSize, int nedOriginSize, int conicOriginSize>
		linearalgebra::Vector<double, 1> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
												 const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
												 const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0, "NED origin must have a length that's a multiple of 3 for fromNED::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
						  "Conic origin must have a length that's a multiple of 3 for fromNED::toConic");

			// Truncate state and covariance to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Compute the antenna state in the conic frame
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)
			const linearalgebra::Vector<double, 3>& antennaState =
				fromNED::toNED(posOnly, originOfNEDInECEF, rotationFromNEDToECEF, originOfConicInECEF, rotationFromECEFToAntenna);

			// Convert those antenna coordinates to a conic measurement
			return antennaToConic(antennaState);
		}

	} // namespace fromNED

	namespace fromSpherical
	{
		/// \brief Converts a state in a Spherical representation to ECEF
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates from spherical axes to ECEF
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfSphericalInECEF vector
		/// \return Returns the state in an ECEF representation
		/// \throw std::invalid_argument if rotationFromSphericalNEDToECEF is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Vector<double, inputSize> toECEF(const linearalgebra::Vector<double, inputSize>& inputState,
														const linearalgebra::Vector<double, originSize>& originOfSphericalInECEF,
														const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toECEF");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toECEF");

			// Convert spherical coordinates to NED coordinates
			const linearalgebra::Vector<double, inputSize>& NEDState = sphericalToNED(inputState);

			// Transform the NED coordinates to ecef
			return relativeToAbsoluteLinearTransform(NEDState, rotationFromSphericalNEDToECEF, originOfSphericalInECEF);
		}

		/// \brief Converts a state in a spherical representation to a NED representation
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates from spherical axes to ECEF
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromECEFToNED -> a 3x3 rotation matrix that rotates from ECEF to NED
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \return Returns the state in a NED representation
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToNED is not orthonormal
		template <int inputSize, int sphericalOriginSize, int nedOriginSize>
		linearalgebra::Vector<double, inputSize> toNED(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
													   const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toNED");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toNED");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0,
						  "NED origin must have a length that's a multiple of 3 for fromSpherical::toNED");

			// Convert spherical coordinates to NED coordinates, still in the spherical frame
			const linearalgebra::Vector<double, inputSize>& NEDState = sphericalToNED(inputState);

			// Transform to the other NED coordinates
			// The toNED() function checks whether this can be done without going through ECEF first
			return fromNED::toNED(NEDState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF, originOfNEDInECEF, rotationFromECEFToNED);
		}

		/// \brief Converts a state in a spherical representation, S1, to another spherical representation, S2
		/// \param[in] inputState -> a vector containing the state in [az, el, r] S1 coordinates
		/// \param[in] originOfS1InECEF -> a vector containing the origin of S1 in ECEF coordinates
		/// \param[in] rotationFromS1ToECEF -> a 3x3 rotation matrix that rotates from S1 axes to ECEF
		/// \param[in] originOfS2InECEF -> a vector containing the origin of S2 in ECEF coordinates
		/// \param[in] rotationFromECEFToS2 -> a 3x3 rotation matrix that rotates from ECEF to S2 axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam s1OriginSize -> The length of the originOfS1InECEF vector
		/// \tparam s2OriginSize -> The length of the originOfS2InECEF vector
		/// \return Returns the state in the second [az, el, r] spherical representation, S2. 0 <= az < 2PI, -PI < el < PI, 0 < r
		/// \throw std::invalid_argument if either rotationFromS1ToECEF or rotationFromECEFToS2 is not orthonormal
		template <int inputSize, int s1OriginSize, int s2OriginSize>
		linearalgebra::Vector<double, inputSize> toSpherical(const linearalgebra::Vector<double, inputSize>& inputState,
															 const linearalgebra::Vector<double, s1OriginSize>& originOfS1InECEF,
															 const linearalgebra::Matrix<double, 3, 3>& rotationFromS1ToECEF,
															 const linearalgebra::Vector<double, s2OriginSize>& originOfS2InECEF,
															 const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToS2)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0,
						  "Input state must have a length that's a multiple of 3 for fromSpherical::toSpherical");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(s1OriginSize % 3 == 0 && s1OriginSize > 0,
						  "S1 origin must have a length that's a multiple of 3 for fromSpherical::toSpherical");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(s2OriginSize % 3 == 0 && s2OriginSize > 0,
						  "S2 origin must have a length that's a multiple of 3 for fromSpherical::toSphericalState");

			// Initialize output state
			linearalgebra::Vector<double, inputSize> outputState = inputState;

			// If the spherical frames are not the same, we will have to go through ECEF
			if(s1OriginSize != s2OriginSize || !isNear(originOfS1InECEF, originOfS2InECEF, constants::TOLERANCE)
			   || !isNear(rotationFromS1ToECEF, linearalgebra::transpose(rotationFromECEFToS2), constants::TOLERANCE))
			{
				// Transform from S1 to ECEF to S2
				linearalgebra::Vector<double, inputSize> ecefState = fromSpherical::toECEF(inputState, originOfS1InECEF, rotationFromS1ToECEF);
				outputState = fromECEF::toSpherical(ecefState, originOfS2InECEF, rotationFromECEFToS2);
			}

			return outputState;
		}

		/// \brief Converts a state from a spherical representation to a 2-D LOS measurement
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
		/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to the LOS axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
		/// \return Returns a 2-D [az, el] LOS measurement. 0 <= az < 2PI, -PI < el < PI
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToLOSNED is not orthonormal
		template <int inputSize, int sphericalOriginSize, int losOriginSize>
		linearalgebra::Vector<double, 2> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
											   const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
											   const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
											   const linearalgebra::Vector<double, losOriginSize>& originOfLOSInECEF,
											   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToLOSNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(losOriginSize % 3 == 0 && losOriginSize > 0,
						  "LOS origin must have a length that's a multiple of 3 for fromSpherical::toLOS");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Calculate spherical state in the LOS frame
			// The toSpherical() function checks whether this can be done without going through ECEF first
			const linearalgebra::Vector<double, 3>& sphericalState = fromSpherical::toSpherical(
				posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF, originOfLOSInECEF, rotationFromECEFToLOSNED);

			// Extract azimuth and elevation components from (az,el,range)
			linearalgebra::Vector<double, 2> losState;
			losState.at(0) = sphericalState.at(0);
			losState.at(1) = sphericalState.at(1);

			return losState;
		}

		/// \brief Converts a state from a spherical representation to a 2-D ranged conic measurement, [cos(theta), range]
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
		/// The first row of this matrix corresponds to measurement axis of the antenna in ECEF.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 2-D ranged conic measurement, [cos(theta), range]. -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is not orthonormal
		template <int inputSize, int sphericalOriginSize, int conicOriginSize>
		linearalgebra::Vector<double, 2> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
													   const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
													   const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
													   const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0,
						  "Input state must have a length that's a multiple of 3 for fromSpherical::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
						  "Conic origin must have a length that's a multiple of 3 for fromSpherical::toRangedConic");

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Convert from spherical to antenna coordinates
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)
			const linearalgebra::Vector<double, 3>& antennaState = fromSpherical::toNED(
				posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF, originOfConicInECEF, rotationFromECEFToAntenna);

			// Transform from antenna frame to ranged conic and return
			return antennaToRangedConic(antennaState);
		}

		/// \brief Converts a state from a spherical representation to a 1-D conic measurement, cos(theta)
		/// \param[in] inputState -> a vector containing the state in spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
		/// The first row of this matrix corresponds to measurement axis of the antenna.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 1-D ranged conic measurement, cos(theta). -1.0 < cos(theta) < theta
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is not orthonormal
		template <int inputSize, int sphericalOriginSize, int conicOriginSize>
		linearalgebra::Vector<double, 1> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
												 const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
												 const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
						  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
						  "Conic origin must have a length that's a multiple of 3 for fromSpherical::toConic");

			// Declare variable to hold the conic state output
			linearalgebra::Vector<double, 1> conic;

			// Truncate state to just the position components
			// This will skip computations in helper functions whose results will get thrown away in later ones
			linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

			// Convert from spherical to antenna coordinates
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)
			const linearalgebra::Vector<double, 3>& antennaState = fromSpherical::toNED(
				posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF, originOfConicInECEF, rotationFromECEFToAntenna);

			// Transform from antenna frame to conic and return
			return antennaToConic(antennaState);
		}
	} // namespace fromSpherical

	namespace fromLOS
	{
		/// \brief Converts a 2-D LOS measurement to a 1-D conic measurement, cos(theta)
		/// \param[in] inputState -> a 2-D vector containing the state in [az, el] LOS representation
		/// \param[in] originOfLOSInECEF -> a 3-D vector containing the origin of the LOS representation in ECEF
		/// \param[in] rotationFromLOSNEDToECEF -> a 3x3 rotation matrix that rotates from LOS to ECEF
		/// \param[in] originOfConicInECEF -> a 3-D vector containing the origin of the conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to Conic
		/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 1-D conic measurement, cos(theta). -1.0 < cos(theta) < 1.0
		/// \throw std::invalid_argument if either rotationFromLOSNEDToECEF or rotationFromECEFToAntenna  is not orthonormal
		/// \throw std::invalid_argument if originOfLOSInECEF != originOfConicInECEF in position
		template <int losOriginSize, int conicOriginSize>
		linearalgebra::Vector<double, 1> toConic(const linearalgebra::Vector<double, 2>& inputState,
												 const linearalgebra::Vector<double, losOriginSize>& originOfLOSInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromLOSNEDToECEF,
												 const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
												 const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
		{
			static_assert(losOriginSize % 3 == 0 && losOriginSize > 0,
						  "fromLOS::toConic requires a los origin that is a multiple of three in length.");

			static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
						  "fromLOS::toConic requires a conic origin that is a multiple of three in length.");

			// Throw an error if the origins aren't at the same position
			const linearalgebra::Vector<double, 3> losOriginPos(originOfLOSInECEF.at(0), originOfLOSInECEF.at(1), originOfLOSInECEF.at(2));
			const linearalgebra::Vector<double, 3> conicOriginPos(originOfConicInECEF.at(0), originOfConicInECEF.at(1), originOfConicInECEF.at(2));

			if(!linearalgebra::isNear(losOriginPos, conicOriginPos, constants::TOLERANCE))
			{
				throw std::invalid_argument("LOS to Conic conversion is only valid when LOS and Conic representations have coincident origins.");
			}

			// Throw an error if either of the rotation matrices is not orthonormal
			if(!linearalgebra::isValidAsRotation(rotationFromLOSNEDToECEF, constants::TOLERANCE)
			   || !linearalgebra::isValidAsRotation(rotationFromECEFToAntenna, constants::TOLERANCE))
			{
				throw std::invalid_argument("Supplied an invalid rotation matrix to fromLOS::toConic");
			}

			// As the odds that the LOS and conic frames coincide (i.e. that the antenna baseline is perfectly aligned with true
			// North) are very small, we'll go ahead and just use the fromSpherical::toConic() function we already have

			// Up-convert the LOS to a spherical representation with unit range
			// Note, the choice of range is arbitrary and has no effect on the resulting conic
			const linearalgebra::Vector<double, 3> spherical(inputState.at(0), inputState.at(1), 1.0);

			// Transform to conic and return
			return fromSpherical::toConic(spherical, originOfLOSInECEF, rotationFromLOSNEDToECEF, originOfConicInECEF, rotationFromECEFToAntenna);
		}
	} // namespace fromLOS

} // /namespace ams::util::math::coordinateTransform

#endif
