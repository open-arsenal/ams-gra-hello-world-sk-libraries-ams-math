/// \file TemplatedObservationMatrixGeneratorsFromNED.h
/// \brief Implements the coordinate transformations

#ifndef TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_NED_H
#define TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_NED_H

// C/C++ includes

// Project includes
#include <math/utilities/CoordinateTransformComponents.h>
#include <math/utilities/TemplatedStateOnlyTransforms.h>
#include <stdexcept>

// External Project includes
namespace ams::util::math
{
	namespace observationMatrix::fromNED
	{
		/// \brief Creates an observation matrix from a NED representation to an ECEF representation
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \tparam inputSize -> The length of the inputState vector
		/// \return Returns a linearalgebra::Matrix<double, inputSize, inputSize> corresponding to the observation matrix

		template <int inputSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toECEF(const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toECEF");

			// Compute the transformed covariance
			auto H = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromNEDToECEF);

			return H;
		}

		/// \brief Creates an observation matrix to translate from one NED representation to another NED representation
		/// \param[in] rotationFromN1ToECEF -> a 3x3 rotation matrix that rotates N1 to ECEF
		/// \param[in] rotationFromECEFToN2 -> a 3x3 rotation matrix that rotates from ECEF to N2
		/// \tparam inputSize -> The length of the inputState vector
		/// \return Returns a square linearalgebra::Matrix<double, inputSize, inputSize> corresponding to the observation matrix
		template <int inputSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toNED(const linearalgebra::Matrix<double, 3, 3>& rotationFromN1ToECEF,
																  const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToN2)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toNED");

			// Initialize output state and covariance
			// If the NED frames have the same origin and axes, the observation matrix is the identity matrix
			linearalgebra::Matrix<double, inputSize, inputSize> H;
			H.setToIdentity();

			// Store off flag indicating whether the axes of the two frames are the same, because we will use it twice
			const bool sameAxes(isNear(rotationFromN1ToECEF, linearalgebra::transpose(rotationFromECEFToN2), constants::TOLERANCE));

			// If the NED frames are not the same, we will have to go through ECEF

			// Note: do not need to check the origin points of the NED frames because the rotation in NED is defined by the origin.
			if(!sameAxes)
			{
				// The total rotation between both frames is rotationECEFToN2 * rotationFromN1ToECEF
				auto cumulativeRotation = rotationFromECEFToN2 * rotationFromN1ToECEF;

				// Create a Jacobian matrix of the correct size
				auto jacobian = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(cumulativeRotation);

				H = jacobian;
			}

			return H;
		}

		/// \brief Creates an observation matrix relating a state / covariance in a NED representation to a measurement in aspherical representation
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromECEFToSphericalNED -> a 3x3 rotation matrix that rotates from ECEF to spherical
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \return Returns a linearalgebra::Matrix<double, inputSize, inputSize> representation of the observationMatrix
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToSphericalNED is not orthonormal
		template <int inputSize, int nedOriginSize, int sphericalOriginSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toSpherical(
			const linearalgebra::Vector<double, inputSize>& inputState, const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
			const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
			const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
			const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToSphericalNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toSpherical");

			// Compute the cartesian state and covariance in the spherical frame
			// The toNED() function checks whether this can be done without going through ECEF first
			auto nedToNed = observationMatrix::fromNED::toNED<inputSize>(rotationFromNEDToECEF, rotationFromECEFToSphericalNED);

			auto nedState = coordinateTransform::fromNED::toNED(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfSphericalInECEF,
																rotationFromECEFToSphericalNED);

			// Compute the observation matrix
			auto H = coordinateTransform::NEDToSphericalJacobian<inputSize>(nedState) * nedToNed;

			return H;
		}

		/// \brief Creates an observation matrix from a NED representation to a 2-D LOS representation
		/// \param[in] inputState -> an inputState length vector describing the state of the corresponding observation matrix
		/// \param[in] originOfNEDInECEF -> a nedOriginSize length vector describing the location of the NED origin
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
		/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to LOS
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
		/// \return Returns a linearalgebra::Matrix<double, inputSize, inputSize> representation of the observationMatrix
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or
		/// rotationFromECEFToLOSNED are not orthonormal
		template <int inputSize, int nedOriginSize, int losOriginSize>
		linearalgebra::Matrix<double, 2, inputSize> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
														  const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
														  const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
														  const linearalgebra::Vector<double, losOriginSize>& originOfLOSInECEF,
														  const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToLOSNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(losOriginSize % 3 == 0 && losOriginSize > 0, "LOS origin must have a length that's a multiple of 3 for fromNED::toLOS");

			// Compute the cartesian state and covariance in the LOS frame
			auto nedState = coordinateTransform::fromNED::toNED(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfLOSInECEF,
																rotationFromECEFToLOSNED);
			auto ned2ned_H = observationMatrix::fromNED::toNED<inputSize>(rotationFromNEDToECEF, rotationFromECEFToLOSNED);

			auto H = coordinateTransform::NEDToLOSJacobian(nedState) * ned2ned_H;

			return H;
		}

		/// \brief Creates an observation matrix, H, to relate a NED representation to a 2-D Ranged Conic representation [cos(theta), range]
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the RangedConic representation
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam rcOriginSize -> The length of the originOfRangedConicInECEF vector
		/// \return Returns a linearalgebra::Matrix<2,inputSize> observation matrix
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna are not orthonormal
		template <int inputSize, int nedOriginSize, int rcOriginSize>
		linearalgebra::Matrix<double, 2, inputSize> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Compute the cartesian state in the ranged conic frame
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)

			auto nedState = coordinateTransform::fromNED::toNED(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfRangedConicInECEF,
																rotationFromECEFToAntenna);

			auto antennaJacobian = coordinateTransform::antennaToRangedConicJacobian(nedState);

			// Get scaled rotations
			auto scaledECEFToAntenna = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromECEFToAntenna);

			auto scaledNEDToECEF = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromNEDToECEF);

			auto H = antennaJacobian * scaledECEFToAntenna * scaledNEDToECEF;

			return H;
		}

		/// \brief Creates an observation matrix relating a NED representation to a measurement in a 1-D conic representation, cos(theta) with
		/// \param[in] inputState -> a vector containing the state in NED coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
		/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the Conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic representation
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a linearalgebra::Matrix<double, inputSize, inputSize> representation of the observationMatrix
		/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna are not orthonormal
		template <int inputSize, int nedOriginSize, int conicOriginSize>
		linearalgebra::Matrix<double, 1, inputSize> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Compute the cartesian state in the conic frame
			// The toNED() function checks whether this can be done without going through ECEF first

			// Note, toNED() can transform using a rotation matrix for any right-hand-rule coordinate frame,
			// not just the literal North, East, and Down axes.
			// (The naming conventions here are thus imperfect, but to an external user they are consistent.)
			auto nedState = coordinateTransform::fromNED::toNED(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfConicInECEF,
																rotationFromECEFToAntenna);

			// Convert the cartesian state and covariance to conic
			auto antennaToConicJacobian = coordinateTransform::antennaToConicJacobian(nedState);

			// Get scaled rotations
			auto scaledECEFToAntenna = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromECEFToAntenna);

			auto scaledNEDToECEF = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromNEDToECEF);

			auto H = antennaToConicJacobian * scaledECEFToAntenna * scaledNEDToECEF;

			return H;
		}
	}
} // /namespace ams::util::math

#endif
