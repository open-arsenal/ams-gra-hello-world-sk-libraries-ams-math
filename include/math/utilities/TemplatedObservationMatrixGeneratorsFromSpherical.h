/// \file TemplatedObservationMatrixGeneratorsFromSpherical.h
/// \brief Implements the coordinate transformations

#ifndef TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_SPHERICAL_H
#define TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_SPHERICAL_H

// C/C++ includes

// Project includes
#include <math/utilities/CoordinateTransformComponents.h>
#include <math/utilities/TemplatedObservationMatrixGeneratorsFromNED.h>
#include <math/utilities/TemplatedStateOnlyTransforms.h>
#include <stdexcept>

// External Project includes
namespace ams::util::math
{
	namespace observationMatrix::fromSpherical
	{
		/// \brief Creates an observation matrix relating a Spherical representation to an ECEF measurement
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates from spherical axes to ECEF
		/// \tparam inputSize -> The length of the inputState vector
		/// \return a linearalgebra::Matrix observation matrix for the two representations
		/// \throw std::invalid_argument if rotationFromSphericalNEDToECEF is not orthonormal
		template <int inputSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toECEF(const linearalgebra::Vector<double, inputSize>& inputState,
																   const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toECEF");

			// Compute the Jacobian associated with this transformation
			const linearalgebra::Matrix<double, inputSize, inputSize>& jacobianSphericalToNED =
				coordinateTransform::sphericalToNEDJacobian(inputState);

			// Generate a block-diagonal jacobian associated with that transform
			const linearalgebra::Matrix<double, inputSize, inputSize>& jacobianNEDToECEF =
				coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromSphericalNEDToECEF);

			// Compute the observation matrix
			auto H = jacobianNEDToECEF * jacobianSphericalToNED;

			return H;
		}
		/// \brief Creates an observation matrix relating a spherical representation to a measurement in a NED representation
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates from spherical axes to ECEF
		/// \param[in] rotationFromECEFToNED -> a 3x3 rotation matrix that rotates from ECEF to NED
		/// \tparam inputSize -> The length of the inputState vector
		/// \return Returns the state in a NED representation
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToNED is not orthonormal
		template <int inputSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toNED(const linearalgebra::Vector<double, inputSize>& inputState,
																  const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
																  const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toNED");

			auto jacobian1 = coordinateTransform::sphericalToNEDJacobian<inputSize>(inputState);

			auto ned2ned_H = observationMatrix::fromNED::toNED<inputSize>(rotationFromSphericalNEDToECEF, rotationFromECEFToNED);

			auto H = ned2ned_H * jacobian1;

			return H;
		}

		/// \brief Creates an observation matrix to relate one spherical representation, S1, to another spherical representation, S2
		/// \param[in] inputState -> a vector containing the state in [az, el, r] S1 coordinates where az and el are in RADIANS
		/// \param[in] originOfS1InECEF -> a vector containing the origin of S1 in ECEF coordinates
		/// \param[in] rotationFromS1ToECEF -> a 3x3 rotation matrix that rotates from S1 axes to ECEF
		/// \param[in] originOfS2InECEF -> a vector containing the origin of S2 in ECEF coordinates
		/// \param[in] rotationFromECEFToS2 -> a 3x3 rotation matrix that rotates from ECEF to S2 axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam s1OriginSize -> The length of the originOfS1InECEF vector
		/// \tparam s2OriginSize -> The length of the originOfS2InECEF vector
		/// \return Returns an inputSize x inputSize observation matrix
		/// \throw std::invalid_argument if either rotationFromS1ToECEF or rotationFromECEFToS2 is not orthonormal
		template <int inputSize, int s1OriginSize, int s2OriginSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toSpherical(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Allocate the observation matrix
			linearalgebra::Matrix<double, inputSize, inputSize> H;
			H.setToIdentity();

			// Store off flag indicating whether the axes of the two frames are the same, because we will use it twice
			bool sameAxes = isNear(rotationFromS1ToECEF, linearalgebra::transpose(rotationFromECEFToS2), constants::TOLERANCE);

			// Whether the covariance has to go through ECEF only has to do with the axes, not the origin
			if(!sameAxes)
			{
				// For the covariance, first transform from S1 to ECEF
				auto jacobianSphericalToNED = coordinateTransform::sphericalToNEDJacobian<inputSize>(inputState);

				auto jacobianNED2NED = observationMatrix::fromNED::toNED<inputSize>(rotationFromS1ToECEF, rotationFromECEFToS2);
				//	auto jacobianNEDToECEF = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromS1ToECEF);

				// Then ECEF to S2
				auto nedState2 = coordinateTransform::fromSpherical::toNED(inputState, originOfS1InECEF, rotationFromS1ToECEF, originOfS2InECEF,
																		   rotationFromECEFToS2);
				//	auto jacobianECEFToNED = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationFromECEFToS2);
				auto jacobianNEDToSpherical = coordinateTransform::NEDToSphericalJacobian(nedState2);

				// Create H
				H = jacobianNEDToSpherical * jacobianNED2NED * jacobianSphericalToNED;
			}

			return H;
		}

		/// \brief Creates an observation matrix relating a spherical representation to a 2-D LOS measurement
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
		/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to the LOS axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
		/// \return Returns the observation matrix as a linearalgebra::Matrix
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToLOSNED is not orthonormal
		template <int inputSize, int sphericalOriginSize, int losOriginSize>
		linearalgebra::Matrix<double, 2, inputSize> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Convert state and covariance to spherical coordinates w.r.t. the LOS's origin and axes
			// The toSpherical() functions checks whether this can be done without going through ECEF first

			auto H_NED = observationMatrix::fromSpherical::toNED(inputState, rotationFromSphericalNEDToECEF, rotationFromECEFToLOSNED);

			auto nedState = coordinateTransform::fromSpherical::toNED(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																	  originOfLOSInECEF, rotationFromECEFToLOSNED);

			auto H = coordinateTransform::NEDToLOSJacobian(nedState) * H_NED;

			return H;
		}

		/// \brief Creates an observation matrix relating a spherical representation to a 2-D ranged conic measurement,
		/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
		/// The first row of this matrix corresponds to measurement axis of the antenna in ECEF.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns a linearalgebra::Matrix<double, 2, 3> holding the observation matrix
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is not orthonormal
		template <int inputSize, int sphericalOriginSize, int conicOriginSize>
		linearalgebra::Matrix<double, 2, inputSize> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Convert from spherical to antenna coordinates
			auto H_NED = observationMatrix::fromSpherical::toNED(inputState, rotationFromSphericalNEDToECEF, rotationFromECEFToAntenna);

			auto nedState = coordinateTransform::fromSpherical::toNED(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																	  originOfConicInECEF, rotationFromECEFToAntenna);

			// Transform from antenna frame to ranged conic

			auto H = coordinateTransform::antennaToRangedConicJacobian(nedState) * H_NED;

			return H;
		}

		/// \brief Creates an observation matrix relating spherical coordinates to a 1-D conic measurement, cos(theta), with
		/// \param[in] inputState -> a vector containing the state in spherical coordinates
		/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
		/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
		/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
		/// The first row of this matrix corresponds to measurement axis of the antenna.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
		/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
		/// \return Returns an observation matrix relating a spherical coordinates to a conic measurement
		/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is
		/// not orthonormal
		template <int inputSize, int sphericalOriginSize, int conicOriginSize>
		linearalgebra::Matrix<double, 1, inputSize> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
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

			// Convert from spherical to antenna coordinates

			auto H_NED = observationMatrix::fromSpherical::toNED(inputState, rotationFromSphericalNEDToECEF, rotationFromECEFToAntenna);

			auto nedState = coordinateTransform::fromSpherical::toNED(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																	  originOfConicInECEF, rotationFromECEFToAntenna);

			// Transform from antenna frame to ranged conic

			auto H = coordinateTransform::antennaToConicJacobian(nedState) * H_NED;

			return H;
		}
	} // namespace fromSpherical

} // /namespace ams::util::math

#endif
