/// \file TemplatedObservationMatrixGeneratorsFromECEF.h
/// \brief Implements the coordinate transformations

#ifndef TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_ECEF_H
#define TEMPLATED_OBSERVATION_MATRIX_GENERATORS_FROM_ECEF_H

// C/C++ includes

// Project includes
#include <math/utilities/CoordinateTransformComponents.h>
#include <math/utilities/TemplatedStateOnlyTransforms.h>
#include <stdexcept>

// External Project includes
namespace ams::util::math
{
	namespace observationMatrix::fromECEF
	{
		/// \brief Creates an observation matrix relating an ECEF representation to a NED representation
		/// \param[in] rotationToNED -> a 3x3 rotation matrix from ECEF to NED
		/// \tparam inputSize -> The length of the inputState vector
		/// \return Returns an inputSize x inputSize observation matrix
		/// \throw std::invalid_argument if the rotationToNED matrix is not orthonormal
		template <int inputSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toNED(const linearalgebra::Matrix<double, 3, 3>& rotationToNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toNED");

			return coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationToNED);
		}

		/// \brief Creates an observation matrix relating an ECEF representation to a Spherical representation
		/// \param[in] ecefState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF coordinates
		/// \param[in] rotationToSphericalNED -> a 3x3 rotation matrix that rotates the ECEF axes to the spherical axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfSphericalInECEF vector
		/// \return Returns an inputSize x inputSize observation matrix
		/// \throw std::invalid_argument if rotationToSphericalNED is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Matrix<double, inputSize, inputSize> toSpherical(const linearalgebra::Vector<double, inputSize>& ecefState,
																		const linearalgebra::Vector<double, originSize>& originOfNEDInECEF,
																		const linearalgebra::Matrix<double, 3, 3>& rotationToSphericalNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toSpherical");

			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toSpherical");

			// Compute the Jacobian of the rotation from ECEF to the sphericalNEDState
			auto jacobianECEFToSphericalNED = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationToSphericalNED);

			auto sphericalNEDState = coordinateTransform::fromECEF::toNED(ecefState, originOfNEDInECEF, rotationToSphericalNED);
			// Compute the Jacobian of the NED to spherical conversion
			auto jacobianSphericalNEDToSpherical = coordinateTransform::NEDToSphericalJacobian(sphericalNEDState);

			// Compute the observation matrix
			return jacobianSphericalNEDToSpherical * jacobianECEFToSphericalNED;
		}

		/// \brief Generates an observation matrix from ECEF to LOS
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF coordinates
		/// \param[in] rotationToLOSNED -> a 3x3 rotation matrix that rotates the ECEF axes to the LOS representation axes
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfLOSInECEF vector
		/// \return Returns 2x3 observation matrix
		/// \throw std::invalid_argument if rotationToLOSNED is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Matrix<double, 2, inputSize> toLOS(const linearalgebra::Vector<double, inputSize>& inputState,
														  const linearalgebra::Vector<double, originSize>& originOfLOSInECEF,
														  const linearalgebra::Matrix<double, 3, 3>& rotationToLOSNED)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toLOS");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toLOS");

			// Perform linear conversion to LOS frame
			auto LOSNEDState = coordinateTransform::absoluteToRelativeLinearTransform(inputState, rotationToLOSNED, originOfLOSInECEF);

			// Compute the Jacobian associated with this transform
			auto jacobianLOSNEDToLOS = coordinateTransform::NEDToLOSJacobian(LOSNEDState);

			// Get scaled rotation
			auto scaledRotation = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationToLOSNED);

			// Compute & return the observation matrix
			return jacobianLOSNEDToLOS * scaledRotation;
		}

		/// \brief Creates an observation matrix from ECEF representation to a 2-D Ranged Conic representation,
		/// [cos(theta), range]
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF coordinates
		/// \param[in] rotationToAntenna -> a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation
		/// axes. The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef
		/// coordinates.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfRangedConicInECEF vector
		/// \return Returns a 2x3 observation matrix
		/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Matrix<double, 2, inputSize> toRangedConic(const linearalgebra::Vector<double, inputSize>& inputState,
																  const linearalgebra::Vector<double, originSize>& originOfRangedConicInECEF,
																  const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toRangedConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toRangedConic");

			// Perform linear transform to the ranged conic frame
			auto antennaState = coordinateTransform::absoluteToRelativeLinearTransform(inputState, rotationToAntenna, originOfRangedConicInECEF);

			// Compute the jacobian associated with this conversion
			auto jacobianAntennaToRangedConic = coordinateTransform::antennaToRangedConicJacobian(antennaState);

			// Get scaled rotation
			auto scaledRotation = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationToAntenna);

			// Compute the observation matrix
			auto observationMatrix = jacobianAntennaToRangedConic * scaledRotation;

			return observationMatrix;
		}

		/// \brief Creates an observation matrix from an ECEF representation to a 1-D conic representation, cos(theta).  Can be used to project
		/// covariance or state into the appropriate coordinates
		/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
		/// \param[in] originOfConicInECEF -> a vector containing the origin of the conic representation in ECEF coordinates
		/// \param[in] rotationToAntenna ->  a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation axes.
		/// The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef coordinates.
		/// \tparam inputSize -> The length of the inputState vector
		/// \tparam originSize -> The length of the originOfConicInECEF vector
		/// \return Returns a 1x3 observation matrix
		/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
		template <int inputSize, int originSize>
		linearalgebra::Matrix<double, 1, inputSize> toConic(const linearalgebra::Vector<double, inputSize>& inputState,
															const linearalgebra::Vector<double, originSize>& originOfConicInECEF,
															const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
		{
			// Assert that inputSize must have 3 or more elements and be a multiple of 3
			static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toConic");

			// Assert that originSize must have 3 or more elements and be a multiple of 3
			static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toConic");

			// Perform linear transform to the ranged conic frame.
			auto antennaState = coordinateTransform::absoluteToRelativeLinearTransform(inputState, rotationToAntenna, originOfConicInECEF);

			// Convert antennaState coordinates to a ranged conic measurement
			auto outputState = coordinateTransform::antennaToConic(antennaState);

			// Compute the jacobian associated with this transform
			auto jacobianAntennaToConic = coordinateTransform::antennaToConicJacobian(antennaState);

			// Get scaled rotation
			auto scaledRotation = coordinateTransform::getJacobianFromRotationMatrix<inputSize>(rotationToAntenna);

			// Compute the transformed covariance matrix
			return jacobianAntennaToConic * scaledRotation;
		}
	} // /namespace observationMatrix::fromECEF
} // /namespace ams::util::math
#endif
