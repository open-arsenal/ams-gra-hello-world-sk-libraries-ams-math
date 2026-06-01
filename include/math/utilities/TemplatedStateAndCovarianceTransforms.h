/// \file TemplatedCoordinateTransforms.h
/// \brief Implements the coordinate transformations

#ifndef TEMPLATED_COORDINATE_AND_COVARIANCE_TRANSFORMS_H
#define TEMPLATED_COORDINATE_AND_COVARIANCE_TRANSFORMS_H

// C/C++ includes

// Project includes
#include <math/utilities/CoordinateTransformComponents.h>
#include <math/utilities/TemplatedObservationMatrixGeneratorsFromECEF.h>
#include <math/utilities/TemplatedObservationMatrixGeneratorsFromNED.h>
#include <math/utilities/TemplatedObservationMatrixGeneratorsFromSpherical.h>
#include <math/utilities/TemplatedStateOnlyTransforms.h>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

// External Project includes
namespace ams::util::math
{
	namespace coordinateTransform
	{
		namespace fromECEF
		{
			/// \brief Converts a state and covariance in an ECEF representation to a NED representation
			/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
			/// \param[in] inputCovariance -> a matrix containing the input covariance for ECEF coordinates
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF coordinates
			/// \param[in] rotationToNED -> a 3x3 rotation matrix from ECEF to NED
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfNEDInECEF vector
			/// \return Returns a std::pair containing the transformed state and covariance
			/// \throw std::invalid_argument if the rotationToNED matrix is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toNED(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfNEDInECEF, const linearalgebra::Matrix<double, 3, 3>& rotationToNED)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toNED");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toNED");

				// Transform the ECEF state to NED

				auto outputState = coordinateTransform::fromECEF::toNED(inputState, originOfNEDInECEF, rotationToNED);

				// Compute the transformed covariance using the observation matrix (jacobian in this case)
				auto outputCovariance = covarianceTransform(inputCovariance, observationMatrix::fromECEF::toNED<inputSize>(rotationToNED));

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in an ECEF representation to a Spherical representation
			/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
			/// \param[in] inputCovariance -> a matrix containing the input covariance in ECEF coordinates
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF coordinates
			/// \param[in] rotationToSphericalNED -> a 3x3 rotation matrix that rotates the ECEF axes to the spherical axes
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfSphericalInECEF vector
			/// \return Returns the a std::pair containing the state and covariance in spherical coordinates where the state is in the
			/// following format:, [az, el, r] where 0 <= az < 2PI, -PI < el < PI, 0 < r
			/// \throw std::invalid_argument if rotationToSphericalNED is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toSpherical(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfSphericalInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationToSphericalNED)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toSpherical");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toSpherical");

				// Linearly transform ECEF to the NED spherical frame

				auto outputState = coordinateTransform::fromECEF::toSpherical(inputState, originOfSphericalInECEF, rotationToSphericalNED);
				// Comput the observation matrix
				auto H = observationMatrix::fromECEF::toSpherical(inputState, originOfSphericalInECEF, rotationToSphericalNED);

				// Transform the covariance matrix using the observation matrix
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in an ECEF representation to a 2-D LOS representation.
			/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
			/// \param[in] inputCovariance -> a matrix containing the input covariance
			/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF coordinates
			/// \param[in] rotationToLOSNED -> a 3x3 rotation matrix that rotates the ECEF axes to the LOS representation axes
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfLOSInECEF vector
			/// \return Returns a 2-D los measurement w/ associated 2x2 covariance matrix
			/// \throw std::invalid_argument if rotationToLOSNED is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toLOS(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfLOSInECEF, const linearalgebra::Matrix<double, 3, 3>& rotationToLOSNED)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toLOS");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toLOS");

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Perform linear conversion to LOS frame

				auto outputState = coordinateTransform::fromECEF::toLOS(posOnly, originOfLOSInECEF, rotationToLOSNED);

				// Compute the observation matrix
				auto H = observationMatrix::fromECEF::toLOS(inputState, originOfLOSInECEF, rotationToLOSNED);

				// Compute the transformed covariance
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in an ECEF representation to a 2-D Ranged Conic representation,
			/// [cos(theta), range]
			/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
			/// \param[in] inputCovariance -> a matrix containing the input covariance associated with the input state
			/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF coordinates
			/// \param[in] rotationToAntenna -> a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation
			/// axes. The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef
			/// coordinates.
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfRangedConicInECEF vector
			/// \return Returns a 2-D ranged conic measurement and associated covariance where the conic
			/// measurement takes the form, [cos(theta), range], -1.0 < cos(theta) < 1.0
			/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toRangedConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfRangedConicInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0,
							  "Input state must have a length that's a multiple of 3 for fromECEF::toRangedConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toRangedConic");

				// Truncate state and covariance to just the position components only
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Perform linear transform to the ranged conic frame

				auto outputState = coordinateTransform::fromECEF::toRangedConic(posOnly, originOfRangedConicInECEF, rotationToAntenna);
				auto H = observationMatrix::fromECEF::toRangedConic(inputState, originOfRangedConicInECEF, rotationToAntenna);

				// Compute the transformed covariance
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in an ECEF representation to a 1-D conic representation, cos(theta) and
			/// associated variance
			/// \param[in] inputState -> a vector containing the input state in ECEF coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfConicInECEF -> a vector containing the origin of the conic representation in ECEF coordinates
			/// \param[in] rotationToAntenna ->  a 3x3 rotation matrix that rotates the ECEF axes to the RangedConic representation axes.
			/// The first row of the rotation matrix should correspond to the direction of the antenna measurement axis in ecef coordinates.
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfConicInECEF vector
			/// \return Returns a std::pair containing a 1-D conic measurement and variance where the measurement takes the form,
			/// cos(theta). -1.0 < cos(theta) < 1.0
			/// \throw std::invalid_argument if rotationToAntenna is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, 1>, linearalgebra::Matrix<double, 1, 1>> toConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfConicInECEF, const linearalgebra::Matrix<double, 3, 3>& rotationToAntenna)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromECEF::toConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromECEF::toConic");

				// Truncate state and covariance to just the position components only
				const linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				auto outputState = coordinateTransform::fromECEF::toConic(posOnly, originOfConicInECEF, rotationToAntenna);

				// Compute the observation matrix
				const auto H = observationMatrix::fromECEF::toConic(inputState, originOfConicInECEF, rotationToAntenna);

				// Compute the transformed covariance matrix
				const linearalgebra::Matrix<double, 1, 1> outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}
		} // namespace fromECEF

		namespace fromNED
		{
			/// \brief Converts a state and covariance in a NED representation to an ECEF representation
			/// \param[in] inputState -> a vector containing the input state in NED coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
			/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfNEDInECEF vector
			/// \return Returns a std::pair containing the state and covariance in ECEF
			/// \throw std::invalid_argument if rotationFromNEDToECEF is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toECEF(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfNEDInECEF, const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toECEF");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0, "Origin must have a length that's a multiple of 3 for fromNED::toECEF");

				// Linearly transform from NED to the ECEF frame
				auto outputState = coordinateTransform::fromNED::toECEF(inputState, originOfNEDInECEF, rotationFromNEDToECEF);

				// Compute the observation matrix
				auto H = observationMatrix::fromNED::toECEF<inputSize>(rotationFromNEDToECEF);

				// Compute the transformed covariance
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a NED representation to another NED representation
			/// \param[in] inputState -> a vector containing the input state in the input NED coords (N1)
			/// \param[in] inputCovariance -> a matrix containing the covariance of the input state
			/// \param[in] originOfN1InECEF -> a vector containing the origin of N1 in ECEF coordinates
			/// \param[in] rotationFromN1ToECEF -> a 3x3 rotation matrix that rotates N1 to ECEF
			/// \param[in] originOfN2InECEF -> a vector containing the origin of the output NED coords (N2) in ECEF coordinates
			/// \param[in] rotationFromECEFToN2 -> a 3x3 rotation matrix that rotates from ECEF to N2
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam n1OriginSize -> The length of the originOfN1InECEF vector
			/// \tparam n2OriginSize -> The length of the originOfN2InECEF vector
			/// \return Returns a std::pair containing the state and covariance in the N2 representation
			/// \throw std::invalid_argument if rotationFromN1ToECEF or rotationFromECEFToN2 are not orthonormal
			template <int inputSize, int n1OriginSize, int n2OriginSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toNED(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, n1OriginSize>& originOfN1InECEF, const linearalgebra::Matrix<double, 3, 3>& rotationFromN1ToECEF,
				const linearalgebra::Vector<double, n2OriginSize>& originOfN2InECEF, const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToN2)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toNED");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(n1OriginSize % 3 == 0 && n1OriginSize > 0, "N1 origin must have a length that's a multiple of 3 for fromNED::toNED");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(n2OriginSize % 3 == 0 && n2OriginSize > 0, "N2 origin must have a length that's a multiple of 3 for fromNED::toNED");

				// Initialize output state and covariance
				// If the NED frames have the same origin and axes, they will be unchanged from the inputs
				auto outputCovariance = inputCovariance;

				auto H = observationMatrix::fromNED::toNED<inputSize>(rotationFromN1ToECEF, rotationFromECEFToN2);
				linearalgebra::Matrix<double, inputSize, inputSize> identity;
				identity.setToIdentity();

				auto outputState =
					coordinateTransform::fromNED::toNED(inputState, originOfN1InECEF, rotationFromN1ToECEF, originOfN2InECEF, rotationFromECEFToN2);

				// optimization : only do the math if it's reasonable to do so
				if(!isNear(identity, H))
				{
					outputCovariance = covarianceTransform(inputCovariance, H);
				}

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a NED representation to a spherical representation
			/// \param[in] inputState -> a vector containing the state in NED coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance corresponding to the input state
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
			/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
			/// \param[in] rotationFromECEFToSphericalNED -> a 3x3 rotation matrix that rotates from ECEF to spherical
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
			/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
			/// \return Returns a std::pair containing the state and covariance in the spherical representation, where the state takes the
			/// form [az, el, r] where 0 <= az < 2PI, -PI < el < PI, 0 < r
			/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToSphericalNED is not orthonormal
			template <int inputSize, int nedOriginSize, int sphericalOriginSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toSpherical(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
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

				// Compute the cartesian state and covariance in the spherical frame
				// The toNED() function checks whether this can be done without going through ECEF first
				auto outputState = coordinateTransform::fromNED::toSpherical(inputState, originOfNEDInECEF, rotationFromNEDToECEF,
																			 originOfSphericalInECEF, rotationFromECEFToSphericalNED);

				// Compute the observation matrix
				auto H = observationMatrix::fromNED::toSpherical(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfSphericalInECEF,
																 rotationFromECEFToSphericalNED);

				// Convert the cartesian state and covariance to spherical
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a NED representation to a 2-D LOS representation
			/// \param[in] inputState -> a vector containing the state in NED coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the inputState
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
			/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
			/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
			/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to LOS
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
			/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
			/// \return Returns a std::pair containing a 2-D line of sight measurement and associated 2x2 covariance, where the state
			/// takes the form [az, el] where 0 <= az < 2PI, -PI < el < PI
			/// \throw std::invalid_argument if either rotationFromNEDToECEF or
			/// rotationFromECEFToLOSNED are not orthonormal
			template <int inputSize, int nedOriginSize, int losOriginSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toLOS(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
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

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Compute the cartesian state and covariance in the LOS frame

				auto outputState = coordinateTransform::fromNED::toLOS(posOnly, originOfNEDInECEF, rotationFromNEDToECEF, originOfLOSInECEF,
																	   rotationFromECEFToLOSNED);

				// Compute observation matrix
				auto H = observationMatrix::fromNED::toLOS(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfLOSInECEF,
														   rotationFromECEFToLOSNED);
				// Convert the cartesian state and covariance to LOS

				const linearalgebra::Matrix<double, 2, 2> outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a NED representation to a 2-D Ranged Conic representation [cos(theta), range]
			///  with associated covariance
			/// \param[in] inputState -> a vector containing the state in NED coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
			/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
			/// \param[in] originOfRangedConicInECEF -> a vector containing the origin of the RangedConic representation in ECEF
			/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the RangedConic representation
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
			/// \tparam rcOriginSize -> The length of the originOfRangedConicInECEF vector
			/// \return Returns a std::pair containing 2-D ranged conic measurement and associated 2x2 covariance where the measurement
			/// takes the form: [cos(theta), range]. -1.0 < cos(theta) < 1.0
			/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna are not orthonormal
			template <int inputSize, int nedOriginSize, int rcOriginSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toRangedConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
				const linearalgebra::Vector<double, rcOriginSize>& originOfRangedConicInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0,
							  "Input state must have a length that's a multiple of 3 for fromNED::toRangedConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0,
							  "NED origin must have a length that's a multiple of 3 for fromNED::toRangedConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(rcOriginSize % 3 == 0 && rcOriginSize > 0,
							  "Ranged conic origin must have a length that's a multiple of 3 for fromNED::toRangedConic");

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Compute the cartesian state and covariance in the ranged conic frame

				auto outputState = coordinateTransform::fromNED::toRangedConic(posOnly, originOfNEDInECEF, rotationFromNEDToECEF,
																			   originOfRangedConicInECEF, rotationFromECEFToAntenna);
				// const linearalgebra::Vector<double, 2> outputState = coordinateTransform::antennaToRangedConic(nedState);

				// Compute the observation matrix
				const auto H = observationMatrix::fromNED::toRangedConic(inputState, originOfNEDInECEF, rotationFromNEDToECEF,
																		 originOfRangedConicInECEF, rotationFromECEFToAntenna);

				// Compute the output covariance
				const linearalgebra::Matrix<double, 2, 2> outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a NED representation to a 1-D conic representation, cos(theta) with
			/// associated variance
			/// \param[in] inputState -> a vector containing the state in NED coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the inputState
			/// \param[in] originOfNEDInECEF -> a vector containing the origin of the NED representation in ECEF
			/// \param[in] rotationFromNEDToECEF -> a 3x3 rotation matrix that rotates from NED to ECEF
			/// \param[in] originOfConicInECEF -> a vector containing the origin of the Conic representation in ECEF
			/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic representation
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam nedOriginSize -> The length of the originOfNEDInECEF vector
			/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
			/// \return Returns a a std::pair containing the 1-D conic measurement and variance where the measurement takes the form:
			/// cos(theta). -1.0 < cos(theta) < 1.0
			/// \throw std::invalid_argument if either rotationFromNEDToECEF or rotationFromECEFToAntenna are not orthonormal
			template <int inputSize, int nedOriginSize, int conicOriginSize>
			std::pair<linearalgebra::Vector<double, 1>, linearalgebra::Matrix<double, 1, 1>> toConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, nedOriginSize>& originOfNEDInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromNEDToECEF,
				const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromNED::toConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(nedOriginSize % 3 == 0 && nedOriginSize > 0,
							  "NED origin must have a length that's a multiple of 3 for fromNED::toConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
							  "Conic origin must have a length that's a multiple of 3 for fromNED::toConic");

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Compute the cartesian state and covariance in the conic frame
				auto outputState = coordinateTransform::fromNED::toConic(posOnly, originOfNEDInECEF, rotationFromNEDToECEF, originOfConicInECEF,
																		 rotationFromECEFToAntenna);

				// Compute the observation matrix
				auto H = observationMatrix::fromNED::toConic(inputState, originOfNEDInECEF, rotationFromNEDToECEF, originOfConicInECEF,
															 rotationFromECEFToAntenna);

				// Compute the covariance
				linearalgebra::Matrix<double, 1, 1> outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}
		} // namespace fromNED

		namespace fromSpherical
		{
			/// \brief Converts a state and covariance in a Spherical representation to ECEF
			/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
			/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates from spherical axes to ECEF
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam originSize -> The length of the originOfSphericalInECEF vector
			/// \return Returns a std::pair containing the state and covariance in an ECEF representation
			/// \throw std::invalid_argument if rotationFromSphericalNEDToECEF is not orthonormal
			template <int inputSize, int originSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toECEF(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, originSize>& originOfSphericalInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0, "Input state must have a length that's a multiple of 3 for fromSpherical::toECEF");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(originSize % 3 == 0 && originSize > 0,
							  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toECEF");

				// Convert spherical coordinates to cartesian coordinates
				const auto outputState =
					coordinateTransform::fromSpherical::toECEF(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF);

				// Compute the observation Matrix, H
				const auto H = observationMatrix::fromSpherical::toECEF(inputState, rotationFromSphericalNEDToECEF);

				// Compute the transformed covariance
				const linearalgebra::Matrix<double, inputSize, inputSize> outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a spherical representation to a NED representation
			/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
			/// \param[in] inputCovariance -> a matrix containing the covariance of the input state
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
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toNED(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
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

				auto outputState = fromSpherical::toNED(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF, originOfNEDInECEF,
														rotationFromECEFToNED);

				const auto H = observationMatrix::fromSpherical::toNED(inputState, rotationFromSphericalNEDToECEF, rotationFromECEFToNED);

				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance in a spherical representation, S1, to another spherical representation, S2
			/// \param[in] inputState -> a vector containing the state in [az, el, r] S1 coordinates where az and el are in RADIANS
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfS1InECEF -> a vector containing the origin of S1 in ECEF coordinates
			/// \param[in] rotationFromS1ToECEF -> a 3x3 rotation matrix that rotates from S1 axes to ECEF
			/// \param[in] originOfS2InECEF -> a vector containing the origin of S2 in ECEF coordinates
			/// \param[in] rotationFromECEFToS2 -> a 3x3 rotation matrix that rotates from ECEF to S2 axes
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam s1OriginSize -> The length of the originOfS1InECEF vector
			/// \tparam s2OriginSize -> The length of the originOfS2InECEF vector
			/// \return Returns the a std::pair containing the state in the second [az, el, r] spherical representation and associated
			/// covariance, S2. 0 <= az < 2PI, -PI < el < PI, 0 < r
			/// \throw std::invalid_argument if either rotationFromS1ToECEF or rotationFromECEFToS2 is not orthonormal
			template <int inputSize, int s1OriginSize, int s2OriginSize>
			std::pair<linearalgebra::Vector<double, inputSize>, linearalgebra::Matrix<double, inputSize, inputSize>> toSpherical(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, s1OriginSize>& originOfS1InECEF, const linearalgebra::Matrix<double, 3, 3>& rotationFromS1ToECEF,
				const linearalgebra::Vector<double, s2OriginSize>& originOfS2InECEF, const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToS2)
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

				// Initialize output state and covariance
				// If the spherical frames have the same origin and axes, they will be unchanged from the inputs
				auto outputState = coordinateTransform::fromSpherical::toSpherical(inputState, originOfS1InECEF, rotationFromS1ToECEF,
																				   originOfS2InECEF, rotationFromECEFToS2);

				auto H = observationMatrix::fromSpherical::toSpherical(inputState, originOfS1InECEF, rotationFromS1ToECEF, originOfS2InECEF,
																	   rotationFromECEFToS2);

				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance from a spherical representation to a 2-D LOS measurement with associated covariance
			/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
			/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
			/// \param[in] originOfLOSInECEF -> a vector containing the origin of the LOS representation in ECEF
			/// \param[in] rotationFromECEFToLOSNED -> a 3x3 rotation matrix that rotates from ECEF to the LOS axes
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
			/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
			/// \return Returns a std::pair containing a 2-D [az, el] LOS measurement with associated 2x2 covariance where the measurement
			/// bounds are: 0 <= az < 2PI, -PI < el < PI
			/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToLOSNED is not orthonormal
			template <int inputSize, int sphericalOriginSize, int losOriginSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toLOS(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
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

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Convert state and covariance to spherical coordinates w.r.t. the LOS's origin and axes
				// The toSpherical() functions checks whether this can be done without going through ECEF first
				auto H = observationMatrix::fromSpherical::toLOS(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																 originOfLOSInECEF, rotationFromECEFToLOSNED);

				// Extract the (az,el) components of the state
				auto outputState = coordinateTransform::fromSpherical::toLOS(posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																			 originOfLOSInECEF, rotationFromECEFToLOSNED);

				// Extract the (az,el) submatrix of the covariance
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance from a spherical representation to a 2-D ranged conic measurement,
			/// [cos(theta), range]
			/// \param[in] inputState -> a vector containing the state in [az, el, r] spherical coordinates where az and el are in RADIANS
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
			/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
			/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
			/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
			/// The first row of this matrix corresponds to measurement axis of the antenna in ECEF.
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
			/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
			/// \return Returns a std::pair containing 2-D ranged conic measurement, [cos(theta), range]. -1.0 < cos(theta) < 1.0 with
			/// associated 2x2 covariance
			/// \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is not orthonormal
			template <int inputSize, int sphericalOriginSize, int conicOriginSize>
			std::pair<linearalgebra::Vector<double, 2>, linearalgebra::Matrix<double, 2, 2>> toRangedConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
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

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				// Convert from spherical to antenna coordinates
				// The toNED() functions checks whether this can be done without going through ECEF first

				auto H = observationMatrix::fromSpherical::toRangedConic(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																		 originOfConicInECEF, rotationFromECEFToAntenna);

				auto outputState = coordinateTransform::fromSpherical::toRangedConic(posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																					 originOfConicInECEF, rotationFromECEFToAntenna);

				// Transform from antenna frame to ranged conic
				auto outputCovariance = covarianceTransform(inputCovariance, H);

				return std::make_pair(outputState, outputCovariance);
			}

			/// \brief Converts a state and covariance from a spherical representation to a 1-D conic measurement, cos(theta), with
			/// associated variance
			/// \param[in] inputState -> a vector containing the state in spherical coordinates
			/// \param[in] inputCovariance -> a matrix containing the covariance associated with the input state
			/// \param[in] originOfSphericalInECEF -> a vector containing the origin of the spherical representation in ECEF
			/// \param[in] rotationFromSphericalNEDToECEF -> a 3x3 rotation matrix that rotates the spherical axes to ECEF
			/// \param[in] originOfConicInECEF -> a vector containing the origin of the ranged conic representation in ECEF
			/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to the Conic axes
			/// The first row of this matrix corresponds to measurement axis of the antenna.
			/// \tparam inputSize -> The length of the inputState vector
			/// \tparam sphericalOriginSize -> The length of the originOfSphericalInECEF vector
			/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
			/// \return Returns a std::pair containing a 1-D ranged conic measurement, cos(theta) and associated variance. -1.0 <
			/// cos(theta) < theta \throw std::invalid_argument if either rotationFromSphericalNEDToECEF or rotationFromECEFToAntenna is
			/// not orthonormal
			template <int inputSize, int sphericalOriginSize, int conicOriginSize>
			std::pair<linearalgebra::Vector<double, 1>, linearalgebra::Matrix<double, 1, 1>> toConic(
				const linearalgebra::Vector<double, inputSize>& inputState,
				const linearalgebra::Matrix<double, inputSize, inputSize>& inputCovariance,
				const linearalgebra::Vector<double, sphericalOriginSize>& originOfSphericalInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromSphericalNEDToECEF,
				const linearalgebra::Vector<double, conicOriginSize>& originOfConicInECEF,
				const linearalgebra::Matrix<double, 3, 3>& rotationFromECEFToAntenna)
			{
				// Assert that inputSize must have 3 or more elements and be a multiple of 3
				static_assert(inputSize % 3 == 0 && inputSize > 0,
							  "Input state must have a length that's a multiple of 3 for fromSpherical::toConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(sphericalOriginSize % 3 == 0 && sphericalOriginSize > 0,
							  "Spherical origin must have a length that's a multiple of 3 for fromSpherical::toConic");

				// Assert that originSize must have 3 or more elements and be a multiple of 3
				static_assert(conicOriginSize % 3 == 0 && conicOriginSize > 0,
							  "Conic origin must have a length that's a multiple of 3 for fromSpherical::toConic");

				// Truncate state and covariance to just the position components
				// This will skip computations in helper functions whose results will get thrown away in later ones
				linearalgebra::Vector<double, 3> posOnly(inputState.at(0), inputState.at(1), inputState.at(2));

				auto H = observationMatrix::fromSpherical::toConic(inputState, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																   originOfConicInECEF, rotationFromECEFToAntenna);

				auto outputCovariance = covarianceTransform(inputCovariance, H);

				auto outputState = coordinateTransform::fromSpherical::toConic(posOnly, originOfSphericalInECEF, rotationFromSphericalNEDToECEF,
																			   originOfConicInECEF, rotationFromECEFToAntenna);

				return std::make_pair(outputState, outputCovariance);
			}
		} // namespace fromSpherical

		namespace fromLOS
		{
			/// \brief Converts a 2-D LOS measurement and 2x2 covariance to a 1-D conic measurement, cos(theta), with associated
			/// variance
			/// \param[in] inputState -> a 2-D vector containing the state in [az, el] LOS representation where az and el are in RADIANS
			/// \param[in] inputCovariance -> a 2x2 matrix containing the covariance associated with the LOS measurement
			/// \param[in] originOfLOSInECEF -> a 3-D vector containing the origin of the LOS representation in ECEF
			/// \param[in] rotationFromLOSNEDToECEF -> a 3x3 rotation matrix that rotates from LOS to ECEF
			/// \param[in] originOfConicInECEF -> a 3-D vector containing the origin of the conic representation in ECEF
			/// \param[in] rotationFromECEFToAntenna -> a 3x3 rotation matrix that rotates from ECEF to Conic
			/// \tparam losOriginSize -> The length of the originOfLOSInECEF vector
			/// \tparam conicOriginSize -> The length of the originOfConicInECEF vector
			/// \return Returns a std::pair containing a 1-D conic measurement and variance where the measurement takes the form:
			/// cos(theta). -1.0 < cos(theta) < 1.0
			/// \throw std::invalid_argument if either rotationFromLOSNEDToECEF or rotationFromECEFToAntenna  is not orthonormal
			/// \throw std::invalid_argument if originOfLOSInECEF != originOfConicInECEF in position
			template <int losOriginSize, int conicOriginSize>
			std::pair<linearalgebra::Vector<double, 1>, linearalgebra::Matrix<double, 1, 1>> toConic(
				const linearalgebra::Vector<double, 2>& inputState, const linearalgebra::Matrix<double, 2, 2>& inputCovariance,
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
				const linearalgebra::Vector<double, 3> conicOriginPos(originOfConicInECEF.at(0), originOfConicInECEF.at(1),
																	  originOfConicInECEF.at(2));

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
				// North) are very small, we'll go ahead and just use the fromSpherical::toLOS() function we already have

				// Up-convert the LOS to a spherical representation with unit range
				// Note, the choice of range is arbitrary and has no effect on the resulting conic
				const linearalgebra::Vector<double, 3> spherical(inputState.at(0), inputState.at(1), 1.0);

				// Transform to a LOS with respect to the conic frame, then to the conic itself
				// The former will be needed to form the jacobian for the covariance transform
				const linearalgebra::Vector<double, 2>& losState2 =
					fromSpherical::toLOS(spherical, originOfLOSInECEF, rotationFromLOSNEDToECEF, originOfConicInECEF, rotationFromECEFToAntenna);

				// Get useful constants from losState2
				const double cosAz(std::cos(losState2.at(0)));
				const double sinAz(std::sin(losState2.at(0)));
				const double cosEl(std::cos(losState2.at(1)));
				const double sinEl(std::sin(losState2.at(1)));

				// Complete the transformation to conic
				const linearalgebra::Vector<double, 1> outputState(std::clamp(cosAz * cosEl, -1.0, 1.0));

				// For the covariance, we will do the LOS -> LOS transform via rotation by the roll angle between the LOS and Conic
				// frames, and the final LOS -> Conic transform in the conic's coordinate frame using a jacobian.
				// (Differences in yaw and pitch don't affect the az-el axes of the LOS frame, leaving the uncertainty ellipse unchanged.
				// A roll angle, however, will rotate the az-el axes and require the covariance matrix to re-express the orientation of
				// the uncertainty ellipse with respect to the new axes.)

				// Get total rotation matrix from LOS to conic and its Euler angles
				const linearalgebra::Matrix<double, 3, 3>& rotationFromLOSToConic = rotationFromECEFToAntenna * rotationFromLOSNEDToECEF;
				std::shared_ptr<linearalgebra::Vector<Radian, 3>> losToConicEulerAngles = coordinateTransform::eulerAngles(rotationFromLOSToConic);

				// Extract roll angle
				double rollAngle = 0.0;
				if(losToConicEulerAngles != nullptr)
				{
					rollAngle = losToConicEulerAngles->at(2).valueRadians();
				}

				// Form rotation matrix from roll angle
				linearalgebra::Matrix<double, 2, 2> rollRotation;
				rollRotation.at(0, 0) = std::cos(rollAngle);
				rollRotation.at(0, 1) = -1.0 * std::sin(rollAngle);
				rollRotation.at(1, 0) = std::sin(rollAngle);
				rollRotation.at(1, 1) = std::cos(rollAngle);

				// Construct jacobian for LOS -> conic (in the conic's coordinate frame)
				// In this case, the first-order jacobian would result in a conic variance of zero for certain az and el values
				// So we use a second-order
				const double secondOrderTerm(-1.0 * cosAz * cosEl / std::sqrt(2.0));
				linearalgebra::Matrix<double, 1, 2> losToConicJacobian;
				losToConicJacobian(0, 0) = -1.0 * sinAz * cosEl + secondOrderTerm;
				losToConicJacobian(0, 1) = -1.0 * cosAz * sinEl + secondOrderTerm;

				// Transform covariance via jacobian and exit
				const linearalgebra::Matrix<double, 1, 1> outputCovariance = covarianceTransform(inputCovariance, losToConicJacobian * rollRotation);

				return std::make_pair(outputState, outputCovariance);
			}
		} // namespace fromLOS
	}
} // /namespace ams::util::math

#endif
