/// \file CovarianceMatrix.h
/// Defines common functions specific to covariance matrices, a specific type of Matrix

#ifndef COVARIANCEMATRIX_H
#define COVARIANCEMATRIX_H

// Associated Header
#include <math/linearalgebra/Matrix.h>

// C++ system includes
#include <cmath>

// Related project Files
#include <math/utilities/Constants.h>
#include <math/utilities/LinearAlgebraUtils.h>

#include <memory>
#include <stdexcept>

/// \namespace ams math utilities
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::linearalgebra
{
	/// \namespace linearalgebra
	/// \brief A namespace for linearalgebra.

	/// \class CovarianceMatrix
	/// \brief a class that holds the Covariance Matrix for Matrix operation and Linear Algerbra
	template <class T, int sideLength>
	class CovarianceMatrix : public Matrix<T, sideLength, sideLength>
	{
	public:
		/// \brief Constructor
		CovarianceMatrix();

		/// \brief Copy constructor
		/// \param objectToCopy The covariance matrix to populate the new covariance matrix being created.
		CovarianceMatrix(const CovarianceMatrix<T, sideLength>& objectToCopy) = default;

		/// \brief Copy constructor
		/// \param objectToCopy A square matrix from which a new covariance matrix is created.
		explicit CovarianceMatrix(const Matrix<T, sideLength, sideLength>& objectToCopy);

		/// \brief Move constructor
		/// \param objectToCopy The covariance matrix to populate the new covariance matrix being created.
		CovarianceMatrix(CovarianceMatrix<T, sideLength>&& objectToCopy) noexcept = default;

		/// Shared pointer type definition
		using Ptr = std::shared_ptr<CovarianceMatrix<T, sideLength>>;

		/// Constant shared pointer type definition
		using Ptrc = std::shared_ptr<const CovarianceMatrix<T, sideLength>>;

		/// \brief Destructor
		~CovarianceMatrix() override = default;

		/// \brief Assignment operator.
		/// \param objectToCopy The value to assign to each element of the matrix.
		/// \return The Covariance Matrix.
		CovarianceMatrix<T, sideLength>& operator=(const CovarianceMatrix<T, sideLength>& objectToCopy) = default;

		/// \brief Assignment operator.
		/// \param objectToCopy The value to assign to each element of the matrix.
		/// \return The Covariance Matrix.
		CovarianceMatrix<T, sideLength>& operator=(CovarianceMatrix<T, sideLength>&& objectToCopy) noexcept = default;

		/// \brief Assignment operator for copying a Matrix into a Covariance Matrix.
		/// \param objectToCopy The value to assign to each element of the matrix.
		/// \return The Covariance Matrix.
		CovarianceMatrix<T, sideLength>& operator=(const Matrix<T, sideLength, sideLength>& objectToCopy);

		/// \brief Calculates the Chi-square value of a covariance matrix with respect to the input vector.
		/// \remark The Chi-square algorithm is T = transpose(vector) * inverse(covariance) * vector.
		/// \param vector The input vector to calculate the Chi-square value with.
		/// \return T The value that the chi-square algorithm calculated.
		/// \throws Throws a std::logic_error if unable to invert matrix.
		[[nodiscard]] T chiSquare(const Vector<T, sideLength>& vector) const;

		/// \brief Calculates the eigenvalues (in vector form) and corresponding eigenvectors of the covariance matrix.
		/// \param eigenvalues The vector to store the eigenvalues of the covariance matrix.
		/// \param eigenvectors The matrix to store the corresponding eigenvectors of the covariance matrix.
		/// \param tol The accuracy of computing the eigenvalues and eigenvectors.
		void eigen(Vector<T, sideLength>& eigenvalues, Matrix<T, sideLength, sideLength>& eigenvectors, T tol) const;

		/// \brief Calculates the eigenvalues (in vector form) of the covariance matrix.
		/// \note The eigenvalues are not returned in any particular order
		/// \param[in] tol The accuaracy of computing the eigenvalues.
		/// \return Vector containing the eigenvalues of the covariance matrix.
		[[nodiscard]] Vector<T, sideLength> eigenvalues(const T tol) const;

		/// \brief Returns the volume of the N-dimensional ellipsoid represented by the covariance matrix.
		/// \remark The tolerance to calculate the eigenvalues (which represent axis lengths).
		/// \return double The volume of the N-dimensional ellipsoid.
		[[nodiscard]] double hypervolume() const;

		/// \brief Determines whether or not a covariance matrix is positive definite.
		/// \return bool The result of whether or not the covariance matrix is positive definite.
		[[nodiscard]] bool isPositiveDefinite() const;

		/// \brief Transforms the covariance matrix to a new coordinate system.
		/// \remark The algorithm is CovarianceMatrix = matrix * covarianceMatrix * transpose(matrix).
		/// \param matrixIn The new matrix to transform the covariance matrix.
		/// \return CovarianceMatrix The new covariance matrix being calculated from the algorithm.
		[[nodiscard]] CovarianceMatrix<T, sideLength> transform(const Matrix<T, sideLength, sideLength>& matrixIn) const;
	};

	// ----------------------------------------------------------------------------
	template <class T, int sideLength>
	CovarianceMatrix<T, sideLength>::CovarianceMatrix() : Matrix<T, sideLength, sideLength>()
	{
		// Ensure the covariance matrix is initialized properly.
		this->setToIdentity();
	}

	// ---------------------------------------------------------------------------
	template <class T, int sideLength>
	CovarianceMatrix<T, sideLength>::CovarianceMatrix(const Matrix<T, sideLength, sideLength>& objectToCopy)
		: Matrix<T, sideLength, sideLength>(objectToCopy)
	{
		// Do nothing. No further action is required.
	}

	// ---------------------------------------------------------------------------
	template <class T, int sideLength>
	CovarianceMatrix<T, sideLength>& CovarianceMatrix<T, sideLength>::operator=(const Matrix<T, sideLength, sideLength>& objectToCopy)
	{
		// Copy the Matrix into a Covariance Matrix of equivalent dimensions
		for(int i = 0; i < sideLength; ++i)
		{
			for(int j = 0; j < sideLength; ++j)
			{
				this->data.at(static_cast<size_t>(i)).at(static_cast<size_t>(j)) = objectToCopy(i, j);
			}
		}
		return *this;
	}

	// ----------------------------------------------------------------------------
	template <class T, int sideLength>
	T CovarianceMatrix<T, sideLength>::chiSquare(const Vector<T, sideLength>& vector) const
	{
		// Store the covariance matrix in a temp storage object.
		const Matrix<T, sideLength, sideLength> covInverse = this->inverse();

		// Return the scalar result of vector.transpose() * covInverse * vector
		return multiply(transposeVectorMultiplication(covInverse, vector), vector);
	}

	// ----------------------------------------------------------------------------
	template <class T, int sideLength>
	void CovarianceMatrix<T, sideLength>::eigen(Vector<T, sideLength>& eigenvalues, Matrix<T, sideLength, sideLength>& eigenvectors, T tol) const
	{
		// Initialize the eigenvector properly.
		eigenvectors.setToIdentity();

		// Temporary store of covariance matrix so we don't alter the data.
		Matrix<T, sideLength, sideLength> temp = *this;

		// Starting value to ensure large number of iterations occur, which is needed by algorithm.
		T sum = std::numeric_limits<T>::max();

		// Check for convergence
		while(std::fabs(sum) > tol)
		{
			sum = 0.0;
			double tempMax = 0.0;

			// Apply the calculations to each element of the matrix.
			for(int j = 1; j < sideLength; ++j)
			{
				for(int i = 0; i < j; ++i)
				{
					// Check if the current value needs to be reduced.
					double tempValue = std::fabs(temp(i, j));
					if(tempValue > tempMax)
					{
						tempMax = tempValue;
					}
					sum += tempValue;

					if(tempValue < constants::TENTH * tempMax)
					{
						break;
					}

					// Calculate the rotation angle.
					tempValue = constants::HALF * std::atan2(constants::DOUBLE * temp(i, j), temp(i, i) - temp(j, j));
					double sineTheta = std::sin(tempValue);
					double cosineTheta = std::cos(tempValue);

					// Modify the columns in both matrices.
					for(int k = 0; k < sideLength; ++k)
					{
						double random = temp(k, i);
						temp(k, i) = cosineTheta * random + sineTheta * temp(k, j);
						temp(k, j) = -1.0 * sineTheta * random + cosineTheta * temp(k, j);
						random = eigenvectors(k, i);
						eigenvectors(k, i) = cosineTheta * random + sineTheta * eigenvectors(k, j);
						eigenvectors(k, j) = -1.0 * sineTheta * random + cosineTheta * eigenvectors(k, j);
					}

					// Apply the rotation to the diagonal.
					temp(i, i) = cosineTheta * temp(i, i) + sineTheta * temp(j, i);
					temp(j, j) = -1.0 * sineTheta * temp(i, j) + cosineTheta * temp(j, j);
					// Entry at position (i,j) is now 0 because of the rotation applied to the matrix.
					temp(i, j) = 0.0;

					// Make the matrix symmetrical to comply with necessary properties of a covariance matrix.
					for(int k = 0; k < sideLength; ++k)
					{
						temp(i, k) = temp(k, i);
						temp(j, k) = temp(k, j);
					}
				}
			}
		}

		// Get the eigenvalues off the diagonal.
		for(int i = 0; i < sideLength; ++i)
		{
			eigenvalues.at(i) = temp(i, i);
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int sideLength>
	Vector<T, sideLength> CovarianceMatrix<T, sideLength>::eigenvalues(const T tol) const
	{
		// Initialize return vector
		Vector<T, sideLength> vectorOfEigenvalues;

		// If matrix is 1x1, its one eigenvalue is its one entry
		if(sideLength == 1)
		{
			vectorOfEigenvalues.at(0) = this->data[0][0];
		}
		// If matrix is 2x2, its two eigenvalues are the roots of a quadratic, thus easy to compute directly
		else if(sideLength == 2)
		{
			// Store matrix entries as variables for readability
			const T topL = this->data[0][0]; // top-left entry
			const T topR =
				this->data[0][1]; // top-right entry (assume bottom-left is equal, i.e. matrix is symmetric as all covariances matrices are)
			const T botR = this->data[1][1]; // bottom-right entry

			// Calculate eigenvalues with simplified quadratic formula
			const T trace = topL + botR;
			const T altTrace = topL - botR;
			const T sqrtDiscriminant(std::sqrt(altTrace * altTrace + 4 * topR * topR)); // argument of sqrt cannot be negative

			vectorOfEigenvalues.at(0) = constants::HALF * (trace + sqrtDiscriminant);
			vectorOfEigenvalues.at(1) = constants::HALF * (trace - sqrtDiscriminant);
		}
		else // matrix is at least 3x3 and we will use the rotation method to find the eigenvalues
		{
			// Temporary store of covariance matrix so we don't alter the data.
			Matrix<T, sideLength, sideLength> temp = *this;

			// Starting value to ensure large number of iterations occur, which is needed by algorithm.
			T sum = std::numeric_limits<T>::max();

			// Check for convergence
			while(std::fabs(sum) > tol)
			{
				sum = 0.0;
				double tempMax = 0.0;

				// Apply the calculations to each element of the matrix.
				for(int j = 1; j < sideLength; ++j)
				{
					for(int i = 0; i < j; ++i)
					{
						// Check if the current value needs to be reduced.
						T tempValue = std::fabs(temp(i, j));
						if(tempValue > tempMax)
						{
							tempMax = tempValue;
						}
						sum += tempValue;

						if(tempValue < 0.1 * tempMax)
						{
							break;
						}

						// Calculate the rotation angle.
						tempValue = constants::HALF * std::atan2(constants::DOUBLE * temp(i, j), temp(i, i) - temp(j, j));
						double sineTheta = std::sin(tempValue);
						double cosineTheta = std::cos(tempValue);

						// Modify the columns in both matrices.
						for(int k = 0; k < sideLength; ++k)
						{
							double random = temp(k, i);
							temp(k, i) = cosineTheta * random + sineTheta * temp(k, j);
							temp(k, j) = -1.0 * sineTheta * random + cosineTheta * temp(k, j);
						}

						// Apply the rotation to the diagonal.
						temp(i, i) = cosineTheta * temp(i, i) + sineTheta * temp(j, i);
						temp(j, j) = -1.0 * sineTheta * temp(i, j) + cosineTheta * temp(j, j);
						// Entry at position (i,j) is now 0 because of the rotation applied to the matrix.
						temp(i, j) = 0.0;

						// Make the matrix symmetrical to comply with necessary properties of a covariance matrix.
						for(int k = 0; k < sideLength; ++k)
						{
							temp(i, k) = temp(k, i);
							temp(j, k) = temp(k, j);
						}
					}
				}
			}

			// Get the eigenvalues off the diagonal.
			for(int i = 0; i < sideLength; ++i)
			{
				vectorOfEigenvalues.at(i) = temp(i, i);
			}
		}

		return vectorOfEigenvalues;
	}

	// ----------------------------------------------------------
	template <class T, int sideLength>
	double CovarianceMatrix<T, sideLength>::hypervolume() const
	{
		// Computes the volume of an n-dimensional ellipsoid
		// Refer to "Volume of n-dimensional ellipsoid" by A. John Wilson
		// Sciencia Acta Xaveriana, Volume 1, No. 1, pp. 101-106

		static auto pi = constants::PI;

		// The dimensional constant is constant based on the number of dimensions in this matrix
		static double dimensionalConstant =
			(constants::DOUBLE * std::pow(pi, sideLength / constants::DOUBLE)) / (sideLength * std::tgamma(sideLength / constants::DOUBLE));

		// Return the volume, which is equal to the dimensional constant times the square root of the determinant
		return dimensionalConstant * std::sqrt(this->determinant());
	}

	// ----------------------------------------------------------------------------
	template <class T, int sideLength>
	bool CovarianceMatrix<T, sideLength>::isPositiveDefinite() const
	{
		// Declare the variable to see whether the matrix is positive definite or not.
		bool posDefCheck = true;

		// Create blank objects to pass through to the eigen function.
		Vector<double, sideLength> eigenvalues;
		Matrix<double, sideLength, sideLength> eigenvectors;

		// Default tolerance
		static T tol = constants::TOLERANCE;

		// Get the eigenvalues and corresponding eigenvectors of the covariance matrix.
		eigen(eigenvalues, eigenvectors, tol);

		// Ensure that all of the eigenvalues are positive
		for(int i = 0; i < sideLength; ++i)
		{
			// The maximum precision for a double would be 1E-14, thus if everything here is zero,
			// then the value is assumed to be zero, and the matrix is determined not to be positive definite.
			if(eigenvalues.at(i) <= constants::MAX_PRECISION)
			{
				posDefCheck = false;
			}
		}

		// Return if the matrix is positive definite or not.
		return posDefCheck;
	}

	// -----------------------------------------------------------------------------
	template <class T, int sideLength>
	CovarianceMatrix<T, sideLength> CovarianceMatrix<T, sideLength>::transform(const Matrix<T, sideLength, sideLength>& matrixIn) const
	{
		// The algorithm is CovarianceMatrix = matrix_in * CovarianceMatrix * transpose(matrix_in)
		Matrix<T, sideLength, sideLength> transformTemp(multiply(matrixIn, multiply(*this, transpose(matrixIn))));

		// Convert result from a Matrix type to a CovarianceMatrix type
		CovarianceMatrix<T, sideLength> transformReturn;

		for(int i = 0; i < sideLength; ++i)
		{
			for(int j = 0; j < sideLength; ++j)
			{
				transformReturn.at(i, j) = transformTemp.at(i, j);
			}
		}

		return transformReturn;
	}
} // namespace ams::util::math::linearalgebra

#endif // COVARIANCEMATRIX_H
