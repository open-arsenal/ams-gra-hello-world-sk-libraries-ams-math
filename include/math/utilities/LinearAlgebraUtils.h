/// \file LinearAlgebraUtils.cpp
/// \brief Contains functions that manipulate matrices and vectors

#ifndef LINEAR_ALGEBRA_UTILS_H
#define LINEAR_ALGEBRA_UTILS_H

// Project Includes
#include <math/linearalgebra/Matrix.h>
#include <math/linearalgebra/Vector.h>
#include <cmath>
#include <memory>
#include <vector>
#include <stdexcept>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::linearalgebra
{
	// Forward Declarations
	template <class T, int N>
	class Vector;

	template <class T, int rows, int columns>
	class Matrix;

	template <class T, int sideLength>
	class CovarianceMatrix;
	/// \brief Checks two matrices for approximate equality using isNear on each entry
	/// \param[in] matrix1 One of the matrices to be compared
	/// \param[in] matrix2 The other matrix to be compared
	/// \param[in] tol Optional parameter specifying acceptable distance.  Defaults to epsilon() of double
	/// \return bool indicating whether matrix1 is approximately equal to matrix2
	template <class T, int rows, int cols>
	static bool isNear(const Matrix<T, rows, cols>& matrix1, const Matrix<T, rows, cols>& matrix2,
					   double tol = std::numeric_limits<double>::epsilon())
	{
		bool result(true);

		// Return false if isNear returns false for any corresponding pair of entries
		for(int i = 0; i < rows && result; ++i)
		{
			for(int j = 0; j < cols; ++j)
			{
				if(!math::isNear(matrix1.at(i, j), matrix2.at(i, j), tol))
				{
					result = false;
					break;
				}
			}
		}

		return result;
	}

	/// \brief Checks two vectors for approximate equality using isNear on each entry
	/// \param[in] vector1 One of the vectors to be compared
	/// \param[in] vector2 2 The other vector to be compared
	/// \param[in] tol Optional parameter specifying acceptable distance.  Defaults to epsilon() of double
	/// \tparam T -> The data type held by both vectors being compared
	/// \tparam length1 -> The length of vector1
	/// \tparam length2 -> The length of vector2
	/// \return bool indicating whether vector1 is approximately equal to vector2
	template <class T, int length1, int length2>
	static bool isNear(const Vector<T, length1>& vector1, const Vector<T, length2>& vector2, double tol = std::numeric_limits<double>::epsilon())
	{
		bool result(true);

		// Return false if the vectors are of different length
		if(length1 != length2)
		{
			result = false;
		}

		// Return false if isNear returns false for any corresponding pair of entries
		for(int i = 0; i < length1 && result; ++i)
		{
			if(!math::isNear(vector1.at(i), vector2.at(i), tol))
			{
				result = false;
				break;
			}
		}

		return result;
	}

	/// \brief Checks whether a matrix can be viewed as a rotation
	/// \param[in] matrix The matrix to be checked
	/// \param[in] tol Optional parameter specifying tolerance for determinant and transpose checks.  Defaults to epsilon() of double
	/// \return bool indicating whether matrix can be viewed as a rotation
	template <class T, int rows, int cols>
	bool isValidAsRotation(const Matrix<T, rows, cols>& matrix, double tol = std::numeric_limits<double>::epsilon())
	{
		// For a matrix to be valid as a rotation, it must be
		// (1) square (N x N for a rotation of N-dimensional Euclidean space),
		// (2) special, i.e. determinant equal to 1, and
		// (3) orthogonal, i.e. invertible with inverse equal to its transpose.

		bool result(true);

		// Check conditions (1) and (2)
		if(rows != cols || !math::isNear(matrix.determinant(), 1.0, tol))
		{
			result = false;
		}
		else
		{
			// Check condition (3) by comparing matrix * transpose with the identity
			Matrix<T, rows, rows> identity;
			identity.setToIdentity();
			result = isNear(multiply(matrix, transpose(matrix)), identity, tol);
		}

		return result;
	}

	/// \brief Computes transpose of matrix.
	/// \param[in] matrix The matrix to be transposed
	/// \return The transpose of the matrix.
	template <class T, int inputRows, int inputCols>
	inline static Matrix<T, inputCols, inputRows> transpose(const Matrix<T, inputRows, inputCols>& matrix)
	{
		// Return the transpose of the matrix
		Matrix<T, inputCols, inputRows> result;
		for(int i = 0; i < inputRows; ++i)
		{
			for(int j = 0; j < inputCols; ++j)
			{
				result.at(j, i) = matrix(i, j);
			}
		}

		return result;
	}

	/// \brief Computes transpose of vector.
	/// \param[in] vector The vector to be transposed
	/// \return Vector The transpose of the vector.
	template <class T, int inputRows>
	inline static Matrix<T, 1, inputRows> transpose(const Vector<T, inputRows>& vector)
	{
		// Return the transpose of the vector
		Matrix<T, 1, inputRows> result;
		for(int i = 0; i < inputRows; ++i)
		{
			result.at(0, i) = vector.at(i);
		}

		return result;
	}

	/// \brief Adds two vectors together.
	/// \param[in] vector1 The vector to add to vector2
	/// \param[in] vector2 The vector to add to vector1
	/// \return Vector representing vector1 + vector2
	/// \remark The size of the vectors are ensured to be the same
	template <class T, int rows>
	inline static Vector<T, rows> add(const Vector<T, rows>& vector1, const Vector<T, rows>& vector2)
	{
		// Declare the matrix that will be used to obtain the addition result.
		Vector<T, rows> result;

		for(int i = 0; i < rows; ++i)
		{
			result[i] = vector1[i] + vector2[i];
		}

		return result;
	}

	/// \brief Adds two matrices together.
	/// \param[in] matrix1 The matrix to add to matrix2.
	/// \param[in] matrix2 The matrix to add to matrix1
	/// \return Matrix representing matrix1 + matrix2
	/// \remark the dimensions of matrix1 and matrix2 are ensured to be equal
	template <class T, int rows, int columns>
	inline static Matrix<T, rows, columns> add(const Matrix<T, rows, columns>& matrix1, const Matrix<T, rows, columns>& matrix2)
	{
		// Declare the matrix that will be used to obtain the addition result.
		Matrix<T, rows, columns> result;

		// Add both matrices together, element by element.
		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < columns; ++j)
			{
				result(i, j) = matrix1(i, j) + matrix2(i, j);
			}
		}

		return result;
	}

	/// \brief Subtracts two vectors together.
	/// \param[in] vector1 The vector to be subtracted from
	/// \param[in] vector2 The vector to subtract from vector1
	/// \return Vector representing vector1 - vector2
	/// \remark the dimensions of vector1 and vector2 are ensured to be equal
	template <class T, int rows>
	inline static Vector<T, rows> subtract(const Vector<T, rows>& vector1, const Vector<T, rows>& vector2)
	{
		// Declare the matrix that will be used to obtain the addition result.
		Vector<T, rows> result;

		for(int i = 0; i < rows; ++i)
		{
			result[i] = vector1[i] - vector2[i];
		}

		return result;
	}

	/// \brief Subtracts two matrices from each together.
	/// \param[in] matrix1 The matrix to be subtracted from
	/// \param[in] matrix2 The matrix to subtract from matrix1
	/// \return Matrix representing matrix1 - matrix2
	/// \remark The dimensions of matrix1 and matrix2 are ensured to be equal
	template <class T, int rows, int columns>
	inline static Matrix<T, rows, columns> subtract(const Matrix<T, rows, columns>& matrix1, const Matrix<T, rows, columns>& matrix2)
	{
		// Declare the matrix that will be used to obtain the addition result.
		Matrix<T, rows, columns> result;

		// Subtract the matrices from each other, element by element.
		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < columns; ++j)
			{
				result(i, j) = matrix1(i, j) - matrix2(i, j);
			}
		}

		return result;
	}

	/// \brief Multiplies a matrix by a scalar, element-wise.
	/// \param[in] value The value to multiply to each element in the matrix.
	/// \param[in] matrix The matrix to be multiplied against
	/// \return Matrix representing the input matrix times the value
	template <class T, int rows, int columns>
	Matrix<T, rows, columns> multiply(const T& value, const Matrix<T, rows, columns>& matrix)
	{
		Matrix<T, rows, columns> returnMatrix;

		// Multiply each element in the matrix by the parameter "value" provided.
		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < columns; ++j)
			{
				returnMatrix(i, j) = matrix(i, j) * value;
			}
		}

		return returnMatrix;
	}

	/// \brief Multiplies a vector by a scalar, element-wise.
	/// \param[in] value The scalar to multiply each element of the vector by.
	/// \param[in] vector The vector to be multiplied against
	/// \return Vector that has been multiplied
	template <class T, int N>
	Vector<T, N> multiply(const T& value, const Vector<T, N>& vector)
	{
		Vector<T, N> returnVector;

		for(int i = 0; i < N; ++i)
		{
			returnVector.at(i) = vector.at(i) * value;
		}

		return returnVector;
	}

	/// \brief Multiplies a vector by a matrix of 1 x N.
	/// \param[in] vector The vector to multiply
	/// \param[in] matrix The matrix to multiply.
	/// \return The resultant matrix of vector * matrix
	template <class T, int rows, int columns>
	inline static Matrix<T, rows, columns> multiply(const Vector<T, rows>& vector, const Matrix<T, 1, columns>& matrix)
	{
		// Create the matrix we will populate and initialize it to zero.
		Matrix<T, rows, columns> resultMatrix;
		resultMatrix.setToZero();

		// Index through the resulting matrix rows.
		for(int i = 0; i < rows; ++i)
		{
			// Index through the resulting matrix columns.
			for(int j = 0; j < columns; ++j)
			{
				resultMatrix.at(i, j) = (vector.at(i) * matrix.at(0, j));
			}
		}

		return resultMatrix;
	}

	/// \brief Multiplies a matrix by a vector.
	/// \param[in] matrix The matrix to multiply
	/// \param[in] vector The vector to multiply.
	/// \return The resultant vector of matrix * vector
	template <class T, int rows, int columns>
	inline static Vector<T, rows> multiply(const Matrix<T, rows, columns>& matrix, const Vector<T, columns>& vector)
	{
		// Multiply this matrix by a vector and return the resultant vector
		Vector<T, rows> resultVector;
		// Initialize the result vector to zero
		resultVector = 0;

		// Loop and calculate
		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < columns; ++j)
			{
				resultVector.at(i) += (vector.at(j) * matrix.at(i, j));
			}
		}

		return resultVector;
	}

	/// \brief Function to perform dot product (multiplication of two vectors).
	/// \param vector1 The vector to perform the dot product operation on with the current vector.
	/// \param vector2 The vector to perform the dot product operation on with the current vector.
	/// \return T The scalar that results from the dot product operation.
	/// \remark the vector sizes are ensured to be equal
	template <class T, int N>
	T multiply(const Vector<T, N>& vector1, const Vector<T, N>& vector2)
	{
		double result(0.0);

		// Multiply each element from both vectors together and add it to the result.
		for(int i = 0; i < N; ++i)
		{
			result += vector1.at(i) * vector2.at(i);
		}

		// Return the result.
		return result;
	}

	/// \brief Multiplies two matrices together.
	/// \param[in] matrix1 The left side of the multiplication operator
	/// \param[in] matrix2 The right side of the multiplication operator
	/// \return The resulting matrix of matrix1 * matrix2
	template <class T, int rows, int columns, int dimensionCheck>
	inline static Matrix<T, rows, columns> multiply(const Matrix<T, rows, dimensionCheck>& matrix1, const Matrix<T, dimensionCheck, columns>& matrix2)
	{
		// Create the matrix we will populate and initialize it to zero.
		Matrix<T, rows, columns> result;
		result.setToZero();

		// Index through the resulting matrix rows.
		for(int i = 0; i < rows; ++i)
		{
			// Index through the resulting matrix columns.
			for(int j = 0; j < columns; ++j)
			{
				// Multiply the right row and column together element-wise to populate the (row, column) element of the new matrix.
				for(int k = 0; k < dimensionCheck; ++k)
				{
					result.at(i, j) += (matrix2.at(k, j) * matrix1.at(i, k));
				}
			}
		}

		// Return the resulting matrix.
		return result;
	}

	template <class T, int N, int total_cols>
	Vector<T, total_cols> transposeMatrixMultiplication(const Vector<T, N>& vector, const Matrix<T, N, total_cols>& matrix)
	{
		// Declare the matrix that will be used to obtain the multiplication result.
		Vector<T, total_cols> result;

		// Multiply the vector by the corresponding column of the matrix.
		for(int i = 0; i < total_cols; ++i)
		{
			T sum = 0.0;
			for(int j = 0; j < N; ++j)
			{
				sum += matrix.at(j, i) * vector[j];
			}
			result.at(i) = sum;
		}

		// Return the result.
		return result;
	}

	/// \brief Treats two vectors u,v as matrices with a single column and does the matrix
	/// multiplication u * v.transpose().
	/// \param[in] vector Vector to be multiplied
	/// \param[in] vectorToTranspose Vector to be transposed and left-multiplied by the first vector
	/// \result Matrix representing the matrix product u * v.transpose()
	template <class T, int N, int columns>
	inline static Matrix<T, N, columns> transposeVectorMultiplication(const Vector<T, N>& vector, const Vector<T, columns>& vectorToTranspose)
	{
		return multiply(vector, transpose(vectorToTranspose));
	}

	/// \brief Multiplies a transposed vector by a Matrix.
	/// \param[in] matrix An rows x columns matrix
	/// \param[in] vectorToTranspose An rows vector
	/// \return A 1 x columns vector from matrix * transposedVector
	template <class T, int rows, int columns>
	inline static Vector<T, columns> transposeVectorMultiplication(const Matrix<T, rows, columns>& matrix,
																   const Vector<T, columns>& vectorToTranspose)
	{
		// Declare the matrix that will be used to obtain the multiplication result.
		Vector<T, columns> result;

		// Multiply the vector by the corresponding column of the matrix.
		for(int i = 0; i < columns; ++i)
		{
			T sum = 0.0;
			for(int j = 0; j < rows; ++j)
			{
				sum += matrix.at(j, i) * vectorToTranspose.at(j);
			}
			result.at(i) = sum;
		}

		// Return the result.
		return result;
	}

	/// \brief Calculates the LU Decomposition of a matrix using the lower-upper decomposition with
	/// complete pivoting algorithm
	/// \param[in] tolerance Value to use when checking whether the given matrix is degenerate. Should be
	/// positive and near zero.
	/// \return the number of permutations( row swaps ) needed to decompose the matrix
	/// \throw Will throw std::logic_error if matrix is degenerate
	template <class T, int rows, int columns>
	int lowerUpperDecomposition(Matrix<T, rows, columns>& matrix, const T tolerance)
	{
		static_assert(rows == columns, "LU decomposition requires a square matrix");

		std::vector<int> Permutations; // used to keep track of permutations and the number of pivots made
		int i = 0;
		// initialize permutation vector
		for(i = 0; i <= rows; ++i)
		{
			Permutations.push_back(i);
		}
		// for each column:
		for(i = 0; i < columns; ++i)
		{
			T maxValue = 0;
			int maxRow = 0;
			//  find the largest value and its position in the column
			for(int k = i; k < rows; ++k)
			{
				T tempVal = std::abs(matrix(k, i));
				if(tempVal > maxValue)
				{
					maxValue = tempVal;
					maxRow = k;
				}
			}
			//  check that the largest value is not close to zero
			if(maxValue < tolerance)
			{
				throw std::logic_error(constants::DEGENERATE_MATRIX_MSG.data());
			}
			//  if the largest value is not on the diagonal, swap the row and the pivot position and increment the pivot count
			if(maxRow != i)
			{
				std::swap(Permutations[static_cast<size_t>(i)], Permutations[static_cast<size_t>(maxRow)]);
				for(int permutSwap = 0; permutSwap < rows; ++permutSwap)
				{
					std::swap(matrix(i, permutSwap), matrix(maxRow, permutSwap));
				}
				Permutations[rows]++; // increment the number of permutations done
			}
			//  divide each value in the column under the largest value by that value
			for(int j = i + 1; j < rows; ++j)

			{
				matrix(j, i) /= matrix(i, i);
				//  for each row under the pivot, subtract the product of its position in the i-th row and column
				for(int k = i + 1; k < rows; ++k)
				{
					matrix(j, k) -= matrix(j, i) * matrix(i, k);
				}
			}
		}
		return Permutations[rows] - rows;
	}

	/// \brief Takes in a SYMMETRIC matrix X, and returns a matrix
	/// containing its LDU decomposition. That is, it outputs the matrix Y such that
	/// L * D * U = X
	/// where L is the below-diagonal part of Y, with 1's on the diagonal,
	/// D is the diagonal part of Y, and
	/// U is the above-diagonal part of Y, with 1's on the diagonal.
	/// Note that since X is symmetric, IN THIS CASE WE HAVE U = L^T.
	/// \param[in] matrix The matrix to be decomposed
	/// \result The matrix Y as described above
	/// \throws May throw a std::logic_error if the diagonal holds a zero
	template <class T, int rows, int columns>
	inline static Matrix<T, rows, columns> LDUDecomposition(const Matrix<T, rows, columns>& matrix)
	{
		// Ensure the matrix is square
		static_assert(rows == columns, "LDU Decomposition can only be performed on a square matrix");

		// Ensure the matrix is symmetric
		if(!matrix.isSymmetric())
		{
			throw std::logic_error(constants::MATRIX_NOT_SYMMETRIC_MSG.data());
		}

		// Ensure the diagonal entires of the matrix are non-zero, as we will need to divide by them
		for(auto i = 0; i < rows; ++i)
		{
			if(matrix.at(i, i) == 0.0)
			{
				throw std::logic_error(constants::ZERO_VALUES_IN_MATRIX_MSG.data());
			}
		}

		// Create placeholder matrix for result
		Matrix<T, rows, columns> result;
		result.setToZero();

		// Create a copy of this matrix
		auto temp = matrix;

		// Perform LDU decomposition
		for(int i = 0; i < rows; ++i)
		{
			// Perform L and U parts of LDU
			for(int j = 0; j < i; ++j)
			{
				result.at(i, j) = temp.at(i, j) / temp.at(j, j); // Lower triangular entry
				result.at(j, i) = result.at(i, j);				 // Matching upper triangular entry

				for(int k = 0; k < rows; ++k)
				{
					temp.at(i, k) -= result.at(i, j) * temp.at(j, k); // Row reduce temp to reveal pivot
				}
			}

			// Perform D part of LDU
			result.at(i, i) = temp.at(i, i); // Diagonal entry
		}

		return result;
	}

	/// \brief Takes in an INVERTIBLE, SYMMETRIC, POSITIVE SEMIDEFINITE matrix X,
	/// and returns its Cholesky matrix. That is, it outputs the lower-triangular
	/// matrix C such that C * C^T = X. Note that C is precisely L * sqrt(D) from
	/// the LDU decomposition.
	/// \param[in] matrix The matrix to be decomposed
	/// \return The matrix C as described above
	/// \throws May throw a std::logic_error if the matrix is not positive definite
	template <class T, int rows, int columns>
	inline static Matrix<T, rows, columns> choleskyDecomposition(const Matrix<T, rows, columns>& matrix)
	{
		// Ensure given matrix is square
		static_assert(rows == columns, "Cholesky Decomposition can only be performed on a square matrix");

		// Perform LDU decomposition
		Matrix<T, rows, columns> ldu(LDUDecomposition(matrix));

		// Extract L from LDU
		Matrix<T, rows, columns> lowerTri;
		lowerTri.setToIdentity();
		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < i; j++)
			{
				lowerTri.at(i, j) = ldu.at(i, j);
			}
		}

		// Extract sqrt(D) from LDU
		Matrix<T, rows, columns> sqrtDiag;
		sqrtDiag.setToZero();
		for(int i = 0; i < rows; ++i)
		{
			if(ldu.at(i, i) < 0.0)
			{
				throw std::logic_error(constants::NON_POSITIVE_SEMIDEFINITE_MSG.data());
			}
			else
			{
				sqrtDiag.at(i, i) = std::sqrt(ldu.at(i, i));
			}
		}

		// C = L * sqrt(D)
		return multiply(lowerTri, sqrtDiag);
	}

	/// \brief Determines whether any of the correlation coefficients exceed the input threshold in absolute value
	/// \param[in] threshold The value to compare the correlation coefficients against
	/// \return Boolean indicating whether at least correlation coefficient exceeded threshold
	/// \throw Throws a std::logic_error if division by zero is caught
	template <class T, int sideLength>
	bool correlationExceedsThreshold(CovarianceMatrix<T, sideLength>& covMatrix, T threshold)
	{
		bool thresholdExceeded(false);

		// Get constant for checking division by zero
		const double tinyValue(constants::NEAR_ZERO);

		// Ensure threshold is nonegative for comparison
		threshold = std::abs(threshold);

		// Create placeholder for the denominator in the expression of the correlation coefficient
		T denominator(0.0);

		// For a positive definite matrix, no correlation coefficient can exceed 1 in absolute value
		// For the purposes of this function we assume the matrix is symmetric and positive definite
		if(threshold < 1.0)
		{
			for(int i = 0; i < sideLength && !thresholdExceeded; ++i)
			{
				for(int j = i + 1; j < sideLength && !thresholdExceeded; ++j)
				{
					// Check that we're not about to divide by zero
					denominator = std::sqrt(covMatrix(i, i) * covMatrix(j, j));

					if(std::abs(denominator) > tinyValue)
					{
						// For each entry above the main diagonal, compute the absolute value of its correlation coefficient
						// and compare it with the threshold
						if(std::abs(covMatrix(i, j) / denominator) > threshold)
						{
							thresholdExceeded = true;
						}
					}
					else
					{
						throw(std::logic_error("Division by zero"));
					}
				}
			}
		}
		// else threshold cannot be exceeded

		return thresholdExceeded;
	}
} // namespace ams::util::math::linearalgebra

#endif // LINEAR_ALGEBRA_UTILS_H
