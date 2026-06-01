/// \file Matrix.h
/// Defines common functions specific to a Matrix

#ifndef MATRIX_H
#define MATRIX_H

// C/C++ includes
#include <array>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

// Project Includes
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::linearalgebra
{
	/// \namespace linearalgebra
	/// \brief A namespace for linearalgebra.

	// Forward Declaration
	template <class T, int N>
	class Vector;

	/// \class Matrix
	/// \brief A class that has common operations and functions for Matrix operations and math.
	template <class T, int rows, int columns>
	class Matrix
	{
	public:
		/// \brief Constructor
		Matrix();

		/// \brief Copy constructor
		/// \param objectToCopy The matrix to populate the new matrix being created.
		Matrix(const Matrix<T, rows, columns>& objectToCopy) = default;

		/// \brief Move constructor
		/// \param objectToCopy The matrix to populate the new matrix being created.
		Matrix(Matrix<T, rows, columns>&& objectToCopy) noexcept = default;

		/// Shared pointer type definition
		using Ptr = std::shared_ptr<Matrix<T, rows, columns>>;

		/// Constant shared pointer type definition
		using Ptrc = std::shared_ptr<const Matrix<T, rows, columns>>;

		/// \brief Destructor
		virtual ~Matrix() = default;

		/// \brief Function that returns the number of elements in the matrix.
		/// \return The size of the matrix.
		[[nodiscard]] int size() const;

		/// \brief Function that returns the number of rows in the matrix.
		/// Note: Needed for multiplication algorithms.
		/// \return The number of rows in the matrix.
		[[nodiscard]] int totalRows() const;

		/// \brief Function that returns the number of columns in the matrix.
		/// Note: Needed for multiplication algorithms.
		/// \return The number of columns in the matrix.
		[[nodiscard]] int totalColumns() const;

		/// \brief Assignment operator.
		/// \param value The value to assign to each element of the matrix.
		/// \return The matrix.
		Matrix<T, rows, columns>& operator=(const T& value);

		/// \brief Assignment operator.
		/// \param objectToCopy The object to assign to the new matrix.
		/// \return The matrix.
		Matrix<T, rows, columns>& operator=(const Matrix<T, rows, columns>& objectToCopy) = default;

		/// \brief Assignment operator.
		/// \param objectToCopy The object to assign to the new matrix.
		/// \return The matrix.
		Matrix<T, rows, columns>& operator=(Matrix<T, rows, columns>&& objectToCopy) noexcept = default;

		/// \brief equals operator.
		/// \param matrixRhs The object to compare with the matrix on the left-hand side.
		/// \return the boolean result of the comparison.
		bool operator==(const Matrix<T, rows, columns>& matrixRhs) const;

		/// \brief scalar multiplication operator.
		/// \param scalar The value to multiply with the matrix.
		void operator*=(const T& scalar);

		/// \brief scalar multiplication operator.
		/// \param scalar The value to multiply with the matrix.
		/// \return The product.
		Matrix<T, rows, columns> operator*(const T& scalar) const;

		/// \brief matrix multiplication operator.
		/// \param matrixRhs The value to multiply with the matrix.
		/// \return the product.
		template <int rhsColumns>
		Matrix<T, rows, rhsColumns> operator*(const Matrix<T, columns, rhsColumns>& matrixRhs) const;

		/// \brief vector multiplication operator
		/// \param vector The value to multiply with the matrix.
		/// \return the product.
		Vector<T, rows> operator*(const Vector<T, columns>& vector) const;

		/// \brief matrix addition operator
		/// \param matrixRhs The value to add to the matrix.
		void operator+=(const Matrix<T, rows, columns>& matrixRhs);

		/// \brief matrix addition operator
		/// \param matrixRhs The value to add to the matrix.
		/// \return The sum of the two matrices
		Matrix<T, rows, columns> operator+(const Matrix<T, rows, columns>& matrixRhs) const;

		/// \brief matrix subtraction operator
		/// \param matrixRhs The value to subtract from the matrix.
		void operator-=(const Matrix<T, rows, columns>& matrixRhs);

		/// \brief matrix subtraction operator
		/// \param matrixRhs The value to subtract from the matrix.
		/// \return The difference between the two matrices
		Matrix<T, rows, columns> operator-(const Matrix<T, rows, columns>& matrixRhs) const;

		/// \brief Access operator to overload () operator.
		/// \param i The row location of the element being accessed.
		/// \param j The column location of the element being accessed.
		/// \return The value of the element at position (i,j)
		/// \throw std::logic_error if i or j is an out of range index
		T& operator()(int i, int j);

		/// \brief Access operator to overload const () operator.
		/// \param i The row location of the element being accessed.
		/// \param j The column location of the element being accessed.
		/// \return The value of the element at position (i,j)
		/// \throw std::logic_error if i or j is an out of range index
		const T& operator()(int i, int j) const;

		/// \brief Access operator to overload at() function.
		/// \param i The row location of the element being accessed.
		/// \param j The column location of the element being accessed.
		/// \return The value of the element at position (i,j)
		/// \throw std::logic_error if i or j is an out of range index
		T& at(int i, int j);

		/// \brief Access operator to overload const at() function.
		/// \param i The row location of the element being accessed.
		/// \param j The column location of the element being accessed.
		/// \return The value of the element at position (i,j)
		/// \throw std::logic_error if i or j is an out of range index
		const T& at(int i, int j) const;

		/// \brief Populates a matrix with all zeros.
		void setToZero();

		/// \brief Sets a square matrix to an identity matrix.
		void setToIdentity();

		/// \brief Builds Direction Cosine Matrix
		void buildDCMHelper(double sin_lat, double cos_lat, double sin_lon, double cos_lon);

		/// \brief Calculates the determinant of the matrix without modification of the underlying data
		/// \return value of the determinant of the matrix
		[[nodiscard]] T determinant() const;

		/// \brief Overwrites the input matrix with the lower-rightmost submatrix of the same size
		/// \param[in] matrixToOverwrite Matrix whose entries will be overwritten with ones from this
		/// \note Dimensions of matrixToOverwrite cannot exceed those of this matrix
		template <int subRows, int subcolumns>
		void extractLowerRightSubmatrix(Matrix<T, subRows, subcolumns>& matrixToOverwrite) const;

		/// \brief Overwrites the input matrix with the upper-leftmost submatrix of the same size
		/// \param[in] matrixToOverwrite Matrix whose entries will be overwritten with ones from this
		/// \note Dimensions of matrixToOverwrite cannot exceed those of this matrix
		template <int subRows, int subCols>
		void extractUpperLeftSubmatrix(Matrix<T, subRows, subCols>& matrixToOverwrite) const;

		/// \brief Overwrites the lower-rightmost submatrix of this matrix with the input matrix
		/// \param[in] matrixToInsert Matrix whose entries will overwrite those of this matrix
		/// \note Dimensions of matrixToInsert cannot exceed those of this matrix
		template <int subRows, int subcolumns>
		void insertLowerRightSubmatrix(const Matrix<T, subRows, subcolumns>& matrixToInsert);

		/// \brief Overwrites the upper-leftmost submatrix of this matrix with the input matrix
		/// \param[in] matrixToInsert Matrix whose entries will overwrite those of this matrix
		/// \note Dimensions of matrixToInsert cannot exceed those of this matrix
		template <int subRows, int subCols>
		void insertUpperLeftSubmatrix(const Matrix<T, subRows, subCols>& matrixToInsert);

		/// \brief Adds the upper-leftmost submatrix of this matrix with the input matrix,
		/// and stores the results in the input matrix
		/// \param[in] matrixToAddTo Matrix whose entries will be summed with those of this matrix,
		/// and where the sums will be stored
		/// \note Dimensions of matrixToAddTo cannot exceed those of this matrix
		template <int subRows, int subCols>
		void sumUpperLeftSubmatrix(Matrix<T, subRows, subCols>& matrixToAddTo) const;

		/// \brief Finds the inverse of a square matrix.
		/// \return inverseMatrix A blank matrix to be populated with the inverse inside this function
		/// \throws Throws a std::logic_error if matrix is non-invertible
		[[nodiscard]] Matrix<T, rows, columns> inverse() const;

		/// \brief Determines whether a matrix is symmetric or not.
		/// \return bool The result of whether or not the matrix is symmetric or not.
		[[nodiscard]] bool isSymmetric() const;

		/// \brief Sets the matrix to be symmetric.
		/// \remark Sets the lower diagonal from the upper diagonal.
		void setToSymmetric();

		/// \brief Calculates the trace of the matrix.
		/// \return The trace of the matrix.
		[[nodiscard]] T trace() const;

	protected:
		std::array<std::array<T, columns>, rows> data;
	};

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns>::Matrix() : data()
	{
		// Do nothing. No further action is required.
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	int Matrix<T, rows, columns>::size() const
	{
		return rows * columns;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	int Matrix<T, rows, columns>::totalRows() const
	{
		return rows;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	int Matrix<T, rows, columns>::totalColumns() const
	{
		return columns;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns>& Matrix<T, rows, columns>::operator=(const T& value)
	{
		// Assign the parameter "value" to each element in the matrix.
		std::array<T, columns> col = {value};
		col.fill(value);
		data.fill(col);

		// Return the copied matrix.
		return *this;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::operator+=(const Matrix<T, rows, columns>& matrixRhs)
	{
		*this = add(*this, matrixRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns> Matrix<T, rows, columns>::operator+(const Matrix<T, rows, columns>& matrixRhs) const
	{
		Matrix<T, rows, columns> result = *this;
		result += matrixRhs;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::operator-=(const Matrix<T, rows, columns>& matrixRhs)
	{
		*this = subtract(*this, matrixRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns> Matrix<T, rows, columns>::operator-(const Matrix<T, rows, columns>& matrixRhs) const
	{
		Matrix<T, rows, columns> result = *this;
		result -= matrixRhs;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	bool Matrix<T, rows, columns>::operator==(const Matrix<T, rows, columns>& matrixRhs) const
	{
		bool result = true;

		for(int i = 0; i < rows; ++i)
		{
			for(int j = 0; j < columns; ++j)
			{
				result = result && (this->at(i, j) == matrixRhs(i, j));
				if(result == false)
				{
					break;
				}
			}
		}

		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::operator*=(const T& scalar)
	{
		// multiply the matrix by a scalar
		*this = multiply(scalar, *this);
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns> Matrix<T, rows, columns>::operator*(const T& scalar) const
	{
		// multiply the matrix by a scalar
		Matrix<T, rows, columns> result = *this;
		result *= scalar;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int rhsColumns>
	Matrix<T, rows, rhsColumns> Matrix<T, rows, columns>::operator*(const Matrix<T, columns, rhsColumns>& matrixRhs) const
	{
		// multiply an MxN matrix by an NxP matrix to return an MxP matrix
		return multiply(*this, matrixRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Vector<T, rows> Matrix<T, rows, columns>::operator*(const Vector<T, columns>& vector) const
	{
		return multiply(*this, vector);
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	T& Matrix<T, rows, columns>::operator()(int i, int j)
	{
		try
		{
			return data.at(static_cast<size_t>(i)).at(static_cast<size_t>(j));
		}
		catch(...)
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	const T& Matrix<T, rows, columns>::operator()(int i, int j) const
	{
		try
		{
			return data.at(static_cast<size_t>(i)).at(static_cast<size_t>(j));
		}
		catch(...)
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	T& Matrix<T, rows, columns>::at(int i, int j)
	{
		try
		{
			return data.at(static_cast<size_t>(i)).at(static_cast<size_t>(j));
		}
		catch(...)
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	const T& Matrix<T, rows, columns>::at(int i, int j) const
	{
		try
		{
			return data.at(static_cast<size_t>(i)).at(static_cast<size_t>(j));
		}
		catch(...)
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ---------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::setToZero()
	{
		// Set every entry in the matrix to zero.
		std::array<T, columns> col = {0};
		col.fill(0);
		data.fill(col);
	}

	// ---------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::buildDCMHelper(double sin_lat, double cos_lat, double sin_lon, double cos_lon)
	{
		try
		{
			data.at(0).at(0) = -1.0 * sin_lon;
			data.at(0).at(1) = -1.0 * cos_lon * sin_lat;
			data.at(0).at(2) = cos_lon * cos_lat;
			data.at(1).at(0) = cos_lon;
			data.at(1).at(1) = -1.0 * sin_lon * sin_lat;
			data.at(1).at(2) = sin_lon * cos_lat;
			data.at(2).at(0) = 0.0;
			data.at(2).at(1) = cos_lat;
			data.at(2).at(2) = sin_lat;
		}

		catch(...)
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ---------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::setToIdentity()
	{
		// Check at compile time that we have a square matrix
		static_assert(rows == columns, "A square matrix is required to call setToIdentity.");

		// Set everything to zero
		setToZero();

		// Iterate through rows
		for(size_t i = 0; i < rows; ++i)
		{
			// Set the diagonal to 1.
			data.at(i).at(i) = 1.0;
		}
	}

	// ---------------------------------------------------------------------------
	template <class T, int rows, int columns>
	Matrix<T, rows, columns> Matrix<T, rows, columns>::inverse() const
	{
		// Check at compile time that we have a square matrix
		static_assert(rows == columns, "A square matrix is required to compute the inverse.");

		// Create the matrix that will contain the inverse.
		Matrix<T, rows, columns> inverseMatrix;
		inverseMatrix.setToIdentity();

		// Create a temp matrix that will represent data so that we do not alter data.
		Matrix<T, rows, columns> temp = *this;

		// Perform the necessary operations to make data "upper triangular" without altering it.
		for(int i = 0; i < columns; ++i)
		{
			for(int j = i + 1; j < rows; ++j)
			{
				// If temp(i,i), the i-th pivot, is nonzero then matrix is not invertible
				if(temp.at(i, i) == 0.0)
				{
					throw std::logic_error(constants::MATRIX_NOT_INVERTIBLE_MSG.data());
				}

				// Else we can get the value to eliminate the position below the diagonal.
				T eliminationValue = (-1.0) * (temp.at(j, i) / temp.at(i, i));

				// Eliminate the value below the diagonal. Perform this as a row operation, so every element gets multiplied by this factor and
				// added from the diagonal row.
				for(int k = 0; k < columns; ++k)
				{
					inverseMatrix.at(j, k) += eliminationValue * inverseMatrix.at(i, k);
					temp.at(j, k) += eliminationValue * temp.at(i, k);
				}
			}
		}

		// Perform the necessary operations to make data "diagonal" without altering it.
		for(int i = columns - 1; i >= 0; --i)
		{
			for(int j = i - 1; j >= 0; --j)
			{
				// If temp(i,i), the i-th pivot, is nonzero then matrix is not invertible
				if(temp.at(i, i) == 0.0)
				{
					throw std::logic_error(constants::MATRIX_NOT_INVERTIBLE_MSG.data());
				}

				// Else we can get the value to eliminate the position below the diagonal.
				T eliminationValue = (-1.0) * (temp.at(j, i) / temp.at(i, i));

				// Eliminate the value above the diagonal. Perform this as a row operation, so every element gets multiplied by this factor and
				// added from the diagonal row.
				for(int k = 0; k < columns; ++k)
				{
					inverseMatrix.at(j, k) += eliminationValue * inverseMatrix.at(i, k);
					temp.at(j, k) += eliminationValue * temp.at(i, k);
				}
			}
		}

		// Divide each diagonal entry to get 1 to make data the "identity matrix" without altering it.
		for(int i = 0; i < rows; ++i)
		{
			// Get the value to divide the row by.
			T rowDivisor = temp.at(i, i);

			// Perform this operation on each element in the row.
			for(int j = 0; j < columns; ++j)
			{
				inverseMatrix.at(i, j) = inverseMatrix.at(i, j) / rowDivisor;
				temp.at(i, j) = temp.at(i, j) / rowDivisor;
			}
		}

		// Return the inverse.
		return inverseMatrix;
	}

	// -----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	bool Matrix<T, rows, columns>::isSymmetric() const
	{
		// If the matrix is not square, then it cannot be symmetric
		if(rows != columns)
		{
			return false;
		}

		// Loop through the upper diagonal of the matrix.
		for(int i = 0; i < rows; ++i)
		{
			for(int j = i + 1; j < columns; ++j)
			{
				// Check that position (i,j) = (j,i).
				if(!math::isNear(this->at(i, j), this->at(j, i), constants::TOLERANCE))
				{
					// If the data is not symmetric return false.
					return false;
				}
			}
		}
		// We have found no non-symmetric data in the covariance matrix so we return true.
		return true;
	}

	// -----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	void Matrix<T, rows, columns>::setToSymmetric()
	{
		// Ensure at compile time that the matrix may be made symmetric
		static_assert(rows == columns, "A non-square matrix cannot be made symmetric");

		if(!this->isSymmetric())
		{
			// Loop through the upper diagonal of the matrix.
			for(size_t i = 0; i < rows; ++i)
			{
				for(size_t j = i + 1; j < columns; ++j)
				{
					this->data.at(j).at(i) = this->data.at(i).at(j);
				}
			}
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	T Matrix<T, rows, columns>::trace() const
	{
		// Check at compile time that we have a square matrix
		static_assert(rows == columns, "A square matrix is required to call trace().");

		// Add up the elements along the diagonal.
		T result = 0.0;
		for(int i = 0; i < rows; ++i)
		{
			result += data.at(i).at(i);
		}

		// Return the trace of the matrix.
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	T Matrix<T, rows, columns>::determinant() const
	{
		// Check at compile time that we have a square matrix
		static_assert(rows == columns, "A square matrix is required to call determinant.");

		T result = 0;

		// Create a copy of the matrix
		Matrix<T, rows, columns> tempMat(*this);
		int permutations = 0;

		// LUP decomposition
		try
		{
			permutations = lowerUpperDecomposition(tempMat, constants::TOLERANCE); // arbitrary tolerance value
		}
		catch(std::logic_error&)
		{
			return 0; // matrix is singular, determinant is zero
		}

		// Calculate the determinant
		result = tempMat(0, 0);
		for(int i = 1; i < rows; ++i)
		{
			result *= tempMat(i, i);
		}

		// Determine the correct sign
		if(permutations % 2 == 0)
		{
			return result;
		}
		else
		{
			return -result;
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int subRows, int subcolumns>
	void Matrix<T, rows, columns>::extractLowerRightSubmatrix(Matrix<T, subRows, subcolumns>& matrixToOverwrite) const
	{
		// Check at compile time that the passed in matrix is not larger than the given matrix
		static_assert(subRows <= rows && subcolumns <= columns, "Input matrix cannot be larger than this matrix.");

		// Store the differences in matrix dimensions
		const auto rowDiff(rows - subRows);
		const auto colDiff(columns - subcolumns);

		// Perform the extraction
		for(int i = 0; i < subRows; ++i)
		{
			for(int j = 0; j < subcolumns; ++j)
			{
				matrixToOverwrite.at(i, j) = at(rowDiff + i, colDiff + j);
			}
		}
	}
	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int subRows, int subCols>
	void Matrix<T, rows, columns>::extractUpperLeftSubmatrix(Matrix<T, subRows, subCols>& matrixToOverwrite) const
	{
		// Check at compile time that the passed in matrix is not larger than the given matrix
		static_assert(subRows <= rows && subCols <= columns, "Input matrix cannot be larger than this matrix.");

		// Perform the extraction
		for(int i = 0; i < subRows; ++i)
		{
			for(int j = 0; j < subCols; ++j)
			{
				matrixToOverwrite.at(i, j) = at(i, j);
			}
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int subRows, int subcolumns>
	void Matrix<T, rows, columns>::insertLowerRightSubmatrix(const Matrix<T, subRows, subcolumns>& matrixToInsert)
	{
		// Check at compile time that the passed in matrix is not larger than the given matrix
		static_assert(subRows <= rows && subcolumns <= columns, "Input matrix cannot be larger than this matrix.");

		// Store the differences in matrix dimensions
		const auto rowDiff(rows - subRows);
		const auto colDiff(columns - subcolumns);

		// Perform the insertion
		for(int i = 0; i < subRows; ++i)
		{
			for(int j = 0; j < subcolumns; ++j)
			{
				at(rowDiff + i, colDiff + j) = matrixToInsert.at(i, j);
			}
		}
	}
	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int subRows, int subCols>
	void Matrix<T, rows, columns>::insertUpperLeftSubmatrix(const Matrix<T, subRows, subCols>& matrixToInsert)
	{
		// Check at compile time that the passed in matrix is not larger than the given matrix
		static_assert(subRows <= rows && subCols <= columns, "Input matrix cannot be larger than this matrix.");

		// Perform the insertion
		for(int i = 0; i < subRows; ++i)
		{
			for(int j = 0; j < subCols; ++j)
			{
				at(i, j) = matrixToInsert.at(i, j);
			}
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int rows, int columns>
	template <int subRows, int subCols>
	void Matrix<T, rows, columns>::sumUpperLeftSubmatrix(Matrix<T, subRows, subCols>& matrixToAddTo) const
	{
		// Check at compile time that the passed in matrix is not larger than the given matrix
		static_assert(subRows <= rows && subCols <= columns, "Input matrix cannot be larger than this matrix.");

		// Perform the addition
		for(int i = 0; i < subRows; ++i)
		{
			for(int j = 0; j < subCols; ++j)
			{
				matrixToAddTo.at(i, j) += at(i, j);
			}
		}
	}
} // namespace ams::util::math::linearalgebra

#endif // MATRIX_H
