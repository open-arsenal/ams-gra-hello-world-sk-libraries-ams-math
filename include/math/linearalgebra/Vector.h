/// \file Vector.h
/// Defines common functions specific to a Vector

#ifndef VECTOR_H
#define VECTOR_H

// C/C++ includes
#include <algorithm>
#include <stdexcept>
#include <vector>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <numeric>

namespace ams::util::math::linearalgebra
{
	template <typename T, int ROWS, int COLUMNS>
	class Matrix;
}

// Project Includes
#include <math/utilities/Constants.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::linearalgebra
{
	/// \namespace linearalgebra
	/// \brief A namespace for linearalgebra.

	/// \class Vector
	/// \brief A vector to use with Matrix operations and Linear Algebra operation
	///		   This is different than the std::vector
	/// Note: A vector is defined to be (n x 1) column vector
	template <class T, int N>
	class Vector
	{
	public:
		/// Constructor
		Vector();

		/// Constructor.
		explicit Vector(const T& value);

		/// Constructor for 3 values.
		Vector(const T& value0, const T& value1, const T& value2);

		/// Constructor for 6 values.
		Vector(const T& value0, const T& value1, const T& value2, const T& value3, const T& value4, const T& value5);

		/// Copy constructor
		Vector(const Vector<T, N>& objectToCopy) = default;

		/// Move constructor
		Vector(Vector<T, N>&& objectToCopy) noexcept = default;

		/// Copy constructor from vector of another type.
		template <class U>
		explicit Vector(const Vector<U, N>& objectToCopy);

		/// Shared pointer type definition
		using Ptr = std::shared_ptr<Vector<T, N>>;

		/// Constant shared pointer type definition
		using Ptrc = std::shared_ptr<const Vector<T, N>>;

		/// Destructor
		virtual ~Vector() = default;

		/// \brief Returns the number of elements in the vector.
		/// \return The size of the vector.
		[[nodiscard]] int size() const;

		/// \brief Returns the number of rows in the vector.
		/// \remark Note: Needed for multiplication algorithms.
		/// \remark Note: This is intended to be a column vector with as many rows as elements.
		/// \return The number of rows in the vector.
		[[nodiscard]] int totalRows() const;

		/// \brief Returns the number of columns in the vector.
		/// \remark Note: Needed for multiplication algorithms.
		/// \remark Note: This is intended to be a column vector, so it will always have 1 column.
		/// \return The number of columns in the vector.
		[[nodiscard]] int totalColumns() const;

		/// \brief Assignment operator.
		/// \param value The value to assign to each element of the vector
		/// \return The new vector initialized with value in each position.
		Vector<T, N>& operator=(const T value);

		/// \brief Assignment operator.
		/// \param value The value to assign to each element of the vector
		/// \return The new vector initialized with value in each position.
		Vector<T, N>& operator=(const Vector<T, N>& objectToCopy) = default;

		/// \brief Assignment operator.
		/// \param value The value to assign to each element of the vector
		/// \return The new vector initialized with value in each position.
		Vector<T, N>& operator=(Vector<T, N>&& objectToCopy) noexcept = default;

		/// \brief equals operator.
		/// \param vectorRhs the vector to compare.
		/// \return a boolean.
		bool operator==(const Vector<T, N>& vectorRhs) const;

		/// \brief scalar multiplication operator.
		/// \param scalar The value to multiply with the matrix.
		/// \remark returns The matrix.
		void operator*=(const T& scalar);

		/// \brief scalar multiplication operator.
		/// \param scalar The value to multiply with the matrix.
		/// \return The matrix.
		Vector<T, N> operator*(const T& scalar) const;

		/// \brief matrix multiplication operator.
		/// \param matrixRhs The value to multiply with the vector.
		/// \return The matrix.
		template <int rhsColumns>
		Vector<T, N> operator*(const Matrix<T, N, rhsColumns>& matrixRhs) const;

		/// \brief vector multiplication operator.
		/// \param matrixRhs The value to multiply with the vector.
		/// \return the dot product of the two vectors.
		T operator*(const Vector<T, N>& matrixRhs) const;

		/// \brief vector multiplication operator.
		/// \param vectorRhs The value to multiply with the vector.
		/// \return The matrix.
		template <int totalCols>
		Matrix<T, N, totalCols> operator*(const Vector<T, totalCols>& vectorRhs) const;

		/// \brief vector multiplication operator.
		/// \param matrixRhs The value to multiply with the vector.
		/// \return The matrix.
		template <int totalCols>
		Matrix<T, N, totalCols> operator*(const Matrix<T, 1, totalCols>& matrixRhs) const;

		/// \brief vector addition operator.
		/// \param vectorRhs The value to add to the vector.
		void operator+=(const Vector<T, N>& vectorRhs);

		/// \brief vector addition operator.
		/// \param vectorRhs The value to add to the vector.
		/// \return The sum of the two vectors.
		Vector<T, N> operator+(const Vector<T, N>& vectorRhs) const;

		/// \brief vector subtractioni operator.
		/// \param vectorRhs The value to subtract from the vector.
		void operator-=(const Vector<T, N>& vectorRhs);

		/// \brief vector subtraction operator.
		/// \param vectorRhs The value to subtract from the vector.
		/// \return The difference between the vectors.
		Vector<T, N> operator-(const Vector<T, N>& vectorRhs) const;

		/// \brief Access operator to overload std::vector [] operator.
		/// \param i The position to access.
		/// \return T The value at position i.
		/// \throw std::logic_error if i is an out of range index
		T& operator[](int i);

		/// \brief Access operator to overload std::vector const [] operator.
		/// \param i The position to access.
		/// \return T The value at position i.
		/// \throw std::logic_error if i is an out of range index
		const T& operator[](int i) const;

		/// \brief Access operator to overload std::vector at() function.
		/// \param i The position to access.
		/// \return T The value at position i.
		/// \throw std::logic_error if i is an out of range index
		T& at(int i);

		/// \brief Access operator to overload std::vector const at() function.
		/// \param i The position to access.
		/// \return T The value at position i.
		/// \throw std::logic_error if i is an out of range index
		const T& at(int i) const;

		/// \brief Getter for the x coordinate of the vector.
		/// \return T the value stored in the x component of the vector.
		T& x();

		/// \brief Getter for the y coordinate of the vector.
		/// \return T the value stored in the y component of the vector.
		T& y();

		/// \brief Getter for the z coordinate of the vector.
		/// \return T the value stored in the z component of the vector.
		T& z();

		/// \brief Getter for the x coordinate of the vector.
		/// \return T the value stored in the x component of the vector.
		[[nodiscard]] const T& x() const;

		/// \brief Getter for the y coordinate of the vector.
		/// \return T the value stored in the y component of the vector.
		[[nodiscard]] const T& y() const;

		/// \brief Getter for the z coordinate of the vector.
		/// \return T the value stored in the z component of the vector.
		[[nodiscard]] const T& z() const;

		/// \brief Getter to return a Vector with x,y,z coordinates of the vector
		/// \return The positional elements of the vector
		[[nodiscard]] Vector<T, constants::VECTOR_OF_LENGTH_3> r() const;

		/// \brief Setter for the x coordinate of the vector.
		/// \param value Sets the x component of the vector to value.
		void x(const T& value);

		/// \brief Setter for the y coordinate of the vector.
		/// \param value Sets the y component of the vector to value.
		void y(const T& value);

		/// \brief Setter for the z coordinate of the vector.
		/// \param value Sets the z component of the vector to value.
		void z(const T& value);

		/// \brief Populates a matrix with all zeros.
		void setToZero();

		/// \brief Calculates the Euclidean norm of a vector.
		/// \return T The norm (or magnitude) of the vector.
		[[nodiscard]] T norm() const;

		/// \brief Performs the cross product of two vectors of length 3 with the usual right-hand rule
		/// \param b Second vector (of length 3) in the cross product (order matters!)
		/// \return a_cross_b The cross product a x b, another vector of length 3
		Vector<T, constants::VECTOR_OF_LENGTH_3> crossProduct(const Vector<T, constants::VECTOR_OF_LENGTH_3>& b);

	protected:
		std::array<T, N> data;
	};

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N>::Vector() : data()
	{
		// Cannot use =default because data needs to be initialized
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N>::Vector(const T& value)
	{
		// Fill in the vector data with the value provided.
		data.fill(value);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N>::Vector(const T& value0, const T& value1, const T& value2)
	{
		static_assert(N == constants::VECTOR_OF_LENGTH_3, "The size of Vector needs to be 3 to use this constructor.");

		this->data = {value0, value1, value2};
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N>::Vector(const T& value0, const T& value1, const T& value2, const T& value3, const T& value4, const T& value5)
	{
		static_assert(N == constants::VECTOR_OF_LENGTH_6, "The size of Vector needs to be 6 to use this constructor.");

		this->data = {value0, value1, value2, value3, value4, value5};
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	template <class U>
	Vector<T, N>::Vector(const Vector<U, N>& objectToCopy)
	{
		// Ensure the object is not copying itself.
		if(this != &objectToCopy)
		{
			// Copy the data into the new Vector element by element.
			for(int i = 0; i < N; ++i)
			{
				this->data[i] = objectToCopy.data[i];
			}
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	int Vector<T, N>::size() const
	{
		return N;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	int Vector<T, N>::totalRows() const
	{
		return N;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	int Vector<T, N>::totalColumns() const
	{
		return 1;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N>& Vector<T, N>::operator=(const T value)
	{
		std::fill(data.begin(), data.end(), value);

		return *this;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::operator+=(const Vector<T, N>& vectorRhs)
	{
		*this = add(*this, vectorRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N> Vector<T, N>::operator+(const Vector<T, N>& vectorRhs) const
	{
		Vector<T, N> result = *this;
		result += vectorRhs;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::operator-=(const Vector<T, N>& vectorRhs)
	{
		*this = subtract(*this, vectorRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N> Vector<T, N>::operator-(const Vector<T, N>& vectorRhs) const
	{
		Vector<T, N> result = *this;
		result -= vectorRhs;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	bool Vector<T, N>::operator==(const Vector<T, N>& vectorRhs) const
	{
		bool result = true;

		for(int i = 0; i < N; ++i)
		{
			result &= this->at(i) == vectorRhs[i];
		}

		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::operator*=(const T& scalar)
	{
		// multiply the matrix by a scalar
		*this = multiply(scalar, *this);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, N> Vector<T, N>::operator*(const T& scalar) const
	{
		// multiply the matrix by a scalar
		Vector<T, N> result = *this;
		result *= scalar;
		return result;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T Vector<T, N>::operator*(const Vector<T, N>& vectorRhs) const
	{
		return multiply(*this, vectorRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	template <int totalCols>
	Matrix<T, N, totalCols> Vector<T, N>::operator*(const Matrix<T, 1, totalCols>& matrixRhs) const
	{
		return multiply(*this, matrixRhs);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T& Vector<T, N>::operator[](int i)
	{
		if((i < N) && (i >= 0))
		{
			return data.at(static_cast<size_t>(i));
		}
		else
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	const T& Vector<T, N>::operator[](int i) const
	{
		if((i < N) && (i >= 0))
		{
			return data.at(static_cast<size_t>(i));
		}
		else
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T& Vector<T, N>::at(const int i)
	{
		if((i < N) && (i >= 0))
		{
			return data.at(static_cast<size_t>(i));
		}
		else
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	const T& Vector<T, N>::at(const int i) const
	{
		if((i < N) && (i >= 0))
		{
			return data.at(static_cast<size_t>(i));
		}
		else
		{
			throw(std::logic_error(constants::INDEX_OUT_OF_BOUNDS_MSG.data()));
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T& Vector<T, N>::x()
	{
		return data[0];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T& Vector<T, N>::y()
	{
		static_assert(N > 1, "Cannot access second element when Vector is size = 1");
		return data[1];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T& Vector<T, N>::z()
	{
		static_assert(N >= constants::VECTOR_OF_LENGTH_3, "Cannot access third element when Vector is of size 1 or 2");
		return data[2];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	const T& Vector<T, N>::x() const
	{
		return data[0];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	const T& Vector<T, N>::y() const
	{
		static_assert(N > 1, "Cannot access second element when Vector is size = 1");
		return data[1];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	const T& Vector<T, N>::z() const
	{
		static_assert(N >= constants::VECTOR_OF_LENGTH_3, "Cannot access third element when Vector is of size 1 or 2");
		return data[2];
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, constants::VECTOR_OF_LENGTH_3> Vector<T, N>::r() const
	{
		static_assert(N >= constants::VECTOR_OF_LENGTH_3, "There must be at least 3 elements in the Vector");
		Vector<T, constants::VECTOR_OF_LENGTH_3> position(data[0], data[1], data[2]);
		return position;
	}

	// ---------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::x(const T& value)
	{
		data[0] = value;
	}

	// ---------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::y(const T& value)
	{
		static_assert(N > 1, "Cannot set second element when Vector is size = 1");
		data[1] = value;
	}

	// ---------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::z(const T& value)
	{
		static_assert(N >= constants::VECTOR_OF_LENGTH_3, "Cannot set third element when Vector is of size 1 or 2");
		data[2] = value;
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	void Vector<T, N>::setToZero()
	{
		for(int i = 0; i < N; ++i)
		{
			data[i] = 0;
		}
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	T Vector<T, N>::norm() const
	{
		T norm = 0.0;

		// Square each component and add it to the result.
		auto lambda = [&](auto left, auto right) { return (left + right * right); };
		norm = std::accumulate(data.begin(), data.end(), 0.0, lambda);

		// Return the square root of the result. Note: This is the Euclidean norm of the vector.
		return std::sqrt(norm);
	}

	// ----------------------------------------------------------------------------
	template <class T, int N>
	Vector<T, constants::VECTOR_OF_LENGTH_3> Vector<T, N>::crossProduct(const Vector<T, constants::VECTOR_OF_LENGTH_3>& b)
	{
		static_assert(N == constants::VECTOR_OF_LENGTH_3, "Can only use this cross product if the vectors are the same size (3)");

		Vector<T, constants::VECTOR_OF_LENGTH_3> ACrossB;
		ACrossB.at(0) = this->data[1] * b[2] - this->data[2] * b[1];
		ACrossB.at(1) = this->data[2] * b[0] - this->data[0] * b[2];
		ACrossB.at(2) = this->data[0] * b[1] - this->data[1] * b[0];
		return ACrossB;
	}
} // namespace ams::util::math::linearalgebra

#endif // VECTOR_H
