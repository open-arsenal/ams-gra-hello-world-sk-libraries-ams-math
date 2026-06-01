#pragma once

/**
 *  @struct A Min/Max Structure
 *           Reports if the value passed-in is within range
 *
 */

// On some platforms, min/max are macros
#undef min
#undef max

constexpr double HALF = 0.5;

struct MinMax
{
	MinMax() = default;

	MinMax(double minVal, double maxVal) : min(minVal), max(maxVal)
	{
	}

	[[nodiscard]] bool contains(double x) const // inclusive
	{
		return min <= x && x <= max;
	}

	[[nodiscard]] bool contains_excl(double x) const // exclusive
	{
		return min < x && x < max;
	}

	void contain(double x)
	{
		if(x < min)
		{
			min = x;
		}

		if(x > max)
		{
			max = x;
		}
	}

	[[nodiscard]] double width() const
	{
		return max - min;
	}

	[[nodiscard]] double center() const
	{
		return HALF * (min + max);
	}

	double min{0.0};
	double max{0.0};
};
