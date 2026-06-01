#pragma once

#include <random>

static std::random_device rd;
static std::mt19937 gen(rd());
static std::normal_distribution<> generator;

/**
 *   @brief returns a normal distribution with mean=0 and stddev=1.
 *   @return a normal distribution
 */
static double normalDist()
{
	return generator(gen);
}

/**
 *   @brief returns a normal distribution with a given mean and sigma.
 *   @param[in] mean : a given mean.
 *   @param[in] sigma : a given sigma.
 *   @return a normal distribution
 */
inline double normalDistMeas(double mean, double sigma)
{
	return (normalDist() * sigma + mean);
}
