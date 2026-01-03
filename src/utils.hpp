#ifndef UTILS_HPP
#define UTILS_HPP

#include <cmath> // Required for M_PI or trigonometric functions
#include <iostream>
#include <random>

// Define PI if M_PI is not available
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace motion_planning::utils
{
  template <typename T>
    requires std::floating_point<T>
  double radiansToDegrees(T radians)
  {
    return radians * (180.0 / M_PI); //
  }

  template <typename T>
  T getRandom(T min, T max)
  {
    // Static thread_local engine ensures high performance and thread safety
    static thread_local std::mt19937 sGenerator(std::random_device{}());

    if constexpr (std::is_floating_point_v<T>)
    {
      std::uniform_real_distribution<T> dist(min, max);
      return dist(sGenerator);
    }
    else
    {
      std::uniform_int_distribution<T> dist(min, max);
      return dist(sGenerator);
    }
  }

} // namespace motion_planning::utils

#endif
