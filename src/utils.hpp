#ifndef UTILS_HPP
#define UTILS_HPP

#include <cmath> // Required for M_PI or trigonometric functions
#include <iostream>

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

} // namespace motion_planning::utils

#endif
