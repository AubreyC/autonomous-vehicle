#ifndef PID_HPP
#define PID_HPP

#include <iostream>
#include <random>

namespace motion_planning
{
  class PID
  {
  public:
    PID(double Kp, double Ki, double Kd, double tau = 0.0);

    double calculate(double deltaTime, double targetValue, double currentValue);

  private:
    double mKp{};
    double mKi{};
    double mKd{};
    double mTau{};
    double mIntegral{};
    double mLastError{};
    double mLastDerivative{};
  };

} // namespace motion_planning

#endif
