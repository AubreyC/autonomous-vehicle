#include "PID.hpp"

namespace motion_planning
{
  PID::PID(double Kp, double Ki, double Kd, double tau) :
    mKp(Kp),
    mKi(Ki),
    mTau(tau),
    mKd(Kd)
  {
  }

  double PID::calculate(double deltaTime, double targetValue, double currentValue)
  {
    if (deltaTime <= 0)
    {
      return 0.0;
    }

    double error = targetValue - currentValue;

    // Proportional:
    double outP = mKp * error;

    // Integral
    mIntegral += error * deltaTime;
    double outI = mKi * mIntegral;

    // Derivative:
    double derivative = (error - mLastError) / deltaTime;
    if (mTau > 0.0)
    {
      // Low-pass filter on derivative to avoid noise: α = dt / (tau + dt)
      double alpha = deltaTime / (mTau + deltaTime);
      derivative = mLastDerivative + alpha * (derivative - mLastDerivative);
    }
    double outD = mKd * derivative;

    // Save for next iteration
    mLastError = error;
    mLastDerivative = derivative;

    return outP + outI + outD;
  }
} // namespace motion_planning
