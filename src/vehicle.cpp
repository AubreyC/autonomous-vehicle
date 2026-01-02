#include "vehicle.hpp"

namespace motion_planning
{

  Vehicle::Vehicle(const int vehicleId) :
    mVehicleId(vehicleId) {};

  Vehicle::Vehicle(
    const int vehicleId,
    const double posX,
    const double posY,
    const double vel,
    const double psi) :
    mVehicleId(vehicleId),
    mPosX(posX),
    mPosY(posY),
    mVel(vel),
    mPsi(psi) {};

  void Vehicle::step(const double deltaTime, const VehicleControl &control)
  {
    const double beta =
      std::atan(std::tan(control.sterring) * (kLenghtRear / (kLenghtFront + kLenghtRear)));
    const double psiDot = (mVel / kLenghtRear) * std::tan(beta);

    const double xDot = mVel * std::cos(mPsi + beta);
    const double yDot = mVel * std::sin(mPsi + beta);

    mPosX += xDot * deltaTime;
    mPosY += yDot * deltaTime;
    mVel += control.accel * deltaTime;
    mPsi += psiDot * deltaTime;
  }

  void Vehicle::setState(const Eigen::Vector<double, 4> &state)
  {
    mPosX = state[0];
    mPosY = state[1];
    mVel = state[2];
    mPsi = state[3];
  }

  Eigen::Vector<double, 4> Vehicle::getState() const
  {
    return Eigen::Vector<double, 4>{mPosX, mPosY, mVel, mPsi};
  }

  Eigen::Vector<double, 2> Vehicle::getSize() const
  {
    return Eigen::Vector<double, 2>{kWidth, kLenghtFront + kLenghtRear};
  }

  int Vehicle::getVehicleId() const
  {
    return mVehicleId;
  }

  int Vehicle::getCurrentLane() const
  {
    return mLaneId;
  }

} // namespace motion_planning
