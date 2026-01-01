#include "vehicle.hpp"

namespace motion_planning
{

  Vehicle::Vehicle(const int vehicleId) :
    mVehicleId(vehicleId) {};

  Vehicle::Vehicle(
    const int vehicleId,
    const float posX,
    const float posY,
    const float vel,
    const float psi) :
    mVehicleId(vehicleId),
    mPosX(posX),
    mPosY(posY),
    mVel(vel),
    mPsi(psi) {};

  void Vehicle::step(const float deltaTime, const float accel, const float steering)
  {
    const float beta = std::atan(std::tan(steering) * (kLenghtRear / (kLenghtFront + kLenghtRear)));
    const float psiDot = (mVel / kLenghtRear) * std::tan(beta);

    const float xDot = mVel * std::cos(mPsi + beta);
    const float yDot = mVel * std::sin(mPsi + beta);

    mPosX += xDot * deltaTime;
    mPosY += yDot * deltaTime;
    mVel += accel * deltaTime;
    mPsi += psiDot * deltaTime;
  }

  Eigen::Vector<float, 4> Vehicle::getState() const
  {
    return Eigen::Vector<float, 4>{mPosX, mPosY, mVel, mPsi};
  }

  Eigen::Vector<float, 2> Vehicle::getSize() const
  {
    return Eigen::Vector<float, 2>{kWidth, kLenghtFront + kLenghtRear};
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
