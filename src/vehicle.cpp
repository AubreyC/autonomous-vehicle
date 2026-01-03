#include "vehicle.hpp"
#include <iostream>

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
    mVehicleId(vehicleId)
  {
    mState << posX, posY, vel, psi;
  };

  void Vehicle::step(const double deltaTime, const VehicleControl &control)
  {
    double &posX = mState[0];
    double &posY = mState[1];
    double &vel = mState[2];
    double &psi = mState[3];

    const double beta =
      std::atan(std::tan(control.sterring) * (kLenghtRear / (kLenghtFront + kLenghtRear)));
    const double psiDot = (vel / kLenghtRear) * std::tan(beta);

    const double xDot = vel * std::cos(psi + beta);
    const double yDot = vel * std::sin(psi + beta);

    posX += xDot * deltaTime;
    posY += yDot * deltaTime;
    vel += control.accel * deltaTime;
    psi += psiDot * deltaTime;
  }

  bool Vehicle::checkCollision(const Vehicle &other) const
  {
    // No need to check if farther appart than 2 vehicles:
    if ((other.getState().head(2) - getState().head(2)).norm() > (2 * (kLenghtFront + kLenghtRear)))
    {
      std::cout << "false" << std::endl;
      return false;
    }

    // // Check the collisions disks:
    auto buffer = getCollisionBuffer();
    auto bufferOther = other.getCollisionBuffer();
    for (auto &collision : buffer.collisions)
    {
      for (auto &collisionOther : bufferOther.collisions)
      {
        if (
          (collision.center - collisionOther.center).norm() <=
          (collision.radius + collisionOther.radius))
        {
          return true;
        }
      }
    }

    return false;
  }

  CollisionBuffer Vehicle::getCollisionBuffer() const
  {
    CollisionBuffer buffer;
    double radius = kWidth * 0.9;
    int nbBuffer = 4;

    Eigen::Vector<double, 2> frontPoint = {
      getPosX() + (kLenghtFront * std::cos(getHeading())),
      getPosY() + (kLenghtFront * std::sin(getHeading()))};

    Eigen::Vector<double, 2> rearPoint = {
      getPosX() - (kLenghtRear * std::cos(getHeading())),
      getPosY() - (kLenghtRear * std::sin(getHeading()))};

    for (size_t idx = 0; idx < nbBuffer; idx++)
    {
      double t = static_cast<double>(idx + 1) / static_cast<double>(nbBuffer + 1);
      Eigen::Vector<double, 2> center = rearPoint + t * (frontPoint - rearPoint);
      buffer.collisions.push_back({center, radius});
    }

    return buffer;
  }

  double Vehicle::getPosX() const
  {
    return mState[0];
  }

  double Vehicle::getPosY() const
  {
    return mState[1];
  }

  double Vehicle::getVelocity() const
  {
    return mState[2];
  }

  double Vehicle::getHeading() const
  {
    return mState[3];
  }

  void Vehicle::setState(const Eigen::Vector<double, 4> &state)
  {
    mState = state;
  }

  const Eigen::Vector<double, 4> &Vehicle::getState() const
  {
    return mState;
  }

  Eigen::Vector<double, 2> Vehicle::getVehicleSize() const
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
