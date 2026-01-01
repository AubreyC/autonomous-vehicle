
#ifndef VEHICLE_HPP
#define VEHICLE_HPP

#include <Eigen/Dense> // Includes most common Eigen types and algorithms

namespace motion_planning
{
  class Vehicle
  {
  public:
    explicit Vehicle(const int vehicleId);

    Vehicle(
      const int vehicleId,
      const float posX,
      const float posY,
      const float vel,
      const float psi);

    void step(float deltaTime, float accel, float steering);

    Eigen::Vector<float, 4> getState() const;
    int getVehicleId() const;
    int getCurrentLane() const;
    Eigen::Vector<float, 2> getSize() const;

  private:
    static constexpr float kLenghtRear = 2.5;
    static constexpr float kLenghtFront = 2.5;
    static constexpr float kWidth = 2;

    int mVehicleId{};

    float mPosX{};
    float mPosY{};
    float mVel{};
    float mPsi{};

    int mLaneId{};
  };
} // namespace motion_planning

#endif
