
#ifndef VEHICLE_HPP
#define VEHICLE_HPP

#include <Eigen/Dense>

namespace motion_planning
{
  struct VehicleControl
  {
    double sterring{};
    double accel{};
  };

  class Vehicle

  {
  public:
    explicit Vehicle(const int vehicleId = 0);

    Vehicle(
      const int vehicleId,
      const double posX,
      const double posY,
      const double vel,
      const double psi);

    void step(double deltaTime, const VehicleControl &control = {});

    [[nodiscard]] Eigen::Vector<double, 4> getState() const;
    void setState(const Eigen::Vector<double, 4> &state);

    int getVehicleId() const;
    int getCurrentLane() const;
    Eigen::Vector<double, 2> getSize() const;

  private:
    static constexpr double kLenghtRear = 2.5;
    static constexpr double kLenghtFront = 2.5;
    static constexpr double kWidth = 2;

    int mVehicleId{};

    double mPosX{};
    double mPosY{};
    double mVel{};
    double mPsi{};

    int mLaneId{};
  };
} // namespace motion_planning

#endif
