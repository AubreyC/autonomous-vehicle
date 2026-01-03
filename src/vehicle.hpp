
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

  struct CollisionBuffer
  {
    struct Circle
    {
      Eigen::Vector<double, 2> center{};
      double radius{};
    };

    std::vector<Circle> collisions;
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

    [[nodiscard]] const Eigen::Vector<double, 4> &getState() const;
    void setState(const Eigen::Vector<double, 4> &state);

    [[nodiscard]] int getVehicleId() const;
    [[nodiscard]] int getCurrentLane() const;
    [[nodiscard]] Eigen::Vector<double, 2> getVehicleSize() const;

    [[nodiscard]] double getPosX() const;
    [[nodiscard]] double getPosY() const;
    [[nodiscard]] double getVelocity() const;
    [[nodiscard]] double getHeading() const;

    [[nodiscard]] bool checkCollision(const Vehicle &other) const;

    [[nodiscard]] CollisionBuffer getCollisionBuffer() const;

  private:
    static constexpr double kLenghtRear = 2.5;
    static constexpr double kLenghtFront = 2.5;
    static constexpr double kWidth = 2;

    // Current vehicle state: [x, y, v, psi]
    Eigen::Vector<double, 4> mState;
    int mVehicleId{};
    int mLaneId{};
  };
} // namespace motion_planning

#endif
