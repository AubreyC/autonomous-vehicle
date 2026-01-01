#ifndef HIGHWAY_HPP
#define HIGHWAY_HPP

#include "vehicle.hpp"
#include <unordered_map>
#include <vector>

namespace motion_planning
{
  class Highway
  {
  public:
    Highway(const int nbLanes, const double length, const std::vector<Vehicle> &vehicles);

    void addVehicle(const Vehicle &vehicle);
    void removeVehicle(const int &vehicleId);

    void step(double deltaTime, const std::unordered_map<int, VehicleControl> &controls);

  private:
    int mLanes{};
    double mLenght{};

    std::unordered_map<int, Vehicle> mVehicles;
  };
} // namespace motion_planning

#endif
