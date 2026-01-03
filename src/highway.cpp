#include "highway.hpp"
#include "logging.hpp"

namespace motion_planning
{
  Highway::Highway(const int nbLanes, const double length) :
    mLanes(nbLanes),
    mLenght(length) {};

  const std::unordered_map<int, Vehicle> &Highway::getVehicles() const
  {
    return mVehicles;
  }

  double Highway::getLateralDeviation(int laneId, const Vehicle &vehicle) const
  {
    double centerLaneY = kLaneHeight / 2.0 + kLaneHeight * laneId;
    return vehicle.getPosY() - centerLaneY;
  }

  double Highway::getCenterLanePosition(int laneId) const
  {
    return kLaneHeight / 2.0 + kLaneHeight * laneId;
  }

  void Highway::step(double deltaTime, const std::unordered_map<int, VehicleControl> &controls)
  {
    for (auto &[vehicleId, vehicle] : mVehicles)
    {
      const auto it = controls.find(vehicleId);
      if (it != controls.end())
      {
        vehicle.step(deltaTime, it->second);
      }
      else
      {
        vehicle.step(deltaTime);
      }

      // Wrap at the beginning:
      if (vehicle.getPosX() >= mLenght)
      {
        auto state = vehicle.getState();
        state[0] = 0.0;
        vehicle.setState(state);
      }
    }
  }

  void Highway::addVehicle(const Vehicle &vehicle)
  {
    if (mVehicles.contains((vehicle.getVehicleId())))
    {
      std::ostringstream msg;
      msg << "vehicle id " << vehicle.getVehicleId() << " already in highway";
      Logger::log(eLogLevel::WARNING, "Highway", msg.str());
      return;
    }

    mVehicles[vehicle.getVehicleId()] = vehicle;
  }

  void Highway::removeVehicle(const int &vehicleId)
  {
    auto it = mVehicles.find(vehicleId);
    if (it != mVehicles.end())
    {
      mVehicles.erase(it);
    }
    else
    {
      std::ostringstream msg;
      msg << "vehicle id " << vehicleId << " not in highway";
      Logger::log(eLogLevel::WARNING, "Highway", msg.str());
    }
  }

  int Highway::getLanesNumber() const
  {
    return mLanes;
  }

  double Highway::getHighwayLenght() const
  {
    return mLenght;
  }

  double Highway::getLaneHeight() const
  {
    return kLaneHeight;
  }

} // namespace motion_planning
