
#include <Eigen/Dense>
#include <iostream>

#include "highway.hpp"
#include "highway_visualizer.hpp"
#include "utils.hpp"
#include "vehicle.hpp"

using namespace motion_planning;

bool checkCollision(const std::unordered_map<int, Vehicle> &vehicles)
{
  for (const auto &[idA, vehicleA] : vehicles)
  {
    for (const auto &[idB, vehicleB] : vehicles)
    {
      if (vehicleA.getVehicleId() != vehicleB.getVehicleId() && vehicleA.checkCollision(vehicleB))
      {
        return true;
      }
    }
  }

  return false;
}

int main(int argc, char *argv[])
{
  cv::Mat image(300, 600, CV_8UC3, cv::Scalar(255, 255, 255));
  HighwayVisualizer highwayVisualizer;

  const int nbLanes = 5;
  Highway highway(nbLanes, 200.0);

  const int nbAgent = 50;
  int idxCaar = 0;
  while (idxCaar < nbAgent)
  {
    // const double vel = utils::getRandom(0.5, 1.5);
    const double vel = 2.0;

    const double posX = utils::getRandom(0.0, highway.getHighwayLenght() - 10);
    const int laneId = utils::getRandom(0, nbLanes - 1);
    Vehicle newVehicle = Vehicle(idxCaar, posX, highway.getCenterLanePosition(laneId), vel, 0);

    bool conflict = false;
    for (const auto &[id, vehicle] : highway.getVehicles())
    {
      if (vehicle.checkCollision(newVehicle))
      {
        conflict = true;
        break;
      }
    }

    if (!conflict)
    {
      highway.addVehicle(newVehicle);
      idxCaar++;
    }
  }

  // return 0;

  const int egoId = nbAgent;

  std::unordered_map<int, VehicleControl> controls;
  controls[0] = {0.0, 0.0};
  const float kDeltaTime = 0.1;
  for (size_t frameIdx = 0; frameIdx < 10000; frameIdx++)
  {
    // controls[0].sterring += frameIdx % 1600 < 800 ? 0.00025 : -0.00025;
    highway.step(kDeltaTime, controls);

    image.setTo(cv::Scalar(255, 255, 255)); // Or just mat.setTo(0);

    double cameraX = 100.0;
    double cameraY = 10.0;

    for (const auto &[vehicleId, vehicle] : highway.getVehicles())
    {
      // if (vehicleId == 0)
      // {
      //   cameraX = vehicle.getPosX();
      // }
      highwayVisualizer.drawVehicle(image, vehicle, cameraX, cameraY, 6.0, true);
    }
    // std::cout << "cameraX: " << cameraX << std::endl;
    highwayVisualizer.drawHighway(image, highway, cameraX, cameraY, 6.0);

    if (checkCollision(highway.getVehicles()))
    {
      std::cout << "collisions" << std::endl;
      // return 0;
    }
    cv::imshow("Highway traffic", image);
    std::string name = "demos/highway_" + std::to_string(frameIdx) + ".jpg";
    cv::imwrite(name, image);
    cv::waitKey(0);
  }
}
