
#include <Eigen/Dense>
#include <iostream>

#include "highway.hpp"
#include "highway_visualizer.hpp"
#include "utils.hpp"
#include "vehicle.hpp"

using namespace motion_planning;

int main(int argc, char *argv[])
{
  cv::Mat image(600, 1200, CV_8UC3, cv::Scalar(255, 255, 255));
  HighwayVisualizer highwayVisualizer;

  Highway highway(5, 50.0);

  const int nbAgent = 20;
  int idxCaar = 0;
  while (idxCaar < nbAgent)
  {
    const double posX = utils::getRandom(0.0, highway.getHighwayLenght() - 10);
    const int laneId = utils::getRandom(0, 4);
    Vehicle newVehicle = Vehicle(idxCaar, posX, highway.getCenterLanePosition(laneId), 1, 0);

    bool conflict = false;
    for (const auto &[id, vehicle] : highway.getVehicles())
    {
      if (vehicle.checkCollision(newVehicle))
      {
        std::cout << "collision: " << vehicle.getPosX() << " " << newVehicle.getPosX() << std::endl;

        conflict = true;
        break;
      }
    }

    if (!conflict)
    {
      highway.addVehicle(newVehicle);
      idxCaar++;
      std::cout << "idxcar: " << idxCaar << " " << newVehicle.getPosX() << std::endl;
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

    double cameraX = 50.0;
    double cameraY = 0.0;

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

    cv::imshow("Rotated Rectangle Example", image);
    cv::waitKey(1);
  }
}
