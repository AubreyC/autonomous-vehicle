
#include <Eigen/Dense>
#include <iostream>

#include "highway.hpp"
#include "highway_visualizer.hpp"
#include "vehicle.hpp"

using namespace motion_planning;

int main(int argc, char *argv[])
{
  cv::Mat image(600, 600, CV_8UC3, cv::Scalar(255, 255, 255));
  HighwayVisualizer highwayVisualizer;

  Highway highway(5, 100.0);

  const int nbCar = 3;
  for (int idxCaar = 0; idxCaar < nbCar; idxCaar++)
  {
    Vehicle vehicle = Vehicle(idxCaar, 0, 2 + idxCaar * 4, 1, 0);
    highway.addVehicle(vehicle);
  }

  const float kDeltaTime = 0.1;

  for (size_t frameIdx = 0; frameIdx < 10000; frameIdx++)
  {
    // for (auto &vehicle : vehicles)
    // {
    //   vehicle.step(kDeltaTime, control);
    // }

    highway.step(kDeltaTime);

    image.setTo(cv::Scalar(255, 255, 255)); // Or just mat.setTo(0);
    // std::cout << frameIdx << " " << ego.getState()[0] << std::endl;

    double cameraX = 50.0;
    double cameraY = 0.0;
    for (const auto &[vehicleId, vehicle] : highway.getVehicles())
    {
      highwayVisualizer.drawVehicle(image, vehicle, cameraX, cameraY, 6.0);

      if (vehicleId == 0)
      {
        cameraX = vehicle.getState()[0];
      }
    }
    highwayVisualizer.drawHighway(image, highway, cameraX, cameraY, 6.0);

    cv::imshow("Rotated Rectangle Example", image);
    cv::waitKey(1);
  }
}
