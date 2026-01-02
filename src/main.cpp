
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

  Highway highway(5, 1000.0);

  const int nbCar = 3;
  std::vector<Vehicle> vehicles;

  for (int idxCaar = 0; idxCaar < nbCar; idxCaar++)
  {
    Vehicle vehicle = Vehicle(idxCaar, 0, 2 + idxCaar * 4, 1, 0);
    vehicles.push_back(vehicle);
  }

  const float kDeltaTime = 0.1;

  double steer = 0.0;
  for (size_t frameIdx = 0; frameIdx < 10000; frameIdx++)
  {
    float accel = 0.0;

    VehicleControl control{steer, accel};
    for (auto &vehicle : vehicles)
    {
      vehicle.step(kDeltaTime, control);
    }

    image.setTo(cv::Scalar(255, 255, 255)); // Or just mat.setTo(0);
    Vehicle &ego = vehicles[1];
    std::cout << frameIdx << " " << ego.getState()[0] << std::endl;

    highwayVisualizer.drawVehicles(image, vehicles, ego.getState()[0], ego.getState()[1], 5.0);
    highwayVisualizer.drawHighway(image, highway, ego.getState()[0], ego.getState()[1], 5.0);

    cv::imshow("Rotated Rectangle Example", image);
    cv::waitKey(1);
  }
}
