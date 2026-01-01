
#include <Eigen/Dense> // Includes most common Eigen types and algorithms
#include <iostream>

#include "highway_visualizer.hpp"
#include "vehicle.hpp"

using namespace motion_planning;

// bool is_safe_to_change_lane{

// };

// const std::vector<Vehicle> get_concerned_vehicle()
// {
// }

// const get_control(){};

int main(int argc, char *argv[])
{
  cv::Mat image(600, 600, CV_8UC3, cv::Scalar(255, 255, 255));
  HighwayVisualizer highwayVisualizer;

  const int nbCar = 10;
  std::vector<Vehicle> vehicles;

  for (int idxCaar = 0; idxCaar < nbCar; idxCaar++)
  {
    Vehicle vehicle = Vehicle(idxCaar, 10, 10 + idxCaar * 5, 0, 0);
    vehicles.push_back(vehicle);
  }

  const float kDeltaTime = 0.1;

  double steer = -0.2;
  for (size_t frameIdx = 0; frameIdx < 10000; frameIdx++)
  {
    float accel = frameIdx < 100 ? 0.1 : 0.0;
    steer = steer + (frameIdx % 400 < 200 ? 0.002 : -0.002);
    std::cout << "steer: " << steer << std::endl;
    for (auto &vehicle : vehicles)
    {
      vehicle.step(kDeltaTime, accel, steer);
    }

    // if (frameIdx % 1000 < 500)
    // {
    //   for (auto &vehicle : vehicles) {}
    // }
    // else
    // {
    //   for (auto &vehicle : vehicles)
    //   {
    //     vehicle.step(kDeltaTime, -0.05, 0.3);
    //   }

    image.setTo(cv::Scalar(255, 255, 255)); // Or just mat.setTo(0);
    Vehicle &ego = vehicles[5];
    std::cout << frameIdx << " " << ego.getState()[3] << std::endl;

    highwayVisualizer.draw(image, vehicles, ego.getState()[0], ego.getState()[1], 10.0);
    cv::imshow("Rotated Rectangle Example", image);
    cv::waitKey(1);
  }
}
