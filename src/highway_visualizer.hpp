#ifndef HIGHWAY_VISUALIZER_HPP
#define HIGHWAY_VISUALIZER_HPP

#include <iostream>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "vehicle.hpp"

namespace motion_planning
{
  class HighwayVisualizer
  {
  public:
    void draw(
      cv::Mat &image,
      const std::vector<Vehicle> &vehicles,
      const float cameraX,
      const float cameraY,
      const float scaling);

  private:
    void drawRotatedRectangle(
      cv::Mat &image,
      cv::Point2f centerPoint,
      cv::Size2f rectangleSize,
      double rotationDegrees,
      const cv::Scalar &color,
      int thickness = 1);
  };
} // namespace motion_planning

#endif
