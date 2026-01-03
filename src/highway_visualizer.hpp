#ifndef HIGHWAY_VISUALIZER_HPP
#define HIGHWAY_VISUALIZER_HPP

#include <iostream>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "highway.hpp"
#include "vehicle.hpp"

namespace motion_planning
{
  class HighwayVisualizer
  {
  public:
    void drawHighway(
      cv::Mat &image,
      const Highway &highway,
      const float cameraX,
      const float cameraY,
      const float scaling);

    void drawVehicle(
      cv::Mat &image,
      const Vehicle &vehicle,
      const float cameraX,
      const float cameraY,
      const float scaling,
      bool showCollisionSpace = false);

  private:
    cv::Size2d convertWorldToImage(const cv::Point2d &sizeWorld, double scaling);

    cv::Point2d convertWorldToImage(
      const cv::Point2d &pointWorld,
      const cv::Point2d &cameraWorld,
      const cv::Size &imageSize,
      const double scaling);

    cv::Point2d getTopLeftWorld(
      const cv::Point2d &cameraWorld,
      const cv::Size &imageSize,
      const double scaling);

    cv::Point2d getBottomRightWorld(
      const cv::Point2d &cameraWorld,
      const cv::Size &imageSize,
      const double scaling);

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
