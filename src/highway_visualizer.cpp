#include "highway_visualizer.hpp"
#include "utils.hpp"

namespace motion_planning
{
  void HighwayVisualizer::draw(
    cv::Mat &image,
    const std::vector<Vehicle> &vehicles,
    const float cameraX,
    const float cameraY,
    const float scaling)
  {
    for (const auto &vehicle : vehicles)
    {
      auto state = vehicle.getState();

      cv::Point2f centerPoint(
        (state[0] - cameraX) * scaling + image.size().width / 2,
        (state[1] - cameraY) * scaling + image.size().height / 2);

      cv::Size2f rectangleSize(vehicle.getSize().y() * scaling, vehicle.getSize().x() * scaling);

      double rotationDegrees = utils::radiansToDegrees(state[3]);
      drawRotatedRectangle(image, centerPoint, rectangleSize, rotationDegrees, (255, 0, 255));
    }
  }

  void HighwayVisualizer::drawRotatedRectangle(
    cv::Mat &image,
    cv::Point2f centerPoint,
    cv::Size2f rectangleSize,
    double rotationDegrees,
    const cv::Scalar &color,
    int thickness)
  {
    // Create the rotated rectangle object
    cv::RotatedRect rotatedRectangle(centerPoint, rectangleSize, rotationDegrees);

    // Get the four vertices (corner points) of the rotated rectangle
    cv::Point2f vertices2f[4];
    rotatedRectangle.points(vertices2f);

    // Convert the float points to integer points for drawing functions
    std::vector<cv::Point> vertices;
    for (int i = 0; i < 4; ++i)
    {
      vertices.emplace_back(static_cast<int>(vertices2f[i].x), static_cast<int>(vertices2f[i].y));
    }

    // Draw the rectangle (if thickness is a positive value, draw lines; if thickness is cv::FILLED
    // or -1, fill the polygon)
    if (thickness >= 0)
    {
      for (int i = 0; i < 4; ++i)
      {
        // Draw lines connecting the vertices. The modulo operation (i+1) % 4 ensures the last point
        // connects to the first
        cv::line(image, vertices[i], vertices[(i + 1) % 4], color, thickness, cv::LINE_AA);
      }
    }
    else
    {
      // Use fillConvexPoly to draw a filled rectangle
      cv::fillConvexPoly(image, vertices.data(), 4, color);
    }
  }
} // namespace motion_planning
