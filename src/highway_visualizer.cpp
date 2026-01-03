#include "highway_visualizer.hpp"
#include "utils.hpp"
#include <opencv2/core/eigen.hpp>

namespace motion_planning
{

  namespace
  {
    // Basic BGR Colors (0-255)
    const cv::Scalar COLOR_WHITE{255, 255, 255};
    const cv::Scalar COLOR_BLACK{0, 0, 0};
    const cv::Scalar COLOR_RED{0, 0, 255};
    const cv::Scalar COLOR_GREEN{0, 255, 0};
    const cv::Scalar COLOR_BLUE{255, 0, 0};

    // Grey Shades
    const cv::Scalar COLOR_GREY{128, 128, 128};
    const cv::Scalar COLOR_LIGHT_GREY{211, 211, 211};
    const cv::Scalar COLOR_DARK_GREY{64, 64, 64};
  } // namespace

  void HighwayVisualizer::drawHighway(
    cv::Mat &image,
    const Highway &highway,
    const float cameraX,
    const float cameraY,
    const float scaling)
  {
    double total_height = highway.getLaneHeight() * highway.getLanesNumber();

    const cv::Point2d cameraWorld(cameraX, cameraY);

    // Left side:
    cv::Point2d laneShoulderLeft =
      convertWorldToImage(cv::Point2d(0, 0), cameraWorld, image.size(), scaling);

    cv::line(
      image,
      cv::Point(0, laneShoulderLeft.y),
      cv::Point(image.size().width, laneShoulderLeft.y),
      COLOR_DARK_GREY,
      1);

    // Right side:
    cv::Point2d laneShoulderRight =
      convertWorldToImage(cv::Point2d(0, total_height), cameraWorld, image.size(), scaling);

    cv::line(
      image,
      cv::Point(0, laneShoulderRight.y),
      cv::Point(image.size().width, laneShoulderRight.y),
      COLOR_DARK_GREY,
      1);

    // Dotted line between lanes:
    const cv::Point2d topLeftWorld = getTopLeftWorld(cameraWorld, image.size(), scaling);

    static constexpr double kDottedLenght = 2.0;
    static constexpr double kDottedSpace = 1.0;

    const double startDottedWorldX =
      std::floor(topLeftWorld.x / (kDottedLenght + kDottedSpace)) * (kDottedLenght + kDottedSpace);
    const int startDottedPixel = static_cast<int>(
      convertWorldToImage(cv::Point2d(startDottedWorldX, 0), cameraWorld, image.size(), scaling).x);

    const int pixelDottedLenght =
      static_cast<int>(convertWorldToImage(cv::Size2d(kDottedLenght, 0), scaling).width);
    const int pixelDottedSpace =
      static_cast<int>(convertWorldToImage(cv::Size2d(kDottedSpace, 0), scaling).width);

    for (int i = 1; i < highway.getLanesNumber(); ++i)
    {
      cv::Point2d lane = convertWorldToImage(
        cv::Point2d(0, highway.getLaneHeight() * i),
        cv::Point2d(cameraX, cameraY),
        image.size(),
        scaling);

      // Draw segments to create a "dotted" effect
      for (int x = startDottedPixel; x < image.size().width;
           x += (pixelDottedLenght + pixelDottedSpace))
      {
        cv::line(
          image,
          cv::Point(x, lane.y),
          cv::Point(x + pixelDottedLenght, lane.y),
          COLOR_DARK_GREY,
          1);
      }
    }
  }

  cv::Point2d HighwayVisualizer::getTopLeftWorld(
    const cv::Point2d &cameraWorld,
    const cv::Size &imageSize,
    const double scaling)
  {
    return cv::Point2d(
      cameraWorld.x - (imageSize.width / (2.0 * scaling)),
      cameraWorld.y - (imageSize.height / (2.0 * scaling)));
  }

  cv::Point2d HighwayVisualizer::getBottomRightWorld(
    const cv::Point2d &cameraWorld,
    const cv::Size &imageSize,
    const double scaling)
  {
    return cv::Point2d(
      cameraWorld.x + (imageSize.width / (2.0 * scaling)),
      cameraWorld.y + (imageSize.height / (2.0 * scaling)));
  }

  cv::Point2d HighwayVisualizer::convertWorldToImage(
    const cv::Point2d &pointWorld,
    const cv::Point2d &cameraWorld,
    const cv::Size &imageSize,
    const double scaling)
  {
    cv::Point2d center(imageSize.width / 2.0, imageSize.height / 2.0);
    return cv::Point2d((pointWorld - cameraWorld) * scaling + center);
  }

  cv::Size2d
  HighwayVisualizer::convertWorldToImage(const cv::Point2d &sizeWorld, const double scaling)
  {
    return sizeWorld * scaling;
  }

  void HighwayVisualizer::drawVehicle(
    cv::Mat &image,
    const Vehicle &vehicle,
    const float cameraX,
    const float cameraY,
    const float scaling,
    bool showCollisionSpace)
  {
    cv::Point2d centerPoint = convertWorldToImage(
      cv::Point2d(vehicle.getPosX(), vehicle.getPosY()),
      cv::Point2d(cameraX, cameraY),
      image.size(),
      scaling);

    std::cout << "id: " << vehicle.getVehicleId() << " " << vehicle.getPosX() << " "
              << centerPoint.x << std::endl;

    cv::Size2d rectangleSize = convertWorldToImage(
      cv::Size2d(vehicle.getVehicleSize().y(), vehicle.getVehicleSize().x()), scaling);

    double rotationDegrees = utils::radiansToDegrees(vehicle.getHeading());
    drawRotatedRectangle(image, centerPoint, rectangleSize, rotationDegrees, COLOR_BLUE);

    if (showCollisionSpace)
    {
      CollisionBuffer buffer = vehicle.getCollisionBuffer();
      for (const auto &circle : buffer.collisions)
      {
        cv::Point2d center = convertWorldToImage(
          cv::Point2d(circle.center.x(), circle.center.y()),
          cv::Point2d(cameraX, cameraY),
          image.size(),
          scaling);
        cv::Size2d radius = convertWorldToImage(cv::Size2d(circle.radius, 0.0), scaling);

        cv::circle(image, center, radius.width, COLOR_RED, 1);
      }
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
