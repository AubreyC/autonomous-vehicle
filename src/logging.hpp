#ifndef LOGGING_HPP
#define LOGGING_HPP

#include <ctime>
#include <fstream>
#include <iostream>
#include <sstream>

namespace motion_planning
{
  // Enum to represent log levels
  enum eLogLevel
  {
    DEBUG,
    INFO,
    WARNING,
    ERROR,
    CRITICAL
  };

  class Logger
  {
  public:
    static void log(eLogLevel level, const std::string &prefix, const std::string &message);

    // Converts log level to a string for output
    static constexpr std::string_view levelToString(eLogLevel level)
    {
      switch (level)
      {
        case DEBUG:
          return "DEBUG";
        case INFO:
          return "INFO";
        case WARNING:
          return "WARNING";
        case ERROR:
          return "ERROR";
        case CRITICAL:
          return "CRITICAL";
        default:
          return "UNKNOWN";
      }
      return "UNKNOWN";
    }
  };
} // namespace motion_planning

#endif
