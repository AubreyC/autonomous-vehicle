#include "logging.hpp"

namespace motion_planning
{

  void Logger::log(eLogLevel level, const std::string &prefix, const std::string &message)
  {
    // Get current timestamp
    time_t now = time(0);
    tm *timeinfo = localtime(&now);
    char timestamp[20];
    strftime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S", timeinfo);

    // Create log entry
    std::ostringstream logEntry;
    logEntry << "[" << timestamp << "] " << levelToString(level) << " - " << prefix << " : "
             << message << std::endl;

    // Output to console
    std::cout << logEntry.str();
  }

} // namespace motion_planning
