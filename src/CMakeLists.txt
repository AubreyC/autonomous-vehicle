add_executable(main)

target_sources(main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vehicle.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/highway.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/highway_visualizer.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/logging.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/PID.cpp
)

target_include_directories(main PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)

# Eigen
find_package(Eigen3 REQUIRED)
target_link_libraries(main PRIVATE Eigen3::Eigen)

# OpenCV
find_package(OpenCV REQUIRED)
target_include_directories(main PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(main PRIVATE ${OpenCV_LIBS} )

set_target_properties(main PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
