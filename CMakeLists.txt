cmake_minimum_required(VERSION 4.0)

project(autonomous_vehicle_cpp)

include(cmake/CPM.cmake)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
set(CMAKE_CXX_EXTENSIONS OFF)

CPMAddPackage(
    NAME Eigen
    GITLAB_REPOSITORY libeigen/eigen # Or GitHub/URL
    GIT_TAG 3.4.0 # Specify a version tag
    OPTIONS "EIGEN_BUILD_DOC OFF" # Optional: disable docs
    OPTIONS "BUILD_TESTING OFF"   # Optional: disable tests
)

# CPMAddPackage(
#     NAME OpenCV
#     GITHUB_REPOSITORY opencv/opencv
#     VERSION 4.4.0
#     OPTIONS
#         "-DBUILD_LIST=core,imgproc,imgcodecs,highgui" # Use -D prefix
#         "-DBUILD_TESTS=OFF"
#         "-DBUILD_PERF_TESTS=OFF"
#         "-DBUILD_EXAMPLES=OFF"
#         "-DBUILD_opencv_apps=OFF"
# )

add_subdirectory(src)






