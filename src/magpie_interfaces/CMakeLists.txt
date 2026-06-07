cmake_minimum_required(VERSION 3.8)
project(magpie_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(DEFINED ENV{CONDA_PREFIX})
  set(PythonExtra_LIBRARY "$ENV{CONDA_PREFIX}/lib/libpython3.10.so" CACHE FILEPATH "")
  set(PYTHON_LIBRARY "$ENV{CONDA_PREFIX}/lib/libpython3.10.so" CACHE FILEPATH "")
  set(PYTHON_INCLUDE_DIR "$ENV{CONDA_PREFIX}/include/python3.10" CACHE PATH "")
  set(PYTHON_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python3" CACHE FILEPATH "")
  set(Python3_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python3" CACHE FILEPATH "")
  set(PythonExtra_EXTENSION_SUFFIX ".cpython-310-x86_64-linux-gnu.so" CACHE STRING "")
  set(PythonExtra_EXTENSION_EXTENSION ".so" CACHE STRING "")
endif()
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Generate interfaces (actions / msgs / srvs)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecutePose.action"
  "action/ExecuteTaskSequence.action"
  "msg/InferenceResult.msg"
  "msg/TrackingResult.msg"
  "msg/ObjectPose.msg"
  "msg/ObjectPoseArray.msg"
  "msg/GraspCandidate.msg"
  "msg/GraspCandidateArray.msg"
  "srv/VlmCommand.srv"
  "srv/StartTracking.srv"
  "srv/StopTracking.srv"
  "srv/DetectGrasps.srv"
  DEPENDENCIES geometry_msgs std_msgs action_msgs sensor_msgs vision_msgs
)

ament_package()
