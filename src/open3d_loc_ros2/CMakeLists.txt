cmake_minimum_required(VERSION 3.8)
project(open3d_loc)

# Eigen/Open3D registration is too slow without compiler optimization.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # Open3D headers trigger warnings on GCC 13; do not treat them as errors.
  add_compile_options(-Wall -Wextra -Wno-error -Wno-deprecated-declarations)
endif()

# Open3D is not packaged for this distro. A static headless build lives in
# third_party/open3d (git-ignored); see docs/project/13-open3d-localization.md
# for how to rebuild it. Override Open3D_DIR to point elsewhere.
set(_default_o3d "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/open3d/lib/cmake/Open3D")
get_filename_component(_default_o3d "${_default_o3d}" ABSOLUTE)
set(Open3D_DIR "${_default_o3d}" CACHE PATH "Open3D cmake dir")
if(NOT EXISTS "${Open3D_DIR}/Open3DConfig.cmake")
  message(FATAL_ERROR
    "Open3D C++ not found at ${Open3D_DIR}.\n"
    "Rebuild it or pass -DOpen3D_DIR=<path>; see docs/project/13-open3d-localization.md")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Open3D REQUIRED HINTS "${Open3D_DIR}")
find_package(Threads REQUIRED)
find_package(fmt QUIET)
find_package(OpenMP REQUIRED)
find_package(jsoncpp QUIET)
find_package(PNG QUIET)
find_package(JPEG QUIET)
find_package(ZLIB QUIET)
find_package(CURL QUIET)
find_library(ASSIMP_LIB assimp)
find_library(TINYGLTF_LIB tinygltf)

add_library(open3d_loc_core src/registration.cpp)
target_include_directories(open3d_loc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(open3d_loc_core PUBLIC ${Open3D_LIBRARIES} Threads::Threads)
if(fmt_FOUND)
  target_link_libraries(open3d_loc_core PUBLIC fmt::fmt)
endif()
# Open3D was built with OpenMP; the static archive needs the runtime symbols.
target_link_libraries(open3d_loc_core PUBLIC OpenMP::OpenMP_CXX)
# Open3D 0.18 links against std::experimental::filesystem on libstdc++.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_link_libraries(open3d_loc_core PUBLIC stdc++fs)
endif()
# System libraries referenced by the static Open3D archive.
foreach(_dep jsoncpp_lib PNG::PNG JPEG::JPEG ZLIB::ZLIB CURL::libcurl)
  if(TARGET ${_dep})
    target_link_libraries(open3d_loc_core PUBLIC ${_dep})
  endif()
endforeach()
foreach(_lib ${ASSIMP_LIB} ${TINYGLTF_LIB})
  if(_lib)
    target_link_libraries(open3d_loc_core PUBLIC ${_lib})
  endif()
endforeach()
target_include_directories(open3d_loc_core PUBLIC ${Open3D_INCLUDE_DIRS})
target_link_directories(open3d_loc_core PUBLIC ${Open3D_LIBRARY_DIRS})
target_compile_options(open3d_loc_core PUBLIC ${Open3D_DEFINITIONS})

add_executable(open3d_loc_node src/open3d_loc_node.cpp)
target_link_libraries(open3d_loc_node open3d_loc_core)
ament_target_dependencies(open3d_loc_node
  rclcpp nav_msgs geometry_msgs sensor_msgs std_msgs tf2 tf2_ros)

install(TARGETS open3d_loc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_initial_alignment tests/test_initial_alignment.cpp)
  target_include_directories(test_initial_alignment PRIVATE include)
  target_link_libraries(test_initial_alignment Eigen3::Eigen)
  add_test(NAME initial_alignment COMMAND test_initial_alignment)
  add_executable(test_registration_transform tests/test_registration_transform.cpp)
  target_link_libraries(test_registration_transform open3d_loc_core)
  add_test(NAME registration_transform COMMAND test_registration_transform)
endif()

ament_package()
