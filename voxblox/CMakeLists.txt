cmake_minimum_required(VERSION 3.16)
project(voxblox LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(APPLE)
  set(CMAKE_MACOSX_RPATH OFF)
endif()

add_compile_options(-Wall -Wextra)

find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Protobuf REQUIRED)

find_package(glog QUIET)
find_package(gflags QUIET)

if(NOT glog_FOUND)
  pkg_check_modules(GLOG REQUIRED libglog)
endif()

if(NOT gflags_FOUND)
  pkg_check_modules(GFLAGS REQUIRED gflags)
endif()

option(VOXBLOX_BUILD_TESTS "Build Voxblox tests" OFF)
option(VOXBLOX_BUILD_APPS "Build Voxblox example/test executables" OFF)

############
# PROTOBUF #
############
set(PROTO_FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/proto/voxblox/Block.proto
  ${CMAKE_CURRENT_SOURCE_DIR}/proto/voxblox/Layer.proto
)

set(PROTOBUF_GENERATED_DIR ${CMAKE_CURRENT_BINARY_DIR})
set(PROTO_SRCS_MOVED "")
set(PROTO_HDRS_MOVED "")

foreach(PROTO_FILE ${PROTO_FILES})
  get_filename_component(PROTO_NAME_WE ${PROTO_FILE} NAME_WE)

  set(GENERATED_SRC ${PROTOBUF_GENERATED_DIR}/voxblox/${PROTO_NAME_WE}.pb.cc)
  set(GENERATED_HDR ${PROTOBUF_GENERATED_DIR}/voxblox/${PROTO_NAME_WE}.pb.h)

  add_custom_command(
    OUTPUT ${GENERATED_SRC} ${GENERATED_HDR}
    COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    ARGS
      --cpp_out=${PROTOBUF_GENERATED_DIR}
      -I ${CMAKE_CURRENT_SOURCE_DIR}/proto
      ${PROTO_FILE}
    DEPENDS ${PROTO_FILE}
    COMMENT "Generating C++ protocol buffer for ${PROTO_FILE}"
    VERBATIM
  )

  list(APPEND PROTO_SRCS_MOVED ${GENERATED_SRC})
  list(APPEND PROTO_HDRS_MOVED ${GENERATED_HDR})
endforeach()

####################
# HELPER VARIABLES #
####################
if(TARGET gflags::gflags)
  set(GFLAGS_TARGET gflags::gflags)
elseif(TARGET gflags)
  set(GFLAGS_TARGET gflags)
else()
  set(GFLAGS_TARGET ${GFLAGS_LIBRARIES})
endif()

if(TARGET glog::glog)
  set(GLOG_TARGET glog::glog)
elseif(TARGET glog)
  set(GLOG_TARGET glog)
else()
  set(GLOG_TARGET ${GLOG_LIBRARIES})
endif()

if(TARGET protobuf::libprotobuf)
  set(PROTOBUF_TARGET protobuf::libprotobuf)
else()
  set(PROTOBUF_TARGET ${Protobuf_LIBRARIES})
endif()

# kindr / minkindr headers
set(KINDR_INCLUDE_DIRS "")

if(DEFINED KINDR_INCLUDE_DIR)
  set(KINDR_INCLUDE_DIRS ${KINDR_INCLUDE_DIR})
elseif(EXISTS "/home/dyk/Bags/minkindr/minkindr/include")
  set(KINDR_INCLUDE_DIRS /home/dyk/Bags/minkindr/minkindr/include)
elseif(EXISTS "${CMAKE_SOURCE_DIR}/../minkindr/minkindr/include")
  set(KINDR_INCLUDE_DIRS ${CMAKE_SOURCE_DIR}/../minkindr/minkindr/include)
elseif(EXISTS "${CMAKE_SOURCE_DIR}/../kindr/include")
  set(KINDR_INCLUDE_DIRS ${CMAKE_SOURCE_DIR}/../kindr/include)
else()
  message(FATAL_ERROR
    "kindr headers not found. "
    "Please pass -DKINDR_INCLUDE_DIR=/path/to/include")
endif()

####################
# SET SOURCE FILES #
####################
set(VOXBLOX_CORE_SRCS
  src/api/esdf_pipeline.cc
  src/core/block.cc
  src/core/esdf_map.cc
  src/core/tsdf_map.cc

  src/integrator/esdf_integrator.cc
  src/integrator/esdf_occ_integrator.cc
  src/integrator/integrator_utils.cc
  src/integrator/intensity_integrator.cc
  src/integrator/tsdf_integrator.cc

  src/utils/camera_model.cc
  src/utils/evaluation_utils.cc
  src/utils/layer_utils.cc
  src/utils/neighbor_tools.cc
  src/utils/protobuf_utils.cc
  src/utils/timing.cc
  src/utils/voxel_utils.cc
)

#############
# LIBRARIES #
#############
add_library(voxblox_proto STATIC
  ${PROTO_SRCS_MOVED}
  ${PROTO_HDRS_MOVED}
)

target_include_directories(voxblox_proto
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_BINARY_DIR}
    ${Protobuf_INCLUDE_DIRS}
)

target_link_libraries(voxblox_proto
  PUBLIC
    ${PROTOBUF_TARGET}
)

add_library(voxblox_core STATIC
  ${VOXBLOX_CORE_SRCS}
)

target_include_directories(voxblox_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_BINARY_DIR}
    ${EIGEN3_INCLUDE_DIRS}
    ${Protobuf_INCLUDE_DIRS}
    ${GLOG_INCLUDE_DIRS}
    ${GFLAGS_INCLUDE_DIRS}
    ${KINDR_INCLUDE_DIRS}
)

target_link_libraries(voxblox_core
  PUBLIC
    Eigen3::Eigen
    ${GLOG_TARGET}
    ${GFLAGS_TARGET}
    ${PROTOBUF_TARGET}
    voxblox_proto
)

add_library(voxblox::core ALIAS voxblox_core)

############
# BINARIES #
############
if(VOXBLOX_BUILD_APPS)
  add_executable(tsdf_to_esdf
    test/tsdf_to_esdf.cc
  )
  target_link_libraries(tsdf_to_esdf PRIVATE voxblox_core)

  add_executable(test_load_esdf
    test/test_load_esdf.cc
  )
  target_link_libraries(test_load_esdf PRIVATE voxblox_core)

  add_executable(minimal_wall_demo
    examples/minimal_wall_demo.cc
  )
  target_link_libraries(minimal_wall_demo PRIVATE voxblox_core)
endif()

#########
# TESTS #
#########
if(VOXBLOX_BUILD_TESTS)
  enable_testing()
  message(STATUS "VOXBLOX_BUILD_TESTS=ON, but test migration from catkin is not implemented yet.")
endif()
