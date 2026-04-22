#include "voxblox/api/esdf_pipeline.h"

#include <cmath>

#include <glog/logging.h>

namespace voxblox {

EsdfPipeline::EsdfPipeline() : EsdfPipeline(Config()) {}

EsdfPipeline::EsdfPipeline(const Config& config)
    : config_(config),
      tsdf_map_(config_.tsdf_map_config),
      esdf_map_(config_.esdf_map_config),
      tsdf_integrator_(TsdfIntegratorFactory::create(
          config_.tsdf_integrator_type,
          config_.tsdf_integrator_config,
          tsdf_map_.getTsdfLayerPtr())),
      esdf_integrator_(config_.esdf_integrator_config,
                       tsdf_map_.getTsdfLayerPtr(),
                       esdf_map_.getEsdfLayerPtr()) {
  const bool voxel_size_matches =
      std::abs(tsdf_map_.voxel_size() - esdf_map_.voxel_size()) < kEpsilon;
  const bool voxels_per_side_matches =
      tsdf_map_.getTsdfLayerConstPtr()->voxels_per_side() ==
      esdf_map_.getEsdfLayerConstPtr()->voxels_per_side();
  CHECK(voxel_size_matches && voxels_per_side_matches)
      << "TSDF and ESDF map resolution must match.";

  CHECK(std::isfinite(config_.tsdf_integrator_config.min_ray_length_m));
  CHECK(std::isfinite(config_.tsdf_integrator_config.max_ray_length_m));
  CHECK_GT(config_.tsdf_integrator_config.min_ray_length_m, 0.0f)
      << "min_ray_length_m must be > 0.";
  CHECK_GE(config_.tsdf_integrator_config.max_ray_length_m,
           config_.tsdf_integrator_config.min_ray_length_m)
      << "max_ray_length_m must be >= min_ray_length_m.";
}

bool EsdfPipeline::validateIntrinsicsAndDepthSize(
    const CameraIntrinsics& intrinsics,
    size_t depth_size) const {
  if (intrinsics.width <= 0 || intrinsics.height <= 0) {
    LOG(ERROR) << "Invalid image size: " << intrinsics.width << "x"
               << intrinsics.height;
    return false;
  }
  if (intrinsics.fx <= 0.0f || intrinsics.fy <= 0.0f) {
    LOG(ERROR) << "Invalid focal lengths fx/fy.";
    return false;
  }
  const size_t expected_size =
      static_cast<size_t>(intrinsics.width) * intrinsics.height;
  if (depth_size != expected_size) {
    LOG(ERROR) << "Depth image size mismatch. Expected " << expected_size
               << " values, got " << depth_size;
    return false;
  }
  return true;
}

bool EsdfPipeline::integratePointcloud(const Transformation& T_G_C,
                                       const Pointcloud& points_C) {
  if (points_C.empty()) {
    LOG(WARNING) << "integratePointcloud(): empty pointcloud.";
    return false;
  }

  Colors colors(points_C.size(), Color::White());
  tsdf_integrator_->integratePointCloud(T_G_C, points_C, colors);
  return true;
}

bool EsdfPipeline::integrateDepth(const Transformation& T_G_C,
                                  const CameraIntrinsics& intrinsics,
                                  const std::vector<float>& depth_image_m) {
  if (!validateIntrinsicsAndDepthSize(intrinsics, depth_image_m.size())) {
    return false;
  }

  Pointcloud points_C;
  points_C.reserve(depth_image_m.size());

  const float min_depth = config_.tsdf_integrator_config.min_ray_length_m;
  const float max_depth = config_.tsdf_integrator_config.max_ray_length_m;

  for (int v = 0; v < intrinsics.height; ++v) {
    for (int u = 0; u < intrinsics.width; ++u) {
      const size_t idx = static_cast<size_t>(v) * intrinsics.width + u;
      const float depth = depth_image_m[idx];

      if (!std::isfinite(depth) || depth < min_depth || depth > max_depth) {
        continue;
      }

      const float x =
          (static_cast<float>(u) - intrinsics.cx) * depth / intrinsics.fx;
      const float y =
          (static_cast<float>(v) - intrinsics.cy) * depth / intrinsics.fy;
      points_C.emplace_back(x, y, depth);
    }
  }

  return integratePointcloud(T_G_C, points_C);
}

bool EsdfPipeline::integrateDepth(const Transformation& T_G_C,
                                  const CameraIntrinsics& intrinsics,
                                  const std::vector<uint16_t>& depth_image,
                                  float depth_scale_m) {
  if (depth_scale_m <= 0.0f) {
    LOG(ERROR) << "Depth scale must be positive.";
    return false;
  }
  if (!validateIntrinsicsAndDepthSize(intrinsics, depth_image.size())) {
    return false;
  }

  Pointcloud points_C;
  points_C.reserve(depth_image.size());

  const float min_depth = config_.tsdf_integrator_config.min_ray_length_m;
  const float max_depth = config_.tsdf_integrator_config.max_ray_length_m;

  for (int v = 0; v < intrinsics.height; ++v) {
    for (int u = 0; u < intrinsics.width; ++u) {
      const size_t idx = static_cast<size_t>(v) * intrinsics.width + u;
      const uint16_t raw_depth = depth_image[idx];
      if (raw_depth == 0u) {
        continue;
      }

      const float depth = static_cast<float>(raw_depth) * depth_scale_m;
      if (!std::isfinite(depth) || depth < min_depth || depth > max_depth) {
        continue;
      }

      const float x =
          (static_cast<float>(u) - intrinsics.cx) * depth / intrinsics.fx;
      const float y =
          (static_cast<float>(v) - intrinsics.cy) * depth / intrinsics.fy;
      points_C.emplace_back(x, y, depth);
    }
  }

  return integratePointcloud(T_G_C, points_C);
}

void EsdfPipeline::updateEsdf() {
  esdf_integrator_.updateFromTsdfLayer(
      config_.clear_updated_flag_on_esdf_update);
}

void EsdfPipeline::clear() {
  tsdf_map_ = TsdfMap(config_.tsdf_map_config);
  esdf_map_ = EsdfMap(config_.esdf_map_config);
  tsdf_integrator_ = TsdfIntegratorFactory::create(
      config_.tsdf_integrator_type,
      config_.tsdf_integrator_config,
      tsdf_map_.getTsdfLayerPtr());
  esdf_integrator_ = EsdfIntegrator(
      config_.esdf_integrator_config,
      tsdf_map_.getTsdfLayerPtr(),
      esdf_map_.getEsdfLayerPtr());
}

bool EsdfPipeline::getDistance(const Eigen::Vector3d& position,
                               double* distance,
                               bool interpolate) const {
  if (distance == nullptr) {
    return false;
  }
  return esdf_map_.getDistanceAtPosition(position, interpolate, distance);
}

bool EsdfPipeline::getGradient(const Eigen::Vector3d& position,
                               Eigen::Vector3d* gradient,
                               bool interpolate) const {
  if (gradient == nullptr) {
    return false;
  }
  double distance = 0.0;
  return esdf_map_.getDistanceAndGradientAtPosition(
      position, interpolate, &distance, gradient);
}

bool EsdfPipeline::getDistanceAndGradient(const Eigen::Vector3d& position,
                                          double* distance,
                                          Eigen::Vector3d* gradient,
                                          bool interpolate) const {
  if (distance == nullptr || gradient == nullptr) {
    return false;
  }
  return esdf_map_.getDistanceAndGradientAtPosition(
      position, interpolate, distance, gradient);
}

bool EsdfPipeline::isObserved(const Eigen::Vector3d& position) const {
  double distance = 0.0;
  return esdf_map_.getDistanceAtPosition(position, true, &distance);
}

}  // namespace voxblox