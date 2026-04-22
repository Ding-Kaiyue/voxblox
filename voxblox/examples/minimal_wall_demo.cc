#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <glog/logging.h>

#include "voxblox/api/esdf_pipeline.h"

namespace {

voxblox::Pointcloud makeWallPointcloud(const std::vector<float>& z_layers_m,
                                       float half_extent_m, float step_m) {
  voxblox::Pointcloud points;
  for (const float z_m : z_layers_m) {
    for (float y = -half_extent_m; y <= half_extent_m; y += step_m) {
      for (float x = -half_extent_m; x <= half_extent_m; x += step_m) {
        points.emplace_back(x, y, z_m);
      }
    }
  }
  return points;
}

voxblox::Pointcloud transformGlobalToCamera(const voxblox::Pointcloud& points_G,
                                            const voxblox::Transformation& T_G_C) {
  const voxblox::Transformation T_C_G = T_G_C.inverse();
  voxblox::Pointcloud points_C;
  points_C.reserve(points_G.size());
  for (const voxblox::Point& point_G : points_G) {
    points_C.emplace_back(T_C_G * point_G);
  }
  return points_C;
}

voxblox::Transformation makePose(float tx, float ty, float tz) {
  return voxblox::Transformation(voxblox::Rotation(), voxblox::Point(tx, ty, tz));
}

std::vector<float> makeDepthImageForWallLayer(
    const voxblox::EsdfPipeline::CameraIntrinsics& intrinsics,
    const voxblox::Transformation& T_G_C, float wall_z_m, float half_extent_m) {
  const size_t num_pixels =
      static_cast<size_t>(intrinsics.width) * intrinsics.height;
  std::vector<float> depth_image_m(num_pixels, 0.0f);

  const float depth = wall_z_m - T_G_C.getPosition().z();
  if (!(depth > 0.0f) || !std::isfinite(depth)) {
    return depth_image_m;
  }

  for (int v = 0; v < intrinsics.height; ++v) {
    for (int u = 0; u < intrinsics.width; ++u) {
      const float x = (static_cast<float>(u) - intrinsics.cx) * depth /
                      intrinsics.fx;
      const float y = (static_cast<float>(v) - intrinsics.cy) * depth /
                      intrinsics.fy;
      const voxblox::Point point_G = T_G_C * voxblox::Point(x, y, depth);
      if (std::abs(point_G.x()) <= half_extent_m &&
          std::abs(point_G.y()) <= half_extent_m) {
        const size_t idx = static_cast<size_t>(v) * intrinsics.width + u;
        depth_image_m[idx] = depth;
      }
    }
  }

  return depth_image_m;
}

void printQueryResult(const std::string& prefix,
                      const voxblox::EsdfPipeline& pipeline,
                      const Eigen::Vector3d& query) {
  double distance = 0.0;
  Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
  const bool ok =
      pipeline.getDistanceAndGradient(query, &distance, &gradient, true);

  std::cout << prefix << " ";
  std::cout << "query = [" << query.transpose() << "]";
  std::cout << ", observed = " << std::boolalpha << pipeline.isObserved(query);
  std::cout << ", ok = " << ok;
  if (ok) {
    std::cout << ", distance = " << std::fixed << std::setprecision(4)
              << distance << " m"
              << ", gradient = [" << gradient.transpose() << "]";
  }
  std::cout << "\n";
}

void printQueries(const std::string& title, const voxblox::EsdfPipeline& pipeline,
                  const std::vector<Eigen::Vector3d>& queries) {
  std::cout << "\n" << title << "\n";
  for (const Eigen::Vector3d& query : queries) {
    printQueryResult(" ", pipeline, query);
  }
}

}  // namespace

int main(int argc, char** argv) {
  (void)argc;
  google::InitGoogleLogging(argv[0]);

  voxblox::EsdfPipeline::Config config;
  config.tsdf_map_config.tsdf_voxel_size = 0.05f;
  config.tsdf_map_config.tsdf_voxels_per_side = 16u;
  config.esdf_map_config.esdf_voxel_size = config.tsdf_map_config.tsdf_voxel_size;
  config.esdf_map_config.esdf_voxels_per_side =
      config.tsdf_map_config.tsdf_voxels_per_side;

  config.tsdf_integrator_config.default_truncation_distance = 0.2f;
  config.tsdf_integrator_config.min_ray_length_m = 0.1f;
  config.tsdf_integrator_config.max_ray_length_m = 5.0f;
  config.esdf_integrator_config.max_distance_m = 2.0f;
  config.esdf_integrator_config.default_distance_m = 2.0f;
  config.esdf_integrator_config.min_distance_m = 0.2f;

  const std::vector<float> wall_layers_m = {1.95f, 2.00f, 2.05f};
  const float wall_half_extent_m = 1.0f;
  const float wall_step_m = 0.05f;
  const voxblox::Pointcloud wall_points_G =
      makeWallPointcloud(wall_layers_m, wall_half_extent_m, wall_step_m);

  const std::vector<voxblox::Transformation> T_G_C_frames = {
      makePose(0.00f, 0.00f, 0.00f), makePose(0.10f, 0.00f, 0.00f),
      makePose(-0.10f, 0.05f, 0.00f), makePose(0.00f, -0.10f, 0.00f),
      makePose(0.08f, 0.08f, 0.00f)};

  const std::vector<Eigen::Vector3d> queries = {
      {0.0, 0.0, 1.50},   // In front of wall (free side).
      {0.0, 0.0, 2.00},   // Near wall surface.
      {0.0, 0.0, 2.20},   // Behind wall.
      {0.35, 0.35, 1.80}, // Off-center in observed region.
      {1.40, 1.40, 2.00}, // Likely outside observed wall support.
  };

  // --------------------------------------------------------------------------
  // Demo A: integratePointcloud() with a thick wall and multiple frames.
  // --------------------------------------------------------------------------
  voxblox::EsdfPipeline pointcloud_pipeline(config);
  int pointcloud_integrated_frames = 0;
  for (const voxblox::Transformation& T_G_C : T_G_C_frames) {
    const voxblox::Pointcloud wall_points_C =
        transformGlobalToCamera(wall_points_G, T_G_C);
    if (pointcloud_pipeline.integratePointcloud(T_G_C, wall_points_C)) {
      ++pointcloud_integrated_frames;
    }
    pointcloud_pipeline.updateEsdf();
  }

  std::cout << "Demo A (Pointcloud path): integrated "
            << pointcloud_integrated_frames << " frames, each with "
            << wall_points_G.size() << " points (thick wall z layers: ";
  for (size_t i = 0; i < wall_layers_m.size(); ++i) {
    std::cout << wall_layers_m[i];
    if (i + 1 < wall_layers_m.size()) {
      std::cout << ", ";
    }
  }
  std::cout << ").\n";
  printQueries("Pointcloud query results:", pointcloud_pipeline, queries);

  // --------------------------------------------------------------------------
  // Demo B: integrateDepth() with synthetic depth images and multiple frames.
  // --------------------------------------------------------------------------
  voxblox::EsdfPipeline depth_pipeline(config);
  voxblox::EsdfPipeline::CameraIntrinsics intrinsics;
  intrinsics.width = 160;
  intrinsics.height = 120;
  intrinsics.fx = 120.0f;
  intrinsics.fy = 120.0f;
  intrinsics.cx = static_cast<float>(intrinsics.width) * 0.5f;
  intrinsics.cy = static_cast<float>(intrinsics.height) * 0.5f;

  int depth_integrated_frames = 0;
  for (const voxblox::Transformation& T_G_C : T_G_C_frames) {
    for (const float wall_z_m : wall_layers_m) {
      const std::vector<float> depth_image_m = makeDepthImageForWallLayer(
          intrinsics, T_G_C, wall_z_m, wall_half_extent_m);
      if (depth_pipeline.integrateDepth(T_G_C, intrinsics, depth_image_m)) {
        ++depth_integrated_frames;
      }
    }
    depth_pipeline.updateEsdf();
  }

  std::cout << "\nDemo B (Depth path): integrated " << depth_integrated_frames
            << " synthetic depth frames (" << T_G_C_frames.size()
            << " poses x " << wall_layers_m.size() << " depth layers).\n";
  printQueries("Depth query results:", depth_pipeline, queries);

  return 0;
}
