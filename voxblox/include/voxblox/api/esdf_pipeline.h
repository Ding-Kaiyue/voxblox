#ifndef VOXBLOX_API_ESDF_PIPELINE_H_
#define VOXBLOX_API_ESDF_PIPELINE_H_

#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Core>

#include "voxblox/core/esdf_map.h"
#include "voxblox/core/tsdf_map.h"
#include "voxblox/integrator/esdf_integrator.h"
#include "voxblox/integrator/tsdf_integrator.h"

namespace voxblox {

class EsdfPipeline {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    struct CameraIntrinsics {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        int width = 0;
        int height = 0;
        float fx = 0.0f;
        float fy = 0.0f;
        float cx = 0.0f;
        float cy = 0.0f;
    };

    struct Config {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        TsdfMap::Config tsdf_map_config;
        EsdfMap::Config esdf_map_config;
        TsdfIntegratorBase::Config tsdf_integrator_config;
        EsdfIntegrator::Config esdf_integrator_config;
        TsdfIntegratorType tsdf_integrator_type = TsdfIntegratorType::kFast;
        bool clear_updated_flag_on_esdf_update = true;
    };

    EsdfPipeline();
    explicit EsdfPipeline(const Config& config);

    bool integrateDepth(const Transformation& T_G_C,
                        const CameraIntrinsics& intrinsics,
                        const std::vector<float>& depth_image_m);

    bool integrateDepth(const Transformation& T_G_C,
                        const CameraIntrinsics& intrinsics,
                        const std::vector<uint16_t>& depth_image,
                        float depth_scale_m);

    // Public for minimal demos and direct testing.
    bool integratePointcloud(const Transformation& T_G_C,
                            const Pointcloud& points_C);

    void updateEsdf();
    void clear();

    bool getDistance(const Eigen::Vector3d& position,
                    double* distance,
                    bool interpolate = true) const;

    bool getGradient(const Eigen::Vector3d& position,
                    Eigen::Vector3d* gradient,
                    bool interpolate = true) const;

    bool getDistanceAndGradient(const Eigen::Vector3d& position,
                                double* distance,
                                Eigen::Vector3d* gradient,
                                bool interpolate = true) const;

    bool isObserved(const Eigen::Vector3d& position) const;

    TsdfMap* getTsdfMapPtr() { return &tsdf_map_; }
    const TsdfMap* getTsdfMapPtr() const { return &tsdf_map_; }

    EsdfMap* getEsdfMapPtr() { return &esdf_map_; }
    const EsdfMap* getEsdfMapPtr() const { return &esdf_map_; }

private:
    bool validateIntrinsicsAndDepthSize(const CameraIntrinsics& intrinsics,
                                        size_t depth_size) const;

    Config config_;
    TsdfMap tsdf_map_;
    EsdfMap esdf_map_;
    TsdfIntegratorBase::Ptr tsdf_integrator_;
    EsdfIntegrator esdf_integrator_;
};

}  // namespace voxblox

#endif  // VOXBLOX_API_ESDF_PIPELINE_H_