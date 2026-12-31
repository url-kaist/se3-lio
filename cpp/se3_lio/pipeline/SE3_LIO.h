#pragma once

// C++ standard libraries
#include <Eigen/Core>

#include <memory>
#include <string>
#include <vector>

// Common
#include "common/data_type.h"
#include "common/utils.h"

// Core
#include "core/map_management.h"
#include "core/state_predict.h"
#include "core/state_update.h"

namespace se3_lio::pipeline {

struct SE3_LIO_Config {
    double acc_noise = 0.1;
    double gyr_noise = 0.1;
    double bg_noise = 0.0001;
    double ba_noise = 0.0001;

    // Start with the world z axis up (x = IMU x on the horizon) instead of in the first
    // IMU frame.
    bool gravity_align = false;
    // Error convention of the velocity state, "world" or "local" (see boxplus in lie.h).
    std::string vel_convention = "world";

    double lidar_range_noise = 0.02;
    double lidar_angle_noise = 0.15;

    // true: every point carries a covariance, which weights its residual, gates its
    // match and builds the plane covariance (the method of the paper).
    // false: constant residual weight, range-based gate, planes from running sums.
    bool point_uncertainty = true;
    // Add the motion-correction uncertainty (UAMC) to the point covariance. Read
    // only when point_uncertainty is true.
    bool deskew_uncertainty = true;

    double downsample_resolution = 0.5;
    // Resolution the scan is downsampled to before it enters the map. Negative:
    // the map gets the registration scan. 0: full density.
    double map_downsample_resolution = -1.0;

    int max_iter = 4;

    double voxel_map_resolution = 1.0;
    int voxel_map_max_layer = 2;
    std::vector<int> voxel_map_layer_size = {5, 5, 5, 5, 5};
    int voxel_map_max_point_size = 1000;
    float voxel_map_plane_thres = 0.01;

    bool voxel_map_sliding_en = false;
    double voxel_map_sliding_thresh = 8.0;
    int voxel_map_half_size = 50;
    // Voxels keep their points for exportMap(). Uses more memory, same odometry.
    bool voxel_map_keep_points = false;

    bool verbose = false;
};

class SE3_LIO {
public:
    explicit SE3_LIO(const SE3_LIO_Config &_config);
    SE3_LIO() : config_(){};

    void estimatePose(MeasurementPtr &_measurement_ptr);
    void estimatePoseWithGPS_v2(MeasurementPtr &_measurement_ptr);

    State getState() const { return state_; }

    // IMU/gravity initialisation done: poses are estimated, not the init state.
    bool isInitialized() const { return state_predictor_.isInitialized(); }

    std::vector<Eigen::Vector3d> exportMap() const { return map_manager_->exportMap(); }

    size_t getMapSize() const { return map_manager_ ? map_manager_->mapSize() : 0; }

private:
    // Downsample the deskewed scan for the registration and for the map, and
    // compute the point covariances when point_uncertainty is on.
    void prepareClouds(Measurement &_measurement);
    void updateMap(const Measurement &_measurement);

    SE3_LIO_Config config_;

    MeasurementPtr meas_;
    State state_;

    se3_lio::StatePredict state_predictor_;
    se3_lio::StateUpdate state_updater_;
    std::shared_ptr<se3_lio::ManageMap> map_manager_;
};

}  // namespace se3_lio::pipeline