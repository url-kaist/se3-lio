#include "SE3_LIO.h"

#include <memory>
#include <stdexcept>

namespace se3_lio::pipeline {

SE3_LIO::SE3_LIO(const SE3_LIO_Config &_config) : config_(_config) {
    // Eigen sizes its GEMM blocking from the cache sizes it reads via cpuid once
    // per process. On a hybrid CPU the answer depends on which core ran the first
    // product, and a different blocking sums in a different order, so one input
    // gave two bit-different trajectories. Pin the sizes.
    Eigen::setCpuCacheSizes(48 * 1024, 2 * 1024 * 1024, 36 * 1024 * 1024);

    state_predictor_.setIMUNoise(config_.gyr_noise, config_.acc_noise, config_.bg_noise,
                                 config_.ba_noise);
    state_predictor_.setLiDARNoise(config_.lidar_range_noise, config_.lidar_angle_noise);
    state_predictor_.setDeskewUncertainty(config_.deskew_uncertainty);
    state_predictor_.setGravityAlign(config_.gravity_align);
    state_predictor_.setVerbose(config_.verbose);

    se3_lio::ManageMapConfig manage_map_config;
    manage_map_config.resolution = config_.voxel_map_resolution;
    manage_map_config.max_layer = config_.voxel_map_max_layer;
    manage_map_config.layer_size = config_.voxel_map_layer_size;
    manage_map_config.max_point_size = config_.voxel_map_max_point_size;
    manage_map_config.plane_thres = config_.voxel_map_plane_thres;
    manage_map_config.map_sliding_en = config_.voxel_map_sliding_en;
    manage_map_config.sliding_thresh = config_.voxel_map_sliding_thresh;
    manage_map_config.half_map_size = config_.voxel_map_half_size;
    manage_map_config.point_uncertainty = config_.point_uncertainty;
    manage_map_config.keep_points = config_.voxel_map_keep_points;
    manage_map_config.verbose = config_.verbose;

    map_manager_ = std::make_shared<se3_lio::ManageMap>(manage_map_config);

    state_updater_ = se3_lio::StateUpdate(config_.max_iter);
    state_updater_.setManageMapConfig(manage_map_config);
    state_updater_.setMap(map_manager_);
    if (config_.vel_convention != "world" && config_.vel_convention != "local")
        throw std::invalid_argument("vel_convention must be world or local");
    state_updater_.setVelLocal(config_.vel_convention == "local");
}

void SE3_LIO::prepareClouds(Measurement &_measurement) {
    if (config_.map_downsample_resolution >= 0.0) {
        _measurement.map_lidar = _measurement.lidar;
        if (config_.map_downsample_resolution > 0.0)
            downsampleCloud(_measurement.map_lidar, config_.map_downsample_resolution);
        if (config_.point_uncertainty)
            state_predictor_.calculateUndistCloudCov(_measurement.map_lidar);
    }

    downsampleCloud(_measurement.lidar, config_.downsample_resolution);
    if (config_.point_uncertainty) state_predictor_.calculateUndistCloudCov(_measurement.lidar);
}

void SE3_LIO::updateMap(const Measurement &_measurement) {
    map_manager_->setState(state_);
    map_manager_->setMeasurement(config_.map_downsample_resolution >= 0.0 ? _measurement.map_lidar
                                                                          : _measurement.lidar);
    map_manager_->updateMap();
}

void SE3_LIO::estimatePose(MeasurementPtr &_measurement_ptr) {
    state_predictor_.setState(state_);
    state_predictor_.setMeasurement(_measurement_ptr);
    state_ = state_predictor_.predictState();
    state_predictor_.undistortCloud();

    if (!state_predictor_.isValid()) return;

    prepareClouds(*_measurement_ptr);

    state_updater_.setState(state_);
    state_updater_.setMeasurement(_measurement_ptr);
    state_ = state_updater_.updateState();

    updateMap(*_measurement_ptr);
}

void SE3_LIO::estimatePoseWithGPS_v2(MeasurementPtr &_measurement_ptr) {
    state_predictor_.setState(state_);
    state_predictor_.setMeasurement(_measurement_ptr);
    state_ = state_predictor_.predictState();
    state_predictor_.undistortCloud();

    if (!state_predictor_.isValid()) return;

    prepareClouds(*_measurement_ptr);

    state_updater_.setState(state_);
    state_updater_.setMeasurement(_measurement_ptr);
    state_ = state_updater_.updateState_v2();

    updateMap(*_measurement_ptr);
}

}  // namespace se3_lio::pipeline