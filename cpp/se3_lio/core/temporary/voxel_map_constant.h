// SPDX-License-Identifier: GPL-2.0-only
//
// Adapted from HKU-MARS VoxelMap (https://github.com/hku-mars/VoxelMap),
// Copyright (C) the VoxelMap authors, licensed under GPL-2.0.
// This file inherits the GPL-2.0 license of its origin.

#ifndef VOXEL_MAP_CONSTANT_H
#define VOXEL_MAP_CONSTANT_H

#include <Eigen/Dense>
#include <unordered_map>
#include <vector>

#include "core/temporary/voxel_map_util.h"  // VOXEL_LOC

// Voxel map of the constant-weight mode (point_uncertainty = false). Points carry
// no covariance, so a plane is fit from running sums and the points are not stored.
namespace constant_weight {

struct Plane;

// a point to plane matching structure
typedef struct ptpl {
    Eigen::Vector3d point;
    Eigen::Vector3d point_world;
    Eigen::Vector3d normal;
    Eigen::Vector3d center;
    double d;
    int layer;
} ptpl;

// Registration source point (the map is the target): body and world coords only.
typedef struct SourcePoint {
    Eigen::Vector3d point;
    Eigen::Vector3d point_world;

    SourcePoint() {}
    SourcePoint(const Eigen::Vector3d &_point, const Eigen::Vector3d &_point_world)
        : point(_point), point_world(_point_world) {}
} SourcePoint;

using MapPoint = Eigen::Vector3d;

typedef struct Plane {
    Eigen::Vector3d center;
    Eigen::Vector3d normal;
    Eigen::Matrix3d covariance;
    float radius = 0;
    float min_eigen_value = 1;
    float d = 0;
    int points_size = 0;

    bool is_plane = false;
    bool update_enable = true;

} Plane;

class OctoTree {
public:
    // Points are kept only until the node is initialised (the split needs them);
    // after that the plane is refit from the running sums alone. With keep_points_ the
    // leaves keep them.
    std::vector<MapPoint> temp_points_;
    Plane *plane_ptr_;
    int max_layer_;
    int layer_;
    int octo_state_;  // 0 is end of tree, 1 is not
    OctoTree *leaves_[8];
    double voxel_center_[3];  // x, y, z
    std::vector<int> layer_point_size_;
    float quater_length_;
    float planer_threshold_;
    int max_plane_update_threshold_;
    int update_size_threshold_;
    int new_points_num_;
    int max_points_size_;
    bool init_octo_;
    bool update_enable_;
    bool keep_points_ = false;  // leaves hold their points for ManageMap::exportMap
    // Running sums about voxel_center_: count, sum, sum of outer products.
    int n_;
    Eigen::Vector3d sum_;
    Eigen::Matrix3d sum2_;
    OctoTree(int max_layer,
             int layer,
             std::vector<int> layer_point_size,
             int max_point_size,
             float planer_threshold)
        : max_layer_(max_layer),
          layer_(layer),
          layer_point_size_(layer_point_size),
          max_points_size_(max_point_size),
          planer_threshold_(planer_threshold) {
        octo_state_ = 0;
        new_points_num_ = 0;
        n_ = 0;
        sum_.setZero();
        sum2_.setZero();
        // when new points num > 5, do a update
        update_size_threshold_ = 5;
        init_octo_ = false;
        update_enable_ = true;
        max_plane_update_threshold_ = layer_point_size_[layer_];  // 이 수를 넘으면 plane update
        for (int i = 0; i < 8; i++) {
            leaves_[i] = nullptr;
        }
        plane_ptr_ = new Plane;
    }

    ~OctoTree() {
        for (int i = 0; i < 8; i++) {
            delete leaves_[i];
        }
        delete plane_ptr_;
    }

    // Running sums about the voxel centre. Centring keeps the values inside one
    // voxel, so sum2/n - mean*mean' does not cancel away its significant digits
    // the way world coordinates hundreds of metres from the origin would.
    void accumulate(const MapPoint &p) {
        Eigen::Vector3d d = p - Eigen::Vector3d(voxel_center_[0], voxel_center_[1], voxel_center_[2]);
        n_++;
        sum_ += d;
        sum2_ += d * d.transpose();
    }

    // Before the node initialises, keep the point itself too: the split hands each
    // one to a child. Freed once the node is initialised.
    void buffer_point(const MapPoint &p) {
        accumulate(p);
        temp_points_.push_back(p);
        new_points_num_++;
    }

    // Plane check and parameters straight from the running sums, O(1).
    void fit_plane(Plane *plane) {
        Eigen::Vector3d c(voxel_center_[0], voxel_center_[1], voxel_center_[2]);
        Eigen::Vector3d mean = sum_ / n_;
        plane->points_size = n_;
        plane->center = c + mean;
        plane->covariance = sum2_ / n_ - mean * mean.transpose();
        plane->radius = 0;

        Eigen::EigenSolver<Eigen::Matrix3d> es(plane->covariance);
        Eigen::Matrix3cd evecs = es.eigenvectors();
        Eigen::Vector3cd evals = es.eigenvalues();
        Eigen::Vector3d evalsReal;
        evalsReal = evals.real();
        Eigen::Matrix3f::Index evalsMin, evalsMax;
        evalsReal.rowwise().sum().minCoeff(&evalsMin);
        evalsReal.rowwise().sum().maxCoeff(&evalsMax);

        plane->normal << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
            evecs.real()(2, evalsMin);
        plane->min_eigen_value = evalsReal(evalsMin);
        plane->radius = sqrt(evalsReal(evalsMax));
        plane->d = -(plane->normal(0) * plane->center(0) + plane->normal(1) * plane->center(1) +
                     plane->normal(2) * plane->center(2));
        plane->is_plane = evalsReal(evalsMin) < planer_threshold_;

    }

    void init_octo_tree() {
        if (temp_points_.size() > max_plane_update_threshold_) {
            fit_plane(plane_ptr_);
            if (plane_ptr_->is_plane == true) {
                octo_state_ = 0;
                if (n_ > max_points_size_) {
                    update_enable_ = false;
                }
            } else {
                octo_state_ = 1;
                cut_octo_tree();
            }
            init_octo_ = true;
            new_points_num_ = 0;
            if (!(keep_points_ && octo_state_ == 0)) std::vector<MapPoint>().swap(temp_points_);
        }
    }

    void cut_octo_tree() {
        if (layer_ >= max_layer_) {
            octo_state_ = 0;
            return;
        }
        for (size_t i = 0; i < temp_points_.size(); i++) {
            int xyz[3] = {0, 0, 0};
            if (temp_points_[i][0] > voxel_center_[0]) {
                xyz[0] = 1;
            }
            if (temp_points_[i][1] > voxel_center_[1]) {
                xyz[1] = 1;
            }
            if (temp_points_[i][2] > voxel_center_[2]) {
                xyz[2] = 1;
            }
            int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
            if (leaves_[leafnum] == nullptr) {
                leaves_[leafnum] = new OctoTree(max_layer_, layer_ + 1, layer_point_size_,
                                                max_points_size_, planer_threshold_);
                leaves_[leafnum]->voxel_center_[0] =
                    voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
                leaves_[leafnum]->voxel_center_[1] =
                    voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
                leaves_[leafnum]->voxel_center_[2] =
                    voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
                leaves_[leafnum]->quater_length_ = quater_length_ / 2;
                leaves_[leafnum]->keep_points_ = keep_points_;
            }
            leaves_[leafnum]->buffer_point(temp_points_[i]);
        }

        for (uint i = 0; i < 8; i++) {
            if (leaves_[i] != nullptr) {
                if (leaves_[i]->temp_points_.size() > leaves_[i]->max_plane_update_threshold_) {
                    leaves_[i]->fit_plane(leaves_[i]->plane_ptr_);

                    if (leaves_[i]->plane_ptr_->is_plane) {
                        leaves_[i]->octo_state_ = 0;
                    } else {
                        leaves_[i]->octo_state_ = 1;
                        leaves_[i]->cut_octo_tree();
                    }

                    leaves_[i]->init_octo_ = true;
                    leaves_[i]->new_points_num_ = 0;
                    if (!(keep_points_ && leaves_[i]->octo_state_ == 0))
                        std::vector<MapPoint>().swap(leaves_[i]->temp_points_);
                }
            }
        }
    }

    // initialised node that holds a plane, or a non-planar leaf at the last layer:
    // fold the point into the running sums and refit every update_size_threshold_ points
    void update_leaf(const MapPoint &pv) {
        if (!update_enable_) return;
        accumulate(pv);
        if (keep_points_) temp_points_.push_back(pv);
        new_points_num_++;
        if (new_points_num_ > update_size_threshold_) {
            fit_plane(plane_ptr_);
            new_points_num_ = 0;
        }
        if (n_ >= max_points_size_) {
            update_enable_ = false;
            plane_ptr_->update_enable = false;
        }
    }

    void UpdateOctoTree(const MapPoint &pv) {
        if (!init_octo_) {
            buffer_point(pv);
            if (temp_points_.size() > max_plane_update_threshold_) {
                init_octo_tree();
            }
        } else {
            if (plane_ptr_->is_plane) {
                update_leaf(pv);
            } else {
                if (layer_ < max_layer_) {
                    int xyz[3] = {0, 0, 0};
                    if (pv[0] > voxel_center_[0]) {
                        xyz[0] = 1;
                    }
                    if (pv[1] > voxel_center_[1]) {
                        xyz[1] = 1;
                    }
                    if (pv[2] > voxel_center_[2]) {
                        xyz[2] = 1;
                    }
                    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

                    if (leaves_[leafnum] != nullptr) {
                        leaves_[leafnum]->UpdateOctoTree(pv);
                    } else {
                        leaves_[leafnum] = new OctoTree(max_layer_, layer_ + 1, layer_point_size_,
                                                        max_points_size_, planer_threshold_);
                        leaves_[leafnum]->layer_point_size_ = layer_point_size_;
                        leaves_[leafnum]->voxel_center_[0] =
                            voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
                        leaves_[leafnum]->voxel_center_[1] =
                            voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
                        leaves_[leafnum]->voxel_center_[2] =
                            voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
                        leaves_[leafnum]->quater_length_ = quater_length_ / 2;
                        leaves_[leafnum]->keep_points_ = keep_points_;
                        leaves_[leafnum]->UpdateOctoTree(pv);
                    }
                } else {
                    update_leaf(pv);
                }
            }
        }
    }
};

void buildVoxelMap(const std::vector<MapPoint> &input_points,
                   const float voxel_size,
                   const int max_layer,
                   const std::vector<int> &layer_point_size,
                   const int max_points_size,
                   const float planer_threshold,
                   const bool keep_points,
                   std::unordered_map<VOXEL_LOC, OctoTree *> &feat_map);

void updateVoxelMapOMP(const std::vector<MapPoint> &input_points,
                       const float voxel_size,
                       const int max_layer,
                       const std::vector<int> &layer_point_size,
                       const int max_points_size,
                       const float planer_threshold,
                       const bool keep_points,
                       std::unordered_map<VOXEL_LOC, OctoTree *> &feat_map);

void build_single_residual(const SourcePoint &pv,
                           const OctoTree *current_octo,
                           const int current_layer,
                           const int max_layer,
                           bool &is_sucess,
                           double &best_dis,
                           ptpl &single_ptpl);

void BuildResidualListOMP(const std::unordered_map<VOXEL_LOC, OctoTree *> &voxel_map,
                          const double voxel_size,
                          const int max_layer,
                          const std::vector<SourcePoint> &pv_list,
                          std::vector<ptpl> &ptpl_list,
                          std::vector<Eigen::Vector3d> &non_match);

}  // namespace constant_weight

#endif  // VOXEL_MAP_CONSTANT_H
