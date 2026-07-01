#include "GPSTargetClusterer.h"
#include "../ConfigManager.h"
#define GEOGRAPHICLIB_SHARED_LIB 1
#include <GeographicLib/Geodesic.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

GPSTargetClusterer::GPSTargetClusterer() {
    const auto& cfg = ConfigManager::getInstance().getConfig();
    const auto& cam = cfg.camera;
    const auto& trk = cfg.tracking;

    cluster_radius_m_ = trk.cluster_radius_m;
    min_samples_     = trk.min_samples;
    max_targets_     = trk.max_targets;
    max_age_frames_  = trk.max_age_frames;

    // Initialize camera intrinsics from config
    cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) <<
        cam.fx, 0.0, cam.cx,
        0.0, cam.fy, cam.cy,
        0.0, 0.0, 1.0);
    cv::Mat distCoeffs(cam.dist_coeffs.size(), 1, CV_64F);
    for (size_t i = 0; i < cam.dist_coeffs.size(); ++i)
        distCoeffs.at<double>(i) = cam.dist_coeffs[i];
    converter_.setCameraIntrinsics(cameraMatrix, distCoeffs);

    // Initialize camera extrinsics (mount offset + angles) from config
    converter_.setCameraExtrinsics(
        cam.mount_roll  * CV_PI / 180.0,
        cam.mount_pitch * CV_PI / 180.0,
        cam.mount_yaw   * CV_PI / 180.0,
        cam.tx, cam.ty, cam.tz);
}

void GPSTargetClusterer::update(const std::vector<yoloout>& detections,
                                double drone_lat, double drone_lon,
                                float drone_alt_m,
                                double drone_roll_rad, double drone_pitch_rad,
                                double drone_yaw_rad) {
    frame_count_++;

    // Collect boxes and class IDs from "toudan" detections
    std::vector<cv::Rect> boxes;
    std::vector<int> classIds;
    for (const auto& det : detections) {
        if (det.name == "toudan") {
            boxes.push_back(det.box);
            classIds.push_back(det.classId);
        }
    }
    if (boxes.empty()) {
        // Age all clusters
        for (auto& c : clusters_) {
            c.frames_since_update++;
        }
        // Remove stale
        clusters_.erase(
            std::remove_if(clusters_.begin(), clusters_.end(),
                [this](const Cluster& c) {
                    return c.frames_since_update > max_age_frames_;
                }),
            clusters_.end());
        return;
    }

    // Convert pixel detections to GPS
    auto targets = converter_.convertDetectionsToGPS(
        boxes, classIds, drone_lat, drone_lon, drone_alt_m,
        drone_roll_rad, drone_pitch_rad, drone_yaw_rad);

    // Match each detection to nearest existing cluster
    for (const auto& t : targets) {
        int best_idx = -1;
        double best_dist = cluster_radius_m_;

        for (int i = 0; i < static_cast<int>(clusters_.size()); ++i) {
            double d = gpsDistanceMeters(t.lat, t.lon,
                clusters_[i].lat, clusters_[i].lon);
            if (d < best_dist) {
                best_dist = d;
                best_idx = i;
            }
        }

        if (best_idx >= 0) {
            // Update existing cluster with running mean
            auto& c = clusters_[best_idx];
            double n = static_cast<double>(c.sample_count);
            c.lat = (c.lat * n + t.lat) / (n + 1.0);
            c.lon = (c.lon * n + t.lon) / (n + 1.0);
            c.body_x = (c.body_x * n + t.body_x) / (n + 1.0);
            c.body_y = (c.body_y * n + t.body_y) / (n + 1.0);
            c.avg_box.x = static_cast<int>((c.avg_box.x * n + t.box.x) / (n + 1.0));
            c.avg_box.y = static_cast<int>((c.avg_box.y * n + t.box.y) / (n + 1.0));
            c.avg_box.width  = static_cast<int>((c.avg_box.width  * n + t.box.width)  / (n + 1.0));
            c.avg_box.height = static_cast<int>((c.avg_box.height * n + t.box.height) / (n + 1.0));
            c.sample_count++;
            c.frames_since_update = 0;
        }
        else if (static_cast<int>(clusters_.size()) < max_targets_) {
            // Create new cluster
            Cluster c;
            c.id = next_id_++;
            c.lat = t.lat;
            c.lon = t.lon;
            c.body_x = t.body_x;
            c.body_y = t.body_y;
            c.avg_box = t.box;
            c.sample_count = 1;
            c.frames_since_update = 0;
            clusters_.push_back(c);
        }
        // else: detection too far from any cluster and max_targets reached — discard
    }

    // Age all clusters
    for (auto& c : clusters_) {
        c.frames_since_update++;
    }

    // Remove stale clusters
    clusters_.erase(
        std::remove_if(clusters_.begin(), clusters_.end(),
            [this](const Cluster& c) {
                return c.frames_since_update > max_age_frames_;
            }),
        clusters_.end());

    // Output body-frame positions for all active clusters
    if (!clusters_.empty()) {
        for (const auto& c : clusters_) {
            std::cout << "[F:" << frame_count_ << "] C" << c.id
                      << " body_x=" << std::fixed << std::setprecision(2) << c.body_x
                      << " body_y=" << c.body_y << std::endl;
        }
    }
}

std::vector<GPSTargetClusterer::Cluster> GPSTargetClusterer::getStableTargets() const {
    std::vector<Cluster> stable;
    for (const auto& c : clusters_) {
        if (c.sample_count >= min_samples_) {
            stable.push_back(c);
        }
    }
    // Sort by average box center X: left to right on screen
    std::sort(stable.begin(), stable.end(),
        [](const Cluster& a, const Cluster& b) {
            double cx_a = a.avg_box.x + a.avg_box.width / 2.0;
            double cx_b = b.avg_box.x + b.avg_box.width / 2.0;
            return cx_a < cx_b;
        });
    return stable;
}

std::vector<GPSTargetClusterer::Cluster> GPSTargetClusterer::getAllClusters() const {
    return clusters_;
}

void GPSTargetClusterer::reset() {
    clusters_.clear();
    next_id_ = 1;
}

double GPSTargetClusterer::gpsDistanceMeters(double lat1, double lon1,
                                              double lat2, double lon2) {
    double s12;
    GeographicLib::Geodesic::WGS84().Inverse(lat1, lon1, lat2, lon2, s12);
    return s12;
}
