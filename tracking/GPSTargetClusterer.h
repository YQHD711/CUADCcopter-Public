#pragma once

#include <vector>
#include "../yolodecet/yolo_tracker.h"
class GPSTargetClusterer {
public:
    struct Cluster {
        int id;
        double lat;           // running mean GPS
        double lon;
        cv::Rect avg_box;     // running mean bounding box (for CSRT init + X sorting)
        int sample_count;
        int frames_since_update;
        double body_x = 0.0;  // running mean body-frame position (m)
        double body_y = 0.0;
    };

    GPSTargetClusterer();

    // Per-frame update: convert detections to GPS, match to clusters
    void update(const std::vector<yoloout>& detections,
                double drone_lat, double drone_lon,
                float drone_alt_m,
                double drone_roll_rad, double drone_pitch_rad,
                double drone_yaw_rad);

    // Returns clusters with sample_count >= min_samples, sorted by avg_pixel_x
    std::vector<Cluster> getStableTargets() const;

    // Returns all clusters (including unstable)
    std::vector<Cluster> getAllClusters() const;

    void reset();

private:
    double cluster_radius_m_;
    int min_samples_;
    int max_targets_;
    int max_age_frames_;
    int next_id_ = 1;
    int frame_count_ = 0;
    std::vector<Cluster> clusters_;

    static double gpsDistanceMeters(double lat1, double lon1,
                                    double lat2, double lon2);
};
