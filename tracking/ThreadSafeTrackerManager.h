#pragma once
#include "TrackedObject.h"
#include <opencv2/tracking.hpp>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <vector>

class ThreadSafeTrackerManager {
public:
    ThreadSafeTrackerManager();
    ~ThreadSafeTrackerManager();

    bool init(const TrackedObject& target, const cv::Mat& frame);
    void updateFrame(const cv::Mat& frame, const std::vector<TrackedObject>& detections);
    bool getTrackingResult(cv::Rect2d& bbox);

    bool isTracking() const;
    bool isInitialized() const;
    void stop();
    int getTargetClassId() const;

private:
    cv::Ptr<cv::Tracker> tracker;
    cv::Rect2d current_bbox;
    int target_class_id;
    int lost_count;
    int max_lost_frames;

    std::atomic<bool> is_tracking;
    std::atomic<bool> stop_requested;
    std::thread tracker_thread;
    std::mutex data_mutex;
    std::condition_variable frame_cv;

    cv::Mat current_frame;
    std::vector<TrackedObject> current_detections;
    bool new_frame_available;
    cv::Rect2d latest_bbox;
    bool tracking_success;
    bool init_success;

    void trackerLoop();
};
