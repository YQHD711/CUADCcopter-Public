#include "ThreadSafeTrackerManager.h"
#include <iostream>
#include <opencv2/tracking.hpp>

namespace {

float calculateIOU(const cv::Rect2d& rect1, const cv::Rect2d& rect2) {
    double intersection_area = (rect1 & rect2).area();
    double union_area = rect1.area() + rect2.area() - intersection_area;
    if (union_area <= 0) return 0.0f;
    return static_cast<float>(intersection_area / union_area);
}

} // anonymous namespace

ThreadSafeTrackerManager::ThreadSafeTrackerManager()
    : is_tracking(false),
      stop_requested(false),
      new_frame_available(false),
      tracking_success(false),
      init_success(false),
      lost_count(0),
      max_lost_frames(90) {
    tracker_thread = std::thread(&ThreadSafeTrackerManager::trackerLoop, this);
}

ThreadSafeTrackerManager::~ThreadSafeTrackerManager() {
    stop();
    if (tracker_thread.joinable()) {
        tracker_thread.join();
    }
}

bool ThreadSafeTrackerManager::init(const TrackedObject& target, const cv::Mat& frame) {
    std::lock_guard<std::mutex> lock(data_mutex);
    try {
        cv::TrackerCSRT::Params params;
        params.scale_sigma_factor = 0.125;
        params.scale_step = 1.02;
        params.scale_model_max_area = 512.0f;
        params.number_of_scales = 7;
        params.scale_lr = 0.025;
        params.padding = 3.5;

        tracker = cv::TrackerCSRT::create(params);
        current_bbox = cv::Rect2d(target.box.x, target.box.y,
            target.box.width, target.box.height);
        target_class_id = target.classId;
        tracker->init(frame, current_bbox);

        latest_bbox = current_bbox;
        tracking_success = true;
        is_tracking.store(true);
        init_success = true;
        lost_count = 0;
        std::cout << "Tracker init target ID=" << target_class_id << "\n";
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "Tracker init exception: " << e.what() << std::endl;
        is_tracking.store(false);
        init_success = false;
        return false;
    }
    catch (...) {
        std::cerr << "Tracker init unknown exception" << std::endl;
        is_tracking.store(false);
        init_success = false;
        return false;
    }
}

void ThreadSafeTrackerManager::updateFrame(const cv::Mat& frame, const std::vector<TrackedObject>& detections) {
    if (!is_tracking.load()) return;
    std::lock_guard<std::mutex> lock(data_mutex);
    frame.copyTo(current_frame);
    current_detections = detections;
    new_frame_available = true;
    frame_cv.notify_one();
}

bool ThreadSafeTrackerManager::getTrackingResult(cv::Rect2d& bbox) {
    std::lock_guard<std::mutex> lock(data_mutex);
    if (tracking_success) {
        bbox = latest_bbox;
        return true;
    }
    return false;
}

bool ThreadSafeTrackerManager::isTracking() const { return is_tracking.load(); }
bool ThreadSafeTrackerManager::isInitialized() const { return init_success; }

void ThreadSafeTrackerManager::stop() {
    stop_requested.store(true);
    is_tracking.store(false);
    frame_cv.notify_all();
}

int ThreadSafeTrackerManager::getTargetClassId() const { return target_class_id; }

void ThreadSafeTrackerManager::trackerLoop() {
    while (!stop_requested.load()) {
        cv::Mat frame;
        std::vector<TrackedObject> detections;
        {
            std::unique_lock<std::mutex> lock(data_mutex);
            frame_cv.wait_for(lock, std::chrono::milliseconds(100),
                [this]() { return new_frame_available || stop_requested.load(); });
            if (stop_requested.load()) break;
            if (!new_frame_available || !is_tracking.load()) continue;
            frame = current_frame.clone();
            detections = current_detections;
            new_frame_available = false;
        }

        if (frame.empty()) continue;

        // Initialize from last known position as fallback for IOU matching
        cv::Rect new_bbox;
        {
            std::lock_guard<std::mutex> lock(data_mutex);
            new_bbox = cv::Rect(static_cast<int>(latest_bbox.x), static_cast<int>(latest_bbox.y),
                                static_cast<int>(latest_bbox.width), static_cast<int>(latest_bbox.height));
        }
        bool success = false;

        try { success = tracker->update(frame, new_bbox); }
        catch (const std::exception& e) {
            std::cerr << "Tracker update exception: " << e.what() << std::endl;
            success = false;
        }
        catch (...) {
            std::cerr << "Tracker update unknown exception" << std::endl;
            success = false;
        }

        if (!success) {
            lost_count++;
            std::cout << "Tracker update failed, lost: " << lost_count << "\n";
            if (lost_count >= max_lost_frames / 2) {
                bool has_match = false;
                float max_iou = 0.3f;
                TrackedObject best_match;
                for (const auto& det : detections) {
                    cv::Rect2d det_rect(det.box.x, det.box.y, det.box.width, det.box.height);
                    float iou = calculateIOU(new_bbox, det_rect);
                    if (iou > max_iou) { max_iou = iou; best_match = det; has_match = true; }
                }
                if (has_match) {
                    if (max_iou < 0.6f) {
                        std::cout << "Tracker drift detected, re-init\n";
                        try {
                            std::lock_guard<std::mutex> lock(data_mutex);
                            tracker->init(frame, cv::Rect2d(best_match.box.x, best_match.box.y,
                                best_match.box.width, best_match.box.height));
                            new_bbox = cv::Rect2d(best_match.box.x, best_match.box.y,
                                best_match.box.width, best_match.box.height);
                            latest_bbox = new_bbox;
                            tracking_success = true;
                            lost_count = 0;
                        }
                        catch (...) { is_tracking.store(false); continue; }
                    }
                    else { lost_count = 0; }
                }
            }
            if (lost_count >= max_lost_frames) {
                is_tracking.store(false);
                std::cout << "Target lost, stop tracking\n";
                std::lock_guard<std::mutex> lock(data_mutex);
                tracking_success = false;
                continue;
            }
        }
        else {
            bool has_match = false;
            float max_iou = 0.3f;
            TrackedObject best_match;
            for (const auto& det : detections) {
                cv::Rect2d det_rect(det.box.x, det.box.y, det.box.width, det.box.height);
                float iou = calculateIOU(new_bbox, det_rect);
                if (iou > max_iou) { max_iou = iou; best_match = det; has_match = true; }
            }
            if (has_match) {
                if (max_iou < 0.6f) {
                    std::cout << "Tracker drift detected, re-init\n";
                    try {
                        std::lock_guard<std::mutex> lock(data_mutex);
                        tracker->init(frame, cv::Rect2d(best_match.box.x, best_match.box.y,
                            best_match.box.width, best_match.box.height));
                        new_bbox = cv::Rect2d(best_match.box.x, best_match.box.y,
                            best_match.box.width, best_match.box.height);
                    }
                    catch (...) { is_tracking.store(false); continue; }
                }
                else { lost_count = 0; }
            }
            else {
                lost_count++;
                std::cout << "No YOLO match, lost: " << lost_count << "\n";
                if (lost_count >= max_lost_frames) {
                    is_tracking.store(false);
                    std::cout << "Target lost, stop tracking\n";
                    std::lock_guard<std::mutex> lock(data_mutex);
                    tracking_success = false;
                    continue;
                }
            }
            {
                std::lock_guard<std::mutex> lock(data_mutex);
                latest_bbox = new_bbox;
                tracking_success = true;
            }
        }
    }
}
