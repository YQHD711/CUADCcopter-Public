// MissionScheduler.h
#pragma once
#ifndef MISSION_SCHEDULER_H
#define MISSION_SCHEDULER_H

#include <atomic>
#include <mutex>
#include <thread>
#include "MavlinkProtocolHandler.h"
#include "CaptureThread.h"
#include "yolodecet/yolo_tracker.h"
#include "MotionController.h"
#include <memory>
#include "ConfigManager.h"

using namespace cv;
using namespace std;

bool try_get_latest_image(Mat& latest_image);
class SerialPortHandler;

// Global time stored as nanoseconds
static std::atomic<std::chrono::nanoseconds::rep> global_time_ns;

// Mission state enum
enum class MissionState {
    WaitingForInitialization,
    TakingOff,
    EnteringMission1,
    Mission1InProgress,
    EnteringMission2,
    Mission2InProgress,
    ReturningHome
};


class MissionScheduler {
public:
    explicit MissionScheduler(std::shared_ptr<MavlinkProtocolHandler> mavlinkHandler);
    ~MissionScheduler();

    void start();
    void stop();
    MissionState getCurrentState() const;

private:
    const AppConfig& cfg_;
    int excluded_target_id_;
    bool data_stream_requested_ = true;

    void runScheduler();
    void handleWaitingState();
    void handleTakeoffState();
    void handleMission1State();
    void handleManualObserve();   // 测试用: 手动飞行、仅检测+输出
    void flyToAndWaitArrival(double target_lat_deg, double target_lon_deg,
        double altitude_m, double distance_threshold_m);

    std::shared_ptr<MavlinkProtocolHandler> mavlink_handler_;
    std::thread scheduler_thread_;
    std::atomic<bool> running_{ false };
    std::atomic<MissionState> current_state_{ MissionState::WaitingForInitialization };

    vector<yoloout> latest_frame_;
    mutable std::mutex frame_mutex_;
    bool new_frame_available_{ false };
    std::unique_ptr<MotionController> motion_ctrl_;
};

#endif // MISSION_SCHEDULER_H