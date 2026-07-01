// CaptureThread.h
#pragma once

#include <thread>
#include <atomic>
#include <string>
#include <opencv2/opencv.hpp>
#include "FrameDispatcher.h"


class CaptureThread {
public:
    struct Config {
        int width = 1920;
        int height = 1080;
        int fps = 60;
        bool useMjpg = true;
        bool undistort = false;
        std::string calibrationFile = "camera_calibration.yaml";
    };

    explicit CaptureThread(int cameraIndex, const Config& config = {});
    ~CaptureThread();

    void start();
    void stop();
    bool isRunning() const;
    double getCaptureFPS() const;

private:
    void run();
    void loadCalibrationData(const std::string& filename);
    cv::Mat undistortFrame(const cv::Mat& frame);

    int cameraIndex_;
    Config config_;

    cv::VideoCapture cap_;
    cv::Mat cameraMatrix_;
    cv::Mat distCoeffs_;

    std::thread thread_;
    std::atomic<bool> running_{ false };
    std::atomic<double> capture_fps_{ 0.0 };
};