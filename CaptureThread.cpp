// CaptureThread.cpp
#include "CaptureThread.h"
#include <chrono>
#include <iostream>
#include <stdexcept>

extern int actualWidth, actualHeight, actualFPS; 

CaptureThread::CaptureThread(int cameraIndex, const Config& config)
    : cameraIndex_(cameraIndex), config_(config), running_(false) {
    // 不再在这里做设备发现！
}

CaptureThread::~CaptureThread() {
    stop();
}

void CaptureThread::loadCalibrationData(const std::string& filename) {
    cv::FileStorage fs(filename, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("无法打开校准文件: " + filename);
    }
    fs["camera_matrix"] >> cameraMatrix_;
    fs["distortion_coefficients"] >> distCoeffs_;
    fs.release();
}

cv::Mat CaptureThread::undistortFrame(const cv::Mat& frame) {
    cv::Mat undistorted;
    cv::undistort(frame, undistorted, cameraMatrix_, distCoeffs_);
    return undistorted;
}

void CaptureThread::start() {
    if (running_.exchange(true)) return;

    try {
        if (!config_.calibrationFile.empty()) {
            loadCalibrationData(config_.calibrationFile);
        }

        cap_.open(cameraIndex_ + cv::CAP_DSHOW);/// CAP_DSHOW
        if (!cap_.isOpened()) {
            throw std::runtime_error("无法打开摄像头索引: " + std::to_string(cameraIndex_));
        }

        std::cout << "后端: " << cap_.getBackendName() << std::endl;

        if (config_.useMjpg) {
            cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        }
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, config_.width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.height);
        cap_.set(cv::CAP_PROP_FPS, config_.fps);

        int w = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
        int h = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
        int fps = static_cast<int>(cap_.get(cv::CAP_PROP_FPS));

        if (w != config_.width || h != config_.height) {
            std::cerr << "警告：分辨率设置失败，实际: " << w << "x" << h << std::endl;
        }
        else {
            std::cout << "分辨率设置成功: " << w << "x" << h << std::endl;
        }
        actualWidth=w;
        actualHeight=h;
        thread_ = std::thread(&CaptureThread::run, this);
    }
    catch (...) {
        running_ = false;
        cap_.release();
        throw;
    }
}

void CaptureThread::stop() {
    if (running_.exchange(false)) {
        if (thread_.joinable()) thread_.join();
        cap_.release();
    }
}

bool CaptureThread::isRunning() const {
    return running_.load();
}

double CaptureThread::getCaptureFPS() const {
    return capture_fps_.load();
}

void CaptureThread::run() {
    cv::Mat frame;
    int frameCount = 0;
    auto startTime = std::chrono::steady_clock::now();

    while (running_) {
        cap_ >> frame;
        if (frame.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        if (config_.undistort && !cameraMatrix_.empty()) {
            frame = undistortFrame(frame);
        }

        // 👇 保留你原来的共享方式
        frameDispatcher.updateFrame(std::move(frame));

        frameCount++;
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - startTime).count() >= 1.0) {
            capture_fps_.store(static_cast<double>(frameCount) /
                std::chrono::duration<double>(now - startTime).count());
            frameCount = 0;
            startTime = now;
        }
    }
}