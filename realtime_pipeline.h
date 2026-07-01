// realtime_pipeline.h
#pragma once

#include <vector>
#include <memory>
#include <thread>
#include <opencv2/opencv.hpp>

// YOLO 输出结构
struct yoloout {
	std::string name;
	float confidence;
	cv::Mat tjImage;
	cv::Point corner;
	cv::Rect box;
	int classId;
};

// 初始化数据管道
void init_pipeline();

// 推入最新 yolo 检测结果（线程安全，自动覆盖旧数据）
void push_yolo(const std::vector<yoloout>& outputs);
void push_yolo(std::vector<yoloout>&& outputs);// 移动语义
// 推入最新 box（线程安全，自动覆盖）
void push_box(const cv::Rect& box);
void push_box(std::nullptr_t);
// 非阻塞获取最新 yolo 结果，返回 shared_ptr，若无新数据则返回 nullptr
std::shared_ptr<std::vector<yoloout>> get_latest_yolo();



// 非阻塞获取最新 box
std::shared_ptr<cv::Rect> get_latest_box();



// 关闭管道，通知所有等待中的消费者退出
void shutdown_pipeline();
void signal_stop();