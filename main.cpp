//main.cpp
#include <iostream>
#include <vector>
#include <string>

//#include"MavlinkServer.h"//在opencv文件前面引入头文件，避免accessmask不明确
#include "MavlinkProtocolHandler.h"
#include "SerialTransport.h"
#include "TcpTransport.h"
#include "UdpTransport.h"
#include <thread>//线程头文件
#include <atomic>//用于原子操作
#include "FrameDispatcher.h"//帧分发头文件
#include "CaptureThread.h"//帧捕获头文件
#include "WinDeviceEnumerator.h"
#include "TensorRTDetector.h"//tensorrt检测方法头文件
#include "OpenCVDNNDetector.h"//opencv检测方法头文件
#include "IDetector.h"//统一检测接口

#include <boost/asio/io_context.hpp>
#include <chrono>
#include <cstdint>
#include <exception>
#include <utility>
#include "MissionScheduler.h"
#include "rtk/NtripClient.h"
//#include "yolodecet/yolo_tracker.h"
#include <common/mavlink_msg_attitude.h>
#include <mavlink_types.h>
#include <opencv2/core/mat.hpp>
#include <opencv2/highgui.hpp>
#include "ConfigManager.h"//

std::atomic<bool> is_track(false);//定义全局变量控制与追踪的标志

std::atomic<float>doublefast(1);//定义储存加速的速度的全局变量

using namespace std;
using namespace cv;
using namespace cv::cuda;
cv::AccessFlag access_mask = cv::ACCESS_MASK;//避免accessmask不明确
float yaw = 0.0;//定义偏航角
float roll = 0.0;//定义偏航角
float pitch = 0.0;
float yaw_rad;

int actualWidth, actualHeight, actualFPS;// 全局变量定义分辨率
cv::Mat g_cameraMatrix, g_distCoeffs;
double movex = 0, movey = 0;//初始化x和y移动速度xc
int main(int argc, char** argv)
{
	try
	{
		AppConfig config = load_config_from_yaml(); //加载配置文件
		ConfigManager::getInstance().setConfig(config);//设置配置文件到全局

		std::vector<std::thread> threadList;//建立线程列

		auto enumerator = std::make_unique<WinDeviceEnumerator>();//创建设备枚举器

		
		// 查找摄像头
		int camIndex = -1;
		if (auto idx = enumerator->findCameraByVidPid("345F", "2130")) {
			camIndex = *idx;
		}
		else if (auto idx = enumerator->findCameraByVidPid("534d", "2109")) {
			camIndex = *idx;
		}
		else {
			auto cams = enumerator->enumerateCameras();
			if (!cams.empty()) {
				std::cout << "未找到采集卡设备，使用第一个可用摄像头: " << cams[0].friendlyName << std::endl;
				camIndex = cams[0].index;
			}
		}

		if (camIndex < 0) {
			std::cout << "VID/PID 枚举失败，使用配置文件 camera.index: " << config.camera.index << std::endl;
			camIndex = config.camera.index;
		}


		// 创建并启动捕获线程（使用 YAML 配置的相机参数）
		CaptureThread::Config camConfig;
		camConfig.width = config.camera.width;
		camConfig.height = config.camera.height;
		camConfig.fps = config.camera.fps;
		CaptureThread captureThread(camIndex, camConfig);
		try {
			captureThread.start();
			std::cout << "捕获线程已启动" << std::endl;
		}
		catch (const std::exception& e) {
			std::cerr << "捕获线程启动失败: " << e.what() << std::endl;
			return -1;
		}
		// 配置控制参数
		const int FRAME_CENTER_X = actualWidth / 2;   // 实际宽度的一半
		const int FRAME_CENTER_Y = actualHeight / 2;  // 实际高度的一半
		int actualWidth_int = actualWidth;
		int actualHeight_int = actualHeight;
		// 初始化发送msg
		mavlink_message_t msg;

		// ===== 初始化飞控通信 =====
		boost::asio::io_context io;

		// === 选择一种连接方式 ===

		  // 创建传输层
        std::shared_ptr<ITransport> transport;
        if (config.communication.transport == "serial") {
			// 查找串口
			if (auto port = enumerator->findComPortByVidPid("10C4", "EA60")) {
				std::cout << "串口已找到: " << *port << std::endl;
				transport = std::make_shared<SerialTransport>(
					io, *port, config.communication.serial.baud_rate
				);
			}
			else {
				std::cout << "未找到串口设备,将使用配置文件中串口:" << config.communication.serial.port<< std::endl;
				transport = std::make_shared<SerialTransport>(
					io, config.communication.serial.port, config.communication.serial.baud_rate
				);
			}

            
        } else if (config.communication.transport == "tcp") {
            transport = std::make_shared<TcpTransport>(
                io, config.communication.tcp.host, config.communication.tcp.port
            );
        } 
		else if (config.communication.transport == "udp") {
			transport = std::make_shared<UdpTransport>(
				io, config.communication.udp.host, config.communication.udp.port);
		}

		// ===== 创建 MAVLink 协议处理器 =====
		auto mavlink_handler = std::make_shared<MavlinkProtocolHandler>(config);
		mavlink_handler->set_transport(transport);//设置传输方式
		mavlink_handler->start(); // 启动接收回调

		// ===== 启动 IO 线程 =====
		std::thread mavlink_thread([&io]() {
			std::cout << "连接建立，IO 线程运行中..." << std::endl;
			io.run(); // 驱动所有异步操作（串口/TCP/UDP 收发）
			});

		// 将线程加入管理列表
		threadList.push_back(std::move(mavlink_thread));

		// ===== 提前请求 GPS 数据流，保证 RTK/Mission 启动时 GPS 已就绪 =====
		std::this_thread::sleep_for(std::chrono::milliseconds(500));
		mavlink_handler->requestGpsDataStreams();

		MissionScheduler missionScheduler(mavlink_handler);//创建任务调度器

		missionScheduler.start();//启动任务调度器

		// ===== 启动 RTK 网络服务 =====
		std::unique_ptr<NtripClient> rtkClient;
		if (config.rtk.enabled) {
			rtkClient = std::make_unique<NtripClient>(config.rtk, mavlink_handler.get());
			rtkClient->start();
		}

		// 主循环只负责显示和控制
	auto last_fps_display = std::chrono::steady_clock::now();



    std::unique_ptr<IDetector> detector;
    if (config.yolo.backend=="tensorrt") {
		
        detector = std::make_unique<TensorRTDetector>(config.yolo.engine_path, config.yolo.class_path);//创建tensorrt检测器
    } else{
        detector = std::make_unique<OpenCVDNNDetector>(config.yolo.model_path, config.yolo.class_path, config.yolo.use_gpu);//创建opencv检测器
    }

    if (!detector || !detector->isInitialized()) {
        std::cerr << "Detector initialization failed!\n";
        return -1;
    }

    std::cout << "Detector initialized successfully.\n";

    // 启动检测线程
    detector->startDetectionLoop(actualWidth, actualHeight);

	cv::namedWindow("Video", 0.25);

		while (true) {//任务调度循环
			mavlink_attitude_t imu_data;// 获取imu数据
			if (mavlink_handler->try_get_imu_data(imu_data)) {
				roll = imu_data.roll;
				pitch = imu_data.pitch;
				yaw = (float)imu_data.yaw * 180.00000 / 3.1415926;//
				yaw_rad = imu_data.yaw;//
			}

			// 从帧分发器获取帧用于显示
			auto frame_ptr = frameDispatcher.getFrame();

			if (frame_ptr && !frame_ptr->empty()) {
				// 直接使用共享帧数据，避免拷贝
				const cv::Mat& frame = *frame_ptr;

				// 显示帧信息
				auto now = std::chrono::steady_clock::now();
				if (std::chrono::duration_cast<std::chrono::seconds>(now - last_fps_display).count() >= 5) {
					std::cout << "系统状态: "
						<< "捕获FPS: " << captureThread.getCaptureFPS() << " | "
						<< "帧计数器: " << frameDispatcher.getFrameCounter() << std::endl;
					// RTK stats
                        if (rtkClient) {
                            auto& s = rtkClient->getStats();
                            std::cout << "RTK: valid=" << s.valid_frames.load()
                                << " invalid=" << s.invalid_frames.load()
                                << " pkt=" << s.mavlink_packets_sent.load()
                                << " " << s.total_bytes.load() << "B" << std::endl;
                        }
                        last_fps_display = now;
				}
				Mat frame2 = frame.clone();
				// 绘制UI元素
				drawCompassOnImage(frame2, yaw);

				// 显示帧
				cv::imshow("Video", frame2);
			}
			cv::waitKey(1);
		}

		// 等待子线程完成
		// 当你需要等待所有线程完成时
		for (auto& th : threadList) {
			if (th.joinable()) {
				th.join();
			}
		}
		missionScheduler.stop();//停止任务调度器
	}
	catch (const std::exception& e) {
		std::cerr << "发生错误：" << e.what() << std::endl;
	}
	return 0;
}