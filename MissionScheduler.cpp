#include "MissionScheduler.h"
#include "tracking/TrackedObject.h"
#include "tracking/NextNumberGenerator.h"
#include "tracking/StableDetectionTracker.h"
#include "tracking/ThreadSafeTrackerManager.h"
#include "tracking/GPSTargetClusterer.h"
#include "FrameDispatcher.h"
#include <stdlib.h>
#define GEOGRAPHICLIB_SHARED_LIB 1
#include <GeographicLib/Geodesic.hpp>
#include<iostream>

using namespace cv;


extern  std::atomic<bool>is_track;
extern int actualWidth, actualHeight;
using namespace std;
MissionScheduler::MissionScheduler(std::shared_ptr<MavlinkProtocolHandler> mavlinkHandler)
	:cfg_(ConfigManager::getInstance().getConfig()),
	mavlink_handler_(std::move(mavlinkHandler))
{
	

	// 初始化代码（如果需要）
}

MissionScheduler::~MissionScheduler() {
	stop();
}

void MissionScheduler::start() {
	if (!running_) {
		running_ = true;
		scheduler_thread_ = std::thread(&MissionScheduler::runScheduler, this);//创建一个线程运行任务调度器
		
		
		 //正确创建 MotionController 成员
		motion_ctrl_ = std::make_unique<MotionController>(mavlink_handler_);
		motion_ctrl_->setImageResolution(actualWidth, actualHeight);
		motion_ctrl_->start();
	}
}
// 更新时间
void updateGlobalTime() {
	auto now = std::chrono::steady_clock::now();
	auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
		now.time_since_epoch()
	).count();
	global_time_ns.store(ns, std::memory_order_release);
}

// 获取时间点
std::chrono::steady_clock::time_point getGlobalTime() {
	auto ns = global_time_ns.load(std::memory_order_acquire);
	return std::chrono::steady_clock::time_point(
		std::chrono::nanoseconds(ns)
	);
}

// 计算与当前时间的间隔（纳秒）
std::chrono::nanoseconds getElapsedTime() {
	auto now = std::chrono::steady_clock::now();
	auto ns = global_time_ns.load(std::memory_order_acquire);
	auto stored_time = std::chrono::steady_clock::time_point(
		std::chrono::nanoseconds(ns)
	);
	return now - stored_time;
}

// 计算与当前时间的间隔（秒）
double getElapsedSeconds() {
	return std::chrono::duration<double>(getElapsedTime()).count();
}

void MissionScheduler::stop() {
	if (running_.exchange(false)) { // 原子性地设置 running_ 为 false
		cout << "任务调度器已停止" << endl;
	}
	
	//停止并销毁 MotionController
	if (motion_ctrl_) {
		motion_ctrl_->stop();
		motion_ctrl_.reset(); // 或自动析构
	}
}



MissionState MissionScheduler::getCurrentState() const {
	return current_state_.load();//返回当前状态
}

void MissionScheduler::runScheduler() {//任务调度器实现

/*	// === 测试拦截: manual_observe 模式，跳过全部状态机 ===
	if (cfg_.control.manual_observe) {
		handleManualObserve();
		return;
	}*/
	// === 拦截结束 ===

	cout << "请输入不投放的编号" << endl;
	cin >> excluded_target_id_;
	if (excluded_target_id_ <1|| excluded_target_id_>3) {//输入错误
		excluded_target_id_ = 1;//回退安全值
	}
	//	handleMission1State();
		// 更新时间
	updateGlobalTime();
	while (running_) {
		switch (current_state_) {
		case MissionState::WaitingForInitialization:
			handleWaitingState();
			break;
		case MissionState::TakingOff:
			handleTakeoffState();
			break;
		case MissionState::EnteringMission1:
		case MissionState::Mission1InProgress:

			handleMission1State();
			break;
		case MissionState::EnteringMission2:
			break;
		}

		
	}
}

// ============================================================
// 测试用: 手动飞行观察模式
// - 等待 RTK FIX 后进入循环
// - 循环: YOLO检测 → GPS转换 → cout body_x/body_y
// - 全程不发控制指令，不切飞行模式
// - 测完删掉 runScheduler 里的拦截块 + 本函数即可
// ============================================================
void MissionScheduler::handleManualObserve() {
	cout << "[ManualObserve] Waiting for RTK FIX (fix_type >= 6)..." << endl;

	mavlink_gps_raw_int_t gps_raw;
	while (running_) {
		if (mavlink_handler_->try_get_gps_raw_data(gps_raw)) {
			cout << fixed << setprecision(7);
			cout << "  Lat: " << (double)gps_raw.lat / 1e7
				 << "  Lon: " << (double)gps_raw.lon / 1e7
				 << "  h_acc: " << (gps_raw.h_acc / 1000.0f) << "m"
				 << "  fix_type: " << static_cast<int>(gps_raw.fix_type) << endl;
			if (gps_raw.fix_type >= 6) {
				cout << "[ManualObserve] RTK FIX achieved, starting observation loop." << endl;
				break;
			}
		}
		this_thread::sleep_for(chrono::milliseconds(500));
	}

	GPSTargetClusterer clusterer;
	cout << "[ManualObserve] Observation loop running. Use Ctrl+C to stop." << endl;

	while (running_) {
		// 1. Get YOLO detections
		vector<yoloout> detections;
		auto data = get_latest_yolo();
		if (data) {
			detections = *data;
		}

		// 2. Get drone GPS
		mavlink_global_position_int_t gps;
		double drone_lat = 0, drone_lon = 0;
		float drone_alt_m = 0;
		if (mavlink_handler_->try_get_gps_data(gps)) {
			drone_lat = (double)gps.lat / 1e7;
			drone_lon = (double)gps.lon / 1e7;
			if (gps.relative_alt > 0) {
				drone_alt_m = gps.relative_alt / 1000.0f;  // mm -> m
			}
		}

		// 3. Get drone attitude
		mavlink_attitude_t att;
		double roll = 0, pitch = 0, yaw = 0;
		if (mavlink_handler_->try_get_imu_data(att)) {
			roll = att.roll;
			pitch = att.pitch;
			yaw = att.yaw;
		}

		// 4. Feed to clusterer (cout happens inside update)
		clusterer.update(detections, drone_lat, drone_lon, drone_alt_m,
			roll, pitch, yaw);

		this_thread::sleep_for(chrono::milliseconds(50));
	}

	cout << "[ManualObserve] Exited." << endl;
}

//WaitingForInitialization


void MissionScheduler::handleWaitingState() {//等待初始化

	mavlink_handler_->setFlightMode(6);//切换为引导模式
	bool initialized = false;
	if (data_stream_requested_) {
		mavlink_handler_->requestAllDataStreams();
		data_stream_requested_ = false;
	}
	bool waiting_for_gps = true;
	bool waiting_for_upload = true;
	mavlink_gps_raw_int_t global_pos_data;
	while (waiting_for_upload) {
		if (cfg_.rtk.enabled) {
			// RTK mode: wait for RTK FIX (implies GPS accuracy + satellite count)
			bool origin_reset = false;
			auto rtk_start = std::chrono::steady_clock::now();
			std::cout << "[RTK] Waiting for RTK FIX (fix_type >= 6)..." << std::endl;
			while (!origin_reset) {
				if (mavlink_handler_->try_get_gps_raw_data(global_pos_data)) {
					std::cout << std::fixed << std::setprecision(7);
					std::cout << "  纬度: " << (double)global_pos_data.lat / 1e7
						<< "  经度: " << (double)global_pos_data.lon / 1e7
						<< "  水平精度: " << (global_pos_data.h_acc / 1000.0f) << " 米"
						<< "  卫星数量: " << (int)global_pos_data.satellites_visible
						<< "  fix_type: " << static_cast<int>(global_pos_data.fix_type) << std::endl;
					if (global_pos_data.fix_type >= 5) {
						/*mavlink_handler_->sendSetGlobalOrigin(
							global_pos_data.lat, global_pos_data.lon, global_pos_data.alt);*/
						mavlink_handler_->sendSetHomePosition();
						origin_reset = true;
						waiting_for_gps = false;
						std::cout << "[RTK] FIX achieved (type="
							<< static_cast<int>(global_pos_data.fix_type)
							<< "), global origin reset done." << std::endl;
						break;
					}
				}
				auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
					std::chrono::steady_clock::now() - rtk_start).count();
				if (elapsed >= cfg_.rtk.fix_timeout_sec) {
					if (cfg_.rtk.allow_gps_flight) {
						std::cout << "[RTK] FIX timeout after " << elapsed
							<< "s, proceeding with GPS-only." << std::endl;
						waiting_for_gps = false;
					} else {
						std::cout << "[RTK] FIX timeout, waiting indefinitely..."
							<< std::endl;
						rtk_start = std::chrono::steady_clock::now();
						continue;
					}
					break;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(500));
			}
		} else {
			// GPS-only mode: wait for accuracy + satellites
			while (waiting_for_gps) {
				if (mavlink_handler_->try_get_gps_raw_data(global_pos_data)) {
					std::cout << std::fixed << std::setprecision(7);
					std::cout << "  纬度: " << (double)global_pos_data.lat / 1e7
						<< "  经度: " << (double)global_pos_data.lon / 1e7 << std::endl;
					if (global_pos_data.h_acc != UINT32_MAX) {
						std::cout << "水平精度: " << (global_pos_data.h_acc / 1000.0f) << " 米" << std::endl;
					}
					std::cout << "卫星数量: " << (int)global_pos_data.satellites_visible << std::endl;
					if (global_pos_data.h_acc / 1000.0f < 1 && (int)global_pos_data.satellites_visible >= 10) {
						waiting_for_gps = false;
						break;
					}
					std::cout << "等待GPS定位中..." << std::endl;
					std::this_thread::sleep_for(std::chrono::milliseconds(1000));
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
			}
		}
		double init_lat = (double)global_pos_data.lat / 1e7;
		double init_lon = (double)global_pos_data.lon / 1e7;
		double heading = cfg_.control.initial_heading;  // 航向

		if (mavlink_handler_->uploadMissionWaypoints(init_lat, init_lon, heading)) {
			waiting_for_upload = false;
			break;// 发送成功
		}
	}
	mavlink_handler_->setFlightMode(3);//切换为自动模式
	initialized = true;//初始化成功
	if (initialized) {
		current_state_ = MissionState::TakingOff;
	}
}

void MissionScheduler::handleTakeoffState() {
	// 检查是否完成起飞
	bool takeoff_completed = false;
	bool takeoff_msg_printed = true;
	while (!takeoff_completed) {
		mavlink_mission_current_t current;
		if (mavlink_handler_->try_get_latest_mission_current(current)) {
			if (current.seq == 1 && takeoff_msg_printed) {
				std::cout << "等待起飞" << std::endl;
				takeoff_msg_printed = false;//输出一次
			}
			else if (current.seq == 2) {
				std::cout << "起飞完成" << std::endl;
				takeoff_completed = true;
				
			}
		}
	}

	if (takeoff_completed) {
		current_state_ = MissionState::EnteringMission1;
		//current_state_ = MissionState::ReturningHome;
	}

}

void MissionScheduler::flyToAndWaitArrival(
    double target_lat_deg,
    double target_lon_deg,
    double altitude_m,
    double distance_threshold_m)
{
    const GeographicLib::Geodesic& geod = GeographicLib::Geodesic::WGS84();
    auto start_time = std::chrono::steady_clock::now();
    const int timeout_ms = 10000;

    // 启动 MotionController 持续发送 GPS 目标指令
    motion_ctrl_->setGpsPositionTarget(target_lat_deg, target_lon_deg, altitude_m);

    std::cout << "开始飞往目标点: 纬度=" << target_lat_deg
        << ", 经度=" << target_lon_deg << std::endl;

    while (true) {
        if (std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time).count() > timeout_ms) {
            std::cout << "飞往目标点超时！" << std::endl;
            break;
        }

        mavlink_gps_raw_int_t current_gps;
        if (mavlink_handler_->try_get_gps_raw_data(current_gps)) {
            double current_lat = static_cast<double>(current_gps.lat) / 1e7;
            double current_lon = static_cast<double>(current_gps.lon) / 1e7;

            double distance_error;
            geod.Inverse(target_lat_deg, target_lon_deg, current_lat, current_lon, distance_error);

            std::cout << std::fixed << std::setprecision(3);
            std::cout << "当前位置距目标点误差: " << distance_error << " 米" << std::endl;

            if (distance_error < distance_threshold_m &&
                std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start_time).count() > 500) {
                std::cout << "已到达目标点附近，退出等待。" << std::endl;
                break;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

void MissionScheduler::handleMission1State() {
	bool waiting_for_drop_zone = true;
	bool entry_wait_msg_printed=true;
	while (waiting_for_drop_zone) {
		mavlink_mission_current_t current;

		if (mavlink_handler_->try_get_latest_mission_current(current)) {
			//vector<yoloout> detectObjectsOnFrame;//检测结果
			//auto data = get_latest_yolo();//获取检测结果
			//if (data) {
			//	detectObjectsOnFrame = *data; // 获取检测结果
			//}
			//std::vector<yoloout> detections = detectObjectsOnFrame; //
			//if (detections.size() > 0) {
			//	break;//退出循环
			//}
			if (current.seq == 4) {
				cout << "投弹任务开始" << endl;
				waiting_for_drop_zone = false;
			}
			else if (current.seq == 2&& entry_wait_msg_printed) {
				cout << "等待进入投弹任务区域" << endl;
                entry_wait_msg_printed = false;//输出一次
			}
		}
	}
	mavlink_message_t msg{};
	if (mavlink_handler_->setFlightMode(4)) {
		std::cout << "已发送进入引导模式的指令。" << std::endl;
	}
	else {
		std::cerr << "发送飞行模式指令失败！" << std::endl;
	}
	std::this_thread::sleep_for(std::chrono::milliseconds(500));

	// 常量定义
	constexpr float TARGET_ALTITUDE_CM = 250.0f;//目标高度
	constexpr float ALTITUDE_TOLERANCE_CM = 20.0f;//高度容差
	constexpr float MAX_ASCEND_SPEED_MPS = -0.5f;//升速限制
	constexpr float MAX_DESCEND_SPEED_MPS = 0.2f;//降速限制
	constexpr float SEARCH_FORWARD_SPEED_MPS = 0.5f;//搜索速度
	constexpr float MAX_LATERAL_SPEED_MPS = 0.3f;//\\侧速度
	constexpr float MAX_FORWARD_SPEED_MPS = 1.0f;//移动速度

	constexpr int SCREEN_CENTER_Y = 540;  // 1080 / 2
	constexpr int SCREEN_CENTER_X = 960;  // 1920 / 2 
	constexpr int CENTER_TOLERANCE_Y = 40;//搜索容差
	constexpr int CENTER_TOLERANCE_X = 50;//搜索容差
	constexpr int MIN_TARGET_COUNT = 1;//目标数量

	// 比例控制参数
	constexpr float ALTITUDE_KP = 0.02f;      // 高度比例系数
	constexpr float Y_POSITION_KP = 0.0015f;   // Y轴位置比例系数  
	constexpr float X_POSITION_KP = 0.008f;   // X轴位置比例系数
	constexpr float MIN_SPEED_MPS = 0.05f;     // 最小运动速度

	// 第一阶段：高度控制 - 加入比例映射
	cout << "开始高度控制阶段，目标高度: " << TARGET_ALTITUDE_CM / 100 << "m" << endl;
	bool altitude_reached = false;

	while (!altitude_reached) {
		mavlink_global_position_int_t gps;
		//float current_altitude = distance_to_ground.load();
		float current_altitude;//获取高度
		if ( mavlink_handler_->try_get_gps_data(gps)) {
			// 使用相对高度
			if (gps.relative_alt > 0) {
				current_altitude = gps.relative_alt/10;
			}
		}

		float altitude_error = current_altitude - TARGET_ALTITUDE_CM;

		cout << "当前高度: " << current_altitude << "cm, 误差: " << altitude_error << "cm" << endl;

		// 数据有效性检查
		if (current_altitude <= 0 || current_altitude > 10000) {
			cout << "警告：无效的高度数据，执行紧急悬停" << endl;
			motion_ctrl_->setVelocityCommand(0, 0, 0);
			std::this_thread::sleep_for(std::chrono::milliseconds(200));
			continue;
		}

		if (std::abs(altitude_error) <= ALTITUDE_TOLERANCE_CM) {
			motion_ctrl_->setVelocityCommand(0, 0, 0);
			cout << "达到目标高度范围" << endl;
			altitude_reached = true;
		}
		else {
			// 比例控制：速度与高度误差成比例
			float vertical_speed = altitude_error * ALTITUDE_KP; // 负号表示误差方向

			// 限制速度范围
			if (vertical_speed > 0) {
				vertical_speed = std::min(vertical_speed, MAX_DESCEND_SPEED_MPS);
				vertical_speed = std::max(vertical_speed, MIN_SPEED_MPS);
				cout << "比例下降，速度: " << vertical_speed << " m/s" << endl;
			}
			else {
				vertical_speed = std::max(vertical_speed, MAX_ASCEND_SPEED_MPS);
				vertical_speed = std::min(vertical_speed, -MIN_SPEED_MPS);
				cout << "比例上升，速度: " << vertical_speed << " m/s" << endl;
			}

			motion_ctrl_->setVelocityCommand(0, 0, vertical_speed);
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}

	// 第二阶段：Y轴位置调整（前后移动）- 加入比例映射
	cout << "开始Y轴位置调整阶段（前后移动）" << endl;
	bool y_position_adjusted = false;
	int consecutive_target_detections = 0;
	constexpr int REQUIRED_CONSECUTIVE_DETECTIONS = 3;

	while (!y_position_adjusted) {
		auto detection_data = get_latest_yolo();
		vector<yoloout> current_detections;

		if (detection_data) {
			current_detections = *detection_data;
		}

		if (!current_detections.empty()) {
			double total_target_y = 0.0;
			int valid_target_count = 0;

			for (const auto& detection : current_detections) {
				if (detection.name == "toudan") {
					total_target_y += detection.box.y;
					valid_target_count++;
				}
			}

			if (valid_target_count >= MIN_TARGET_COUNT) {
				consecutive_target_detections++;
				double average_target_y = total_target_y / valid_target_count;
				double y_error = average_target_y - SCREEN_CENTER_Y; // 有符号误差
				double y_deviation = std::abs(y_error);

				cout << "检测到 " << valid_target_count << " 个目标，平均Y: "
					<< average_target_y << ", Y轴误差: " << y_error << " 像素" << endl;

				if (y_deviation < CENTER_TOLERANCE_Y) {
					if (consecutive_target_detections >= REQUIRED_CONSECUTIVE_DETECTIONS) {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "Y轴位置调整完成" << endl;
						y_position_adjusted = true;
					}
					else {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "Y轴接近中心，保持悬停 (" << consecutive_target_detections
							<< "/" << REQUIRED_CONSECUTIVE_DETECTIONS << ")" << endl;
					}
				}
				else {
					consecutive_target_detections = 0;

					// 比例控制：速度与Y轴误差成比例
					float forward_speed = -y_error * Y_POSITION_KP; // 负号表示误差方向

					// 限制速度范围
					if (forward_speed > 0) {
						forward_speed = std::min(forward_speed, MAX_FORWARD_SPEED_MPS);
						forward_speed = std::max(forward_speed, MIN_SPEED_MPS);
						cout << "比例前进，速度: " << forward_speed << " m/s" << endl;
					}
					else {
						forward_speed = std::max(forward_speed, -MAX_FORWARD_SPEED_MPS);
						forward_speed = std::min(forward_speed, -MIN_SPEED_MPS);
						cout << "比例后退，速度: " << forward_speed << " m/s" << endl;
					}

					motion_ctrl_->setVelocityCommand(forward_speed, 0, 0.0f);
				}
			}
			else {
				consecutive_target_detections = 0;
				motion_ctrl_->setVelocityCommand(SEARCH_FORWARD_SPEED_MPS, 0, 0.0f);
				cout << "无效目标数量，向前搜索..." << endl;
			}
		}
		else {
			consecutive_target_detections = 0;
			motion_ctrl_->setVelocityCommand(SEARCH_FORWARD_SPEED_MPS, 0, 0.0f);
			cout << "未检测到目标，向前搜索..." << endl;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}

	// 第三阶段：X轴位置调整（左右移动）- 加入比例映射
	cout << "开始X轴位置调整阶段（左右移动）" << endl;
	bool x_position_adjusted = false;
	consecutive_target_detections = 0;

	while (!x_position_adjusted) {//
		auto detection_data = get_latest_yolo();
		vector<yoloout> current_detections;

		if (detection_data) {
			current_detections = *detection_data;
		}

		if (!current_detections.empty()) {
			double total_target_x = 0.0;
			int valid_target_count = 0;

			for (const auto& detection : current_detections) {
				if (detection.name == "toudan") {
					total_target_x += detection.box.x;
					valid_target_count++;
				}
			}

			if (valid_target_count >= MIN_TARGET_COUNT) {
				consecutive_target_detections++;
				double average_target_x = total_target_x / valid_target_count;
				double x_error = average_target_x - SCREEN_CENTER_X; // 有符号误差
				double x_deviation = std::abs(x_error);

				cout << "检测到 " << valid_target_count << " 个目标，平均X: "
					<< average_target_x << ", X轴误差: " << x_error << " 像素" << endl;

				if (x_deviation < CENTER_TOLERANCE_X) {
					if (consecutive_target_detections >= REQUIRED_CONSECUTIVE_DETECTIONS) {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "X轴位置调整完成" << endl;
						x_position_adjusted = true;
					}
					else {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "X轴接近中心，保持悬停 (" << consecutive_target_detections
							<< "/" << REQUIRED_CONSECUTIVE_DETECTIONS << ")" << endl;
					}
				}
				else {
					consecutive_target_detections = 0;

					// 比例控制：速度与X轴误差成比例
					float lateral_speed = x_error * X_POSITION_KP; // 负号表示误差方向

					// 限制速度范围
					lateral_speed = std::clamp(lateral_speed, -MAX_LATERAL_SPEED_MPS, MAX_LATERAL_SPEED_MPS);

					// 确保最小速度
					if (std::abs(lateral_speed) < MIN_SPEED_MPS) {
						lateral_speed = (lateral_speed > 0) ? MIN_SPEED_MPS : -MIN_SPEED_MPS;
					}

					if (lateral_speed > 0) {
						cout << "比例右移，速度: " << lateral_speed << " m/s" << endl;
					}
					else {
						cout << "比例左移，速度: " << lateral_speed << " m/s" << endl;
					}

					motion_ctrl_->setVelocityCommand(0, lateral_speed, 0.0f);
				}
			}
			else {
				consecutive_target_detections = 0;
				motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
				cout << "无效目标数量，保持悬停..." << endl;
			}
		}
		else {
			consecutive_target_detections = 0;
			motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
			cout << "目标丢失，保持悬停等待..." << endl;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}//


		// 第四阶段：Y轴位置调整（前后移动）- 加入比例映射
	cout << "开始Y轴位置调整阶段（前后移动）" << endl;
	 y_position_adjusted = false;
	 consecutive_target_detections = 0;
	

	while (!y_position_adjusted) {
		auto detection_data = get_latest_yolo();
		vector<yoloout> current_detections;

		if (detection_data) {
			current_detections = *detection_data;
		}

		if (!current_detections.empty()) {
			double total_target_y = 0.0;
			int valid_target_count = 0;//

			for (const auto& detection : current_detections) {
				if (detection.name == "toudan") {
					total_target_y += detection.box.y;
					valid_target_count++;
				}
			}

			if (valid_target_count >= MIN_TARGET_COUNT) {
				consecutive_target_detections++;
				double average_target_y = total_target_y / valid_target_count;
				double y_error = average_target_y - SCREEN_CENTER_Y; // 有符号误差
				double y_deviation = std::abs(y_error);

				cout << "检测到 " << valid_target_count << " 个目标，平均Y: "
					<< average_target_y << ", Y轴误差: " << y_error << " 像素" << endl;

				if (y_deviation < CENTER_TOLERANCE_Y) {
					if (consecutive_target_detections >= REQUIRED_CONSECUTIVE_DETECTIONS) {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "Y轴位置调整完成" << endl;
						y_position_adjusted = true;
					}
					else {
						motion_ctrl_->setVelocityCommand(0, 0, 0.0f);
						cout << "Y轴接近中心，保持悬停 (" << consecutive_target_detections
							<< "/" << REQUIRED_CONSECUTIVE_DETECTIONS << ")" << endl;
					}
				}
				else {
					consecutive_target_detections = 0;

					// 比例控制：速度与Y轴误差成比例
					float forward_speed = -y_error * Y_POSITION_KP; // 负号表示误差方向

					// 限制速度范围
					if (forward_speed > 0) {
						forward_speed = std::min(forward_speed, MAX_FORWARD_SPEED_MPS);
						forward_speed = std::max(forward_speed, MIN_SPEED_MPS);
						cout << "比例前进，速度: " << forward_speed << " m/s" << endl;
					}
					else {
						forward_speed = std::max(forward_speed, -MAX_FORWARD_SPEED_MPS);
						forward_speed = std::min(forward_speed, -MIN_SPEED_MPS);
						cout << "比例后退，速度: " << forward_speed << " m/s" << endl;
					}

					motion_ctrl_->setVelocityCommand(forward_speed, 0, 0.0f);
				}
			}
			else {
				consecutive_target_detections = 0;
				motion_ctrl_->setVelocityCommand(SEARCH_FORWARD_SPEED_MPS, 0, 0.0f);
				cout << "无效目标数量，向前搜索..." << endl;
			}
		}
		else {
			consecutive_target_detections = 0;
			motion_ctrl_->setVelocityCommand(SEARCH_FORWARD_SPEED_MPS, 0, 0.0f);
			cout << "未检测到目标，向前搜索..." << endl;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}
	cout << "所有位置调整完成，准备执行投弹任务" << endl;

	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	NextNumberGenerator gen(excluded_target_id_); // 选择不投放那个

	bool waiting_for_gps = true; // 等待gps
	mavlink_gps_raw_int_t global_pos_data; // 储存坐标信息
	int drop_count = 0; // 投弹次数
	int servo_channel = cfg_.control.servo_channel_left;

	// 创建线程安全的追踪器管理器
	ThreadSafeTrackerManager tracker_manager;
	std::atomic<bool> tracker_initialized{ false };//定义追踪器初始化标志
	std::atomic<bool> first_drop_done(false);//定义第一个目标投弹成功标志
	int selectedTargetIndex = 1;//定义选择目标索引
	auto last_drop_time = std::chrono::system_clock::now();
	for (drop_count; drop_count < 2; drop_count++) {//投弹循环
		if (!waiting_for_gps && (double)global_pos_data.lat != 0) {
			// 飞回记录点并等待到达
			flyToAndWaitArrival(
				(double)global_pos_data.lat / 1e7,
				(double)global_pos_data.lon / 1e7,
				2.5, // 高度
				0.3  // 精度
			);
			waiting_for_gps = true;
		}

		GPSTargetClusterer clusterer;//创建gps聚类器实例
		int frame_id = 0;
		std::vector<TrackedObject> sorted_targets;
		int two_target_frame_count = 0;
		bool sorting_successful = true;

		// 在追踪循环外部定义稳定状态变量
		bool waiting_stable = false; // 等待稳定
		auto stable_start_time = std::chrono::steady_clock::now();

		while (true) {//类聚排序循环
			auto now = std::chrono::system_clock::now();
			if ((std::chrono::duration_cast<chrono::milliseconds>(now - last_drop_time).count() > cfg_.control.toudan_time_out)) {
				cout << "排序超时模式" << endl;
				drop_count = 3;
				break;
			}

			sorted_targets.clear();
			vector<yoloout> detectObjectsOnFrame;
			auto data = get_latest_yolo();
			if (data) {
				detectObjectsOnFrame = *data;
			}
			std::vector<yoloout> detections = detectObjectsOnFrame;

				double drone_lat = 0, drone_lon = 0;
				// Get drone state for GPS conversion (FC attitude corrects for tilt)
			{
				mavlink_global_position_int_t gps;
				if (mavlink_handler_->try_get_gps_data(gps) && gps.relative_alt > 0) {
					drone_lat = gps.lat / 1e7;
					drone_lon = gps.lon / 1e7;
					float drone_alt_m = gps.relative_alt / 1000.0f;
					double drone_roll = 0.0, drone_pitch = 0.0, drone_yaw = 0.0;
					mavlink_attitude_t att;
					if (mavlink_handler_->try_get_imu_data(att)) {
						drone_roll = att.roll;
						drone_pitch = att.pitch;
						drone_yaw = att.yaw;
					}
					clusterer.update(detections, drone_lat, drone_lon, drone_alt_m,
						drone_roll, drone_pitch, drone_yaw);
				}
			}

			if (frame_id % 5 == 0) {
				auto stable_targets = clusterer.getStableTargets();
				auto all_clusters = clusterer.getAllClusters();
				std::cout << "--- 聚类状态 (帧#" << frame_id << ") ---\n";
				std::cout << "  飞机位置: " << std::fixed << std::setprecision(7)
					<< drone_lat << ", " << drone_lon << "\n";
				std::cout << "  YOLO检测数: " << detections.size()
					<< ", 聚类总数: " << all_clusters.size()
					<< ", 稳定目标数: " << stable_targets.size() << "\n";
				for (const auto& c : all_clusters) {
					bool is_stable = c.sample_count >= cfg_.tracking.min_samples;
					double dist_m = 0;
					if (drone_lat != 0 || drone_lon != 0) {
						GeographicLib::Geodesic::WGS84().Inverse(
							drone_lat, drone_lon, c.lat, c.lon, dist_m);
					}
					std::cout << "  Cluster ID=" << c.id
						<< " samples=" << c.sample_count
						<< " age=" << c.frames_since_update
						<< " stable=" << (is_stable ? "Y" : "N")
						<< " dist=" << std::fixed << std::setprecision(2) << dist_m << "m"
						<< " box=[" << c.avg_box.x << "," << c.avg_box.y
						<< " " << c.avg_box.width << "x" << c.avg_box.height << "]"
						<< " lat=" << std::fixed << std::setprecision(7) << c.lat
						<< " lon=" << c.lon << "\n";
				}
				std::cout << "--------------------\n";

				for (const auto& t : stable_targets) {
					float cx = t.avg_box.x + t.avg_box.width / 2.0f;
					std::cout << "ID=" << t.id << ", 中心X=" << cx << "\n";
					if (stable_targets.size() >= 3) {
						TrackedObject output;
						output.classId = t.id;
						output.box = t.avg_box;
						sorted_targets.push_back(output);
					}
				}
				if (stable_targets.size() >= 3) {
					sorting_successful = true;
					// Only keep first 3 targets (already sorted left→right by getStableTargets)
					if (sorted_targets.size() > 3) {
						size_t extra = sorted_targets.size() - 3;
						sorted_targets.resize(3);
						std::cout << "截取前3个目标，丢弃" << extra << "个\n";
					}
					break;
				}
				if (stable_targets.size() == 2) {
					two_target_frame_count++;
					if (two_target_frame_count > 50) {
						sorting_successful = false;
						break;
					}
				}
			}

			frame_id++;
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}

		while (waiting_for_gps) {
			if (mavlink_handler_->try_get_gps_raw_data(global_pos_data)) {
				std::cout << std::fixed << std::setprecision(7);
				std::cout << "记录坐标 " << std::endl;
				std::cout << "  纬度 (degE7): " << (double)global_pos_data.lat / 1e7 << std::endl;
				std::cout << "  经度 (degE7): " << (double)global_pos_data.lon / 1e7 << std::endl;
				std::cout << "  高度 (mm): " << global_pos_data.alt << std::endl;
				if (global_pos_data.h_acc != UINT32_MAX) {
					float h_accuracy = global_pos_data.h_acc / 1000.0f;
					std::cout << "水平精度 (h_acc): " << h_accuracy << " 米" << std::endl;
                    std::cout << "垂直精度 (v_acc): " << global_pos_data.v_acc / 1000.0f << " 米" << std::endl;
				}
				std::cout << "卫星数量: " << (int)global_pos_data.satellites_visible << std::endl;
				if (global_pos_data.h_acc / 1000.0f < 1 && (int)global_pos_data.satellites_visible >= 10) {
					waiting_for_gps = false;
					break;
				}
			}
		}

		if (!sorted_targets.empty()) {//如果有目标,选择目标
			if (sorting_successful) {//如果排序成功
				if (!first_drop_done.load()) {//如果第一个目标还没有投放
					selectedTargetIndex = gen.next() - 1;//调用目标生成器选择第一个目标
					first_drop_done.store(true);//标记第一个目标已经选择，不再重新调用目标生成器
				}
			}
			else {
				selectedTargetIndex = 0;//排序失败选择第一个
			}

			cout << "选择目标最终: " << selectedTargetIndex << std::endl;
			const auto& target = sorted_targets[selectedTargetIndex];

			cv::Mat current_frame;
			try_get_latest_image(current_frame);
			if (tracker_manager.init(target, current_frame)) {
				tracker_initialized.store(true);
				std::cout << "开始追踪目标 ID=" << target.classId << "\n";
			}
			else {
				std::cerr << "追踪器初始化失败，跳过此次追踪" << std::endl;
				continue;
			}

			// 在循环外部定义这些静态变量
			static float accumulated_x = 0.0f;
			static float accumulated_y = 0.0f;
			static bool position_phase_started = false;
			static bool waiting_stable = false;
			static auto stable_start_time = std::chrono::steady_clock::now();

			std::queue<std::chrono::steady_clock::time_point> frame_times;

			// 在循环外部定义状态变量
			enum TrackingPhase {
				HORIZONTAL_APPROACH,  // 水平接近阶段
				HEIGHT_ADJUSTMENT,    // 高度调整阶段
				STABILIZATION,        // 稳定保持阶段
				DROP_COMMAND          // 执行投放阶段
			};

			TrackingPhase current_phase = HORIZONTAL_APPROACH;
			int stabilization_counter = 0;
			const int REQUIRED_STABLE_FRAMES = 15; // 稳定15帧后投放
			const float TARGET_HEIGHT = 120; // 目标高度120cm
			const float HEIGHT_TOLERANCE = 10.0f; // 高度容差
			bool mission_complete = false; // 任务完成标志
			int track_frame_id = 0; // 追踪帧计数器	
			while (tracker_initialized.load()&&!mission_complete) {//投放控制循环
				auto now = std::chrono::system_clock::now();
				if ((std::chrono::duration_cast<chrono::milliseconds>(now - last_drop_time).count() > cfg_.control.toudan_time_out)) {
					cout << "投弹超时模式" << endl;
					drop_count = 3;
					break;
				}
				cv::Mat new_frame;
				if (!try_get_latest_image(new_frame) || new_frame.empty()) {
					std::this_thread::sleep_for(std::chrono::milliseconds(100));
					continue;
				}

				std::vector<yoloout> detections;
				std::vector<TrackedObject> detections_t;
				auto yolo_data = get_latest_yolo();
				if (yolo_data) {	
					detections = *yolo_data;
					for (const auto& det : detections) {
						detections_t.push_back(TrackedObject{ det.classId, det.box });
					}
				}

				// 更新追踪器数据
				tracker_manager.updateFrame(new_frame, detections_t);

				cv::Rect2d bbox;
				if (tracker_manager.getTrackingResult(bbox)) {
					// 每30帧输出一次追踪诊断
					if (track_frame_id % 30 == 0) {
						std::cout << "[追踪#" << track_frame_id << "]"
							<< " YOLO=" << detections_t.size()
							<< " 追踪框=[" << bbox.x << "," << bbox.y
							<< " " << bbox.width << "x" << bbox.height << "]"
							<< " isTracking=" << tracker_manager.isTracking()
							<< std::endl;
					}
					track_frame_id++;
					float cx = bbox.x + bbox.width / 2.0f;
					float cy = bbox.y + bbox.height / 2.0f;
					float current_height;//= distance_to_ground.load();
						mavlink_global_position_int_t gps;
					if (mavlink_handler_->try_get_gps_data(gps)) {
						// 使用相对高度
						if (gps.relative_alt > 0) {
							current_height = gps.relative_alt / 10;
						}
					}
					push_box(bbox);
					is_track.store(true);
					if (servo_channel == cfg_.control.servo_channel_right)
					{
						cx = cx + cfg_.control.servo_offset_right_x;
					}
					else if (servo_channel == cfg_.control.servo_channel_left)
					{
						cx = cx + cfg_.control.servo_offset_left_x;
					}
					
					// 计算像素偏差
					float pixel_error_x = cx - actualWidth / 2.0f;
					float pixel_error_y = cy - actualHeight / 2.0f;
					
					switch (current_phase) {
					case HORIZONTAL_APPROACH: {
						//cx = cx * 2;
						doublefast.store(3);//3倍速度移动
						// 第一阶段：只进行水平移动，不调整高度
						motion_ctrl_->setVisualServoTarget(cx, cy, 0); // 高度保持为0（不变）

						std::cout << "水平接近阶段 - 偏差: (" << pixel_error_x << "," << pixel_error_y
							<< "), 高度: " << current_height << "cm" << std::endl;

						// 当水平偏差足够小时，进入高度调整阶段
						if (fabs(pixel_error_x) < 100 && fabs(pixel_error_y) < 100) {
							current_phase = HEIGHT_ADJUSTMENT;
							std::cout << "进入高度调整阶段" << std::endl;
						}
						break;
					}

					case HEIGHT_ADJUSTMENT: {
						doublefast.store(1);//原始速度
						// 第二阶段：平滑调整高度到目标高度
						float height_error = current_height - TARGET_HEIGHT;

						// 根据高度误差计算控制量，可以加入平滑处理
						float height_control = 0;	
						if (fabs(height_error) > HEIGHT_TOLERANCE) {
							// 简单的P控制，可以根据需要调整系数
							height_control = height_error * 0.006f; // 正号表示向下降
							// 限制控制量范围
							height_control = std::max(-0.2f, std::min(0.3f, height_control));
						}

						motion_ctrl_->setVisualServoTarget(cx, cy, height_control);

						std::cout << "高度调整阶段 - 高度: " << current_height << "cm, 目标: "
							<< TARGET_HEIGHT << "cm, 控制量: " << height_control << std::endl;

						// 当高度接近目标且位置稳定时，进入稳定阶段
						if (fabs(height_error) < HEIGHT_TOLERANCE &&
							fabs(pixel_error_x) < 50 && fabs(pixel_error_y) < 50) {
							current_phase = STABILIZATION;
							stabilization_counter = 0;
							std::cout << "进入稳定保持阶段" << std::endl;
						}
						break;
					}

					case STABILIZATION: {
						
						// 第三阶段：维持稳定
						motion_ctrl_->setVisualServoTarget(cx, cy, 0); // 保持当前位置和高度

						//motion_ctrl_->setVelocityCommand(0,0,0);
						// 检查是否在稳定区域内
						if (fabs(pixel_error_x) < cfg_.control.deadzone &&
							fabs(pixel_error_y) < cfg_.control.deadzone &&
							fabs(current_height - TARGET_HEIGHT) < HEIGHT_TOLERANCE) {
							stabilization_counter++;
							std::cout << "稳定保持中 - " << stabilization_counter << "/"
								<< REQUIRED_STABLE_FRAMES << std::endl;
							motion_ctrl_->setVelocityCommand(0, 0, 0);//停止
						}
						else {
							stabilization_counter = 0; // 重置计数器
							std::cout << "偏离稳定区域，重新稳定" << std::endl;
						}

						// 稳定足够长时间后执行投放
						if (stabilization_counter >= REQUIRED_STABLE_FRAMES) {
							current_phase = DROP_COMMAND;
						}
						break;
					}

					case DROP_COMMAND: {
						// 第四阶段：执行投放命令
						std::cout << "执行投放命令！" << std::endl;
						// 发送投放PWM信号
						mavlink_handler_->sendServoPWM(servo_channel ,1600 ); // 投放			
						selectedTargetIndex = gen.next() - 1;//选择下一个目标
						servo_channel = cfg_.control.servo_channel_right;//切换舵机通道准备投放第二个目标
						// 重置状态，准备下一次任务
						current_phase = HORIZONTAL_APPROACH;//回到水平接近阶段
						stabilization_counter = 0;//重置稳定计数器
						//drop_count++;
						mission_complete = true;
						std::cout << "投放完成，总计投放: " << drop_count << " 次" << std::endl;
						break;
					}

					}

				}
				else {
					// 目标丢失处理
					push_box(nullptr);
					is_track.store(false);
					std::cout << "[追踪#" << track_frame_id << "] 目标丢失!"
						<< " YOLO检测数=" << detections_t.size()
						<< " isTracking=" << tracker_manager.isTracking()
						<< " isInitialized=" << tracker_manager.isInitialized()
						<< std::endl;
					tracker_initialized.store(false);//标记追踪器未初始化,退出追踪循环

					// 重置状态机
					current_phase = HORIZONTAL_APPROACH;//
					stabilization_counter = 0;
					drop_count -= 1;//如果丢失目标，重置状态机并允许再次尝试
				}
				if (mission_complete) {
					cout<<"drop_count" << drop_count << "任务完成,退出此追踪循环" << std::endl;
					break;
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}
		}
	}
	cout << "投弹任务完成！" << std::endl;
	motion_ctrl_->stop();//停止运动控制线程
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));
	// 检查任务1是否完成
	bool mission1_completed = true;
	mavlink_message_t msg_s;
	mavlink_handler_->sendServoPWM(cfg_.control.servo_channel_left, 1600); // 投放

	std::this_thread::sleep_for(std::chrono::milliseconds(1000));
	mavlink_handler_->sendServoPWM(cfg_.control.servo_channel_right, 1600); // 投放
	std::this_thread::sleep_for(std::chrono::milliseconds(500));
	mavlink_handler_->setFlightMode(3);//切换为自动模式
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	if (mission1_completed) {

		current_state_ = MissionState::EnteringMission2;
		cout << "任务完成,调度器器正在退出调度" << endl;
		std::this_thread::sleep_for(std::chrono::milliseconds(1000));
		stop();//停止
	}
}

bool try_get_latest_image(Mat& latest_image) {//
	auto frame_ptr = frameDispatcher.getFrame();

	if (frame_ptr && !frame_ptr->empty()) {
		const cv::Mat& frame = *frame_ptr;
		latest_image = frame.clone();
		return true;
	}
	return false;
}