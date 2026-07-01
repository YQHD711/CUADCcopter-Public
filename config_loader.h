// config_loader.h
#pragma once
#include <string>
#include <cstdint> // for uint8_t
#include<yaml-cpp/yaml.h>
// 通信子配置
struct SerialConfig {
    std::string port = "COM6";
    unsigned int baud_rate = 115200;
};

struct TcpConfig {
    std::string host = "127.0.0.1";
    unsigned short port = 5762;
};

struct UdpConfig {
    std::string host = "192.168.142.137";
    unsigned short port = 14555;
};

struct CommunicationConfig {
    std::string transport = "tcp"; // "serial", "tcp", "udp"
    SerialConfig serial;
    TcpConfig tcp;
    UdpConfig udp;
};

// MAVLink 子配置
struct MavlinkConfig {
    int system_id = 2;
    int component_id = 190;
    uint8_t target_system = 1;
    uint8_t target_component = 0;
};

// 相机子配置
struct CameraConfig {
    int index = 0;
    int width = 1920;
    int height = 1080;
    int fps = 30;
    // Camera intrinsics (defaults for 1080p, calibrate for actual camera)
    double fx = 1000.0;
    double fy = 1000.0;
    double cx = 960.0;
    double cy = 540.0;
    // Distortion coefficients (OpenCV format: k1,k2,p1,p2,k3[,k4,k5,k6[,s1-s4[,tx,ty]]])
    std::vector<double> dist_coeffs = {0.0, 0.0, 0.0, 0.0, 0.0};
    // Camera mount offset from FC (meters, body frame: X fwd Y right Z down)
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.4;
    // Camera mount angles (degrees, gimbal calibration)
    double mount_roll = 0.0;
    double mount_pitch = 0.0;            // 相机直接朝下安装
    double mount_yaw = 0.0;
};

// 控制参数子配置
struct ControlConfig {
    float kp = 0.001f;
    float deadzone = 30.0f;
    float deadzone_big = 50.0f;
    float max_speed = 0.3f;
    double initial_heading = 347.9;
    int toudan_time_out = 120000;
    bool manual_observe = false;   // 测试用: 拦截状态机，仅检测+输出，不发控制
    // 舵机通道及X轴校准偏移
    int servo_channel_left = 6;          // 左舵机通道号
    int servo_channel_right = 7;         // 右舵机通道号
    int servo_offset_left_x = 35;        // 左舵机X轴偏移(像素)
    int servo_offset_right_x = -80;      // 右舵机X轴偏移(像素)
};

// 航点规划子配置
struct WaypointConfig {
    double default_altitude = 2.5;
    double distance_to_drop_zone = 30.0;
    double distance_to_recon1 = 56.0;
    double distance_to_recon2 = 59.0;
    double recon_side_distance = 2.6;
    float delay_takeoff = 1.0f;
    float delay_drop_point = 2.0f;
    float delay_after_drop = 2.0f;
    float delay_return = 1.0f;
    float delay_recon_main = 5.0f;
    float delay_recon_secondary = 3.0f;
    float delay_recon_side = 3.0f;
};

// YOLO 模型子配置
struct YolomodeConfig {
    std::string backend="onnx";
    std::string model_path = "best.onnx";
    std::string engine_path = "best_cuadc10.10.2.engine";
    std::string class_path = "classes2.txt";
    bool use_gpu = false;
};

// RTK 网络服务子配置
struct RtkConfig {
    bool enabled = false;
    std::string ntrip_host;
    int ntrip_port = 8002;
    std::string ntrip_mountpoint;
    std::string ntrip_username;
    std::string ntrip_password;
    double gps_accuracy_threshold = 1.0;  // h_acc 阈值(米)
    int min_satellites = 10;
    int gga_interval_sec = 5;
    int reconnect_interval_sec = 5;
    int max_reconnect_attempts = 3;
    int fix_timeout_sec = 60;
    bool allow_gps_flight = true;
};

// 目标跟踪/聚类子配置
struct TrackingConfig {
    double cluster_radius_m = 0.7;
    int min_samples = 5;
    int max_targets = 3;
    int max_age_frames = 30;
};

// 主配置结构体
struct AppConfig {
    CommunicationConfig communication;
    MavlinkConfig mavlink;
    CameraConfig camera;
    ControlConfig control;
    TrackingConfig tracking;
    YolomodeConfig yolo;
    WaypointConfig waypoint;
    RtkConfig rtk;
};
AppConfig load_config_from_yaml(const std::string& path = "config.yaml");