// config_loader.cpp
#include "config_loader.h"
#include <iostream>
#include <stdexcept>

AppConfig load_config_from_yaml(const std::string& path) {
    YAML::Node root = YAML::LoadFile(path);

    AppConfig cfg;

    // communication
    auto comm = root["communication"];
    cfg.communication.transport = comm["transport"].as<std::string>(cfg.communication.transport);

    auto serial = comm["serial"];
    cfg.communication.serial.port = serial["port"].as<std::string>(cfg.communication.serial.port);
    cfg.communication.serial.baud_rate = serial["baud_rate"].as<unsigned int>(cfg.communication.serial.baud_rate);

    auto tcp = comm["tcp"];
    cfg.communication.tcp.host = tcp["host"].as<std::string>(cfg.communication.tcp.host);
    cfg.communication.tcp.port = tcp["port"].as<unsigned short>(cfg.communication.tcp.port);

    auto udp = comm["udp"];
    cfg.communication.udp.host = udp["host"].as<std::string>(cfg.communication.udp.host);
    cfg.communication.udp.port = udp["port"].as<unsigned short>(cfg.communication.udp.port);

    // mavlink
    auto ml = root["mavlink"];
    cfg.mavlink.system_id = ml["system_id"].as<int>(cfg.mavlink.system_id);
    cfg.mavlink.component_id = ml["component_id"].as<int>(cfg.mavlink.component_id);
    cfg.mavlink.target_system = static_cast<uint8_t>(ml["target_system"].as<int>(cfg.mavlink.target_system));
    cfg.mavlink.target_component = static_cast<uint8_t>(ml["target_component"].as<int>(cfg.mavlink.target_component));

    // camera
    auto cam = root["camera"];
    cfg.camera.index = cam["index"].as<int>(cfg.camera.index);
    cfg.camera.width = cam["width"].as<int>(cfg.camera.width);
    cfg.camera.height = cam["height"].as<int>(cfg.camera.height);
    cfg.camera.fps = cam["fps"].as<int>(cfg.camera.fps);
    cfg.camera.fx = cam["fx"].as<double>(cfg.camera.fx);
    cfg.camera.fy = cam["fy"].as<double>(cfg.camera.fy);
    cfg.camera.cx = cam["cx"].as<double>(cfg.camera.cx);
    cfg.camera.cy = cam["cy"].as<double>(cfg.camera.cy);
    if (cam["dist_coeffs"].IsSequence()) {
        cfg.camera.dist_coeffs = cam["dist_coeffs"].as<std::vector<double>>(cfg.camera.dist_coeffs);
    }
    cfg.camera.tx = cam["tx"].as<double>(cfg.camera.tx);
    cfg.camera.ty = cam["ty"].as<double>(cfg.camera.ty);
    cfg.camera.tz = cam["tz"].as<double>(cfg.camera.tz);
    cfg.camera.mount_roll = cam["mount_roll"].as<double>(cfg.camera.mount_roll);
    cfg.camera.mount_pitch = cam["mount_pitch"].as<double>(cfg.camera.mount_pitch);
    cfg.camera.mount_yaw = cam["mount_yaw"].as<double>(cfg.camera.mount_yaw);

    // tracking
    auto trk = root["tracking"];
    cfg.tracking.cluster_radius_m = trk["cluster_radius_m"].as<double>(cfg.tracking.cluster_radius_m);
    cfg.tracking.min_samples = trk["min_samples"].as<int>(cfg.tracking.min_samples);
    cfg.tracking.max_targets = trk["max_targets"].as<int>(cfg.tracking.max_targets);
    cfg.tracking.max_age_frames = trk["max_age_frames"].as<int>(cfg.tracking.max_age_frames);

    // control
    auto ctrl = root["control"];
    cfg.control.kp = ctrl["kp"].as<float>(cfg.control.kp);
    cfg.control.deadzone = ctrl["deadzone"].as<float>(cfg.control.deadzone);
    cfg.control.deadzone_big = ctrl["deadzone_big"].as<float>(cfg.control.deadzone_big);
    cfg.control.max_speed = ctrl["max_speed"].as<float>(cfg.control.max_speed);
    cfg.control.initial_heading = ctrl["initial_heading"].as<double>(cfg.control.initial_heading);
    cfg.control.toudan_time_out = ctrl["toudan_time_out"].as<int>(cfg.control.toudan_time_out);
    cfg.control.servo_channel_left = ctrl["servo_channel_left"].as<int>(cfg.control.servo_channel_left);
    cfg.control.servo_channel_right = ctrl["servo_channel_right"].as<int>(cfg.control.servo_channel_right);
    cfg.control.servo_offset_left_x = ctrl["servo_offset_left_x"].as<int>(cfg.control.servo_offset_left_x);
    cfg.control.servo_offset_right_x = ctrl["servo_offset_right_x"].as<int>(cfg.control.servo_offset_right_x);

    // yolo
    auto yolo = root["yolo"];
    cfg.yolo.backend = yolo["backend"].as<std::string>(cfg.yolo.backend);
    cfg.yolo.model_path = yolo["model_path"].as<std::string>(cfg.yolo.model_path);
    cfg.yolo.engine_path = yolo["engine_path"].as<std::string>(cfg.yolo.engine_path);
    cfg.yolo.class_path = yolo["class_path"].as<std::string>(cfg.yolo.class_path);
    cfg.yolo.use_gpu = yolo["use_gpu"].as<bool>(cfg.yolo.use_gpu);

    // waypoint
    auto wp = root["waypoint"];
    cfg.waypoint.default_altitude = wp["default_altitude"].as<double>(cfg.waypoint.default_altitude);
    cfg.waypoint.distance_to_drop_zone = wp["distance_to_drop_zone"].as<double>(cfg.waypoint.distance_to_drop_zone);
    cfg.waypoint.distance_to_recon1 = wp["distance_to_recon1"].as<double>(cfg.waypoint.distance_to_recon1);
    cfg.waypoint.distance_to_recon2 = wp["distance_to_recon2"].as<double>(cfg.waypoint.distance_to_recon2);
    cfg.waypoint.recon_side_distance = wp["recon_side_distance"].as<double>(cfg.waypoint.recon_side_distance);
    cfg.waypoint.delay_takeoff = wp["delay_takeoff"].as<float>(cfg.waypoint.delay_takeoff);
    cfg.waypoint.delay_drop_point = wp["delay_drop_point"].as<float>(cfg.waypoint.delay_drop_point);
    cfg.waypoint.delay_after_drop = wp["delay_after_drop"].as<float>(cfg.waypoint.delay_after_drop);
    cfg.waypoint.delay_return = wp["delay_return"].as<float>(cfg.waypoint.delay_return);
    cfg.waypoint.delay_recon_main = wp["delay_recon_main"].as<float>(cfg.waypoint.delay_recon_main);
    cfg.waypoint.delay_recon_secondary = wp["delay_recon_secondary"].as<float>(cfg.waypoint.delay_recon_secondary);
    cfg.waypoint.delay_recon_side = wp["delay_recon_side"].as<float>(cfg.waypoint.delay_recon_side);

    // rtk
    auto rtk = root["rtk"];
    cfg.rtk.enabled = rtk["enabled"].as<bool>(cfg.rtk.enabled);
    cfg.rtk.ntrip_host = rtk["ntrip_host"].as<std::string>(cfg.rtk.ntrip_host);
    cfg.rtk.ntrip_port = rtk["ntrip_port"].as<int>(cfg.rtk.ntrip_port);
    cfg.rtk.ntrip_mountpoint = rtk["ntrip_mountpoint"].as<std::string>(cfg.rtk.ntrip_mountpoint);
    cfg.rtk.ntrip_username = rtk["ntrip_username"].as<std::string>(cfg.rtk.ntrip_username);
    cfg.rtk.ntrip_password = rtk["ntrip_password"].as<std::string>(cfg.rtk.ntrip_password);
    cfg.rtk.gps_accuracy_threshold = rtk["gps_accuracy_threshold"].as<double>(cfg.rtk.gps_accuracy_threshold);
    cfg.rtk.min_satellites = rtk["min_satellites"].as<int>(cfg.rtk.min_satellites);
    cfg.rtk.gga_interval_sec = rtk["gga_interval_sec"].as<int>(cfg.rtk.gga_interval_sec);
    cfg.rtk.reconnect_interval_sec = rtk["reconnect_interval_sec"].as<int>(cfg.rtk.reconnect_interval_sec);
    cfg.rtk.max_reconnect_attempts = rtk["max_reconnect_attempts"].as<int>(cfg.rtk.max_reconnect_attempts);
    cfg.rtk.fix_timeout_sec = rtk["fix_timeout_sec"].as<int>(cfg.rtk.fix_timeout_sec);
    cfg.rtk.allow_gps_flight = rtk["allow_gps_flight"].as<bool>(cfg.rtk.allow_gps_flight);
    std::cout << "配置文件加载完成" << std::endl;
    return cfg;
}