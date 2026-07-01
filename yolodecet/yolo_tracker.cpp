// yolo_tracker.cpp
#include "yolo_tracker.h"
#include "../FrameDispatcher.h"

#include <chrono>
#include <iomanip>  // for std::setprecision
using namespace cv;
using namespace std;

void runInThread(const std::string& modelPath, const std::string& classPath,
	bool runOnGPU, std::atomic<bool>& live) {
	fristyolo(modelPath, classPath, runOnGPU);
	Inference inf(modelPath, cv::Size(640, 640), classPath, runOnGPU);
	std::cout << "YOLO初始化完毕" << std::endl;
	init_pipeline();

	uint64_t last_frame_id = 0;

	while (live.load(std::memory_order_acquire)) {
		auto frame_ptr = frameDispatcher.getFrame();
		if (frame_ptr && !frame_ptr->empty()) {
			uint64_t current_frame_id = frameDispatcher.getFrameCounter();
			if (current_frame_id > last_frame_id) {
				last_frame_id = current_frame_id;

				std::vector<yoloout> output;
				bool dummy = true;
				runObjectTracking(*frame_ptr, inf, output, dummy);

				push_yolo(std::move(output)); // ← move 语义
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	signal_stop();
}

// 检查文件是否存在
bool fileExists(const string& filename) {
	ifstream file(filename);

	return file.good();
}



// 开始推理过程
void yolo(Inference inf, Mat& frame, vector<yoloout>& getout) {
	vector<Detection> output = inf.runInference(frame);
	// 获取检测到的目标数量
	int detections = output.size();
	// 遍历每一个检测到的目标
	for (int i = 0; i < detections; ++i)
	{
		// 获取当前目标的详细信息
		Detection detection = output[i];
		// 目标边界框信息
		Rect box = detection.box;
		Point center((box.x + box.width / 2), (box.y + box.height / 2));
		Mat result = extractSafeSubRect(frame, box);//从画面提取出符合要求的天井（五边形）
		yoloout out{ detection.className,detection.confidence,result ,center,box,detection.class_id };
		getout.push_back(out);//输出
	}
}
// 安全地提取子矩形
Mat extractSafeSubRect(Mat& workingImage, const Rect& box) {
	Rect rect = box;

	// 调整矩形边界以确保其完全位于 workingImage 的尺寸范围内
	if (rect.x < 0) {
		rect.x = 0;
	}
	if (rect.y < 0) {
		rect.y = 0;
	}
	if (rect.br().x > workingImage.cols) {
		rect.width = workingImage.cols - rect.x;
	}
	if (rect.br().y > workingImage.rows) {
		rect.height = workingImage.rows - rect.y;
	}

	return workingImage(rect);
}

void fristyolo(const std::string& modelPath, const std::string& classPath, bool runOnGPU) {
	cout << "开始检查yolo模型" << endl;
	if (!fileExists(modelPath)) {
		cerr << "模型文件不存在: " << modelPath << endl;
		return;
	}
	if (!fileExists(classPath)) {
		cerr << "类别文件不存在: " << classPath << endl;
		return;
	}

	cout << "开始初始化推理引擎" << endl;
}

void runObjectTracking(Mat inframe, Inference inf, vector<yoloout>& output, bool& yolostop) {
	vector<yoloout> getout;//储存检测结果
	yolo(inf, inframe, getout);//推理
	output = getout;//输出检测结果
}

void drawCompassOnImage(cv::Mat& image, float yaw) {

	// 定义一些常量
	const int center_x = image.cols / 2;
	const int center_y = image.rows / 2;
	//const int radius = std::min(center_x, center_y) - 10; // 罗盘半径，留出一些边距

	//// 绘制圆圈表示罗盘边界
	//cv::circle(image, cv::Point(center_x, center_y), radius, cv::Scalar(0, 255, 0), 2);

	//yaw = yaw + 90;

	//if (yaw == 0) {
	//	yaw = 0.1;
	//}

	//// 绘制指向北方的线
	//float north_x = center_x + radius * cos(yaw * CV_PI / 180.0); // 将yaw从度转换为弧度
	//float north_y = center_y - radius * sin(yaw * CV_PI / 180.0); // 注意y轴方向相反
	//cv::line(image, cv::Point(center_x, center_y), cv::Point(north_x, north_y), cv::Scalar(0, 0, 255), 2);

	//// 添加文字N标记北方
	//cv::putText(image, "N", cv::Point(north_x, north_y), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);

	//// 循环绘制其他每个5度的方向标记和角度数值
	//for (int angle = 0; angle <= 360; angle += 5) {
	//	float radian = (yaw - angle) * CV_PI / 180.0;

	//	// 计算当前角度位置上的点坐标
	//	float x = center_x + (radius - 10) * cos(radian);
	//	float y = center_y - (radius - 10) * sin(radian);

	//	if (angle % 90 == 0) {
	//		std::string direction;
	//		switch (angle) {
	//		case 90: direction = "E"; break;
	//		case 180: direction = "S"; break;
	//		case 270: direction = "W"; break;
	//		default: break; //
	//		}
	//		if (!direction.empty()) {
	//			cv::putText(image, direction, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);
	//		}
	//	}
	//	else {
	//		// 绘制角度数值
	//		std::ostringstream oss;
	//		oss << angle;
	//		std::string buffer = oss.str();
	//		cv::putText(image, buffer, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);
	//	}
	//}

	vector<yoloout> indraw;//

	//  非阻塞获取最新数据（可能为 nullptr）
	auto yolodata = get_latest_yolo();

	if (yolodata) {
		indraw = *yolodata;//获取检测结果
	}//检测结果不为空

	if (indraw.size() > 0) {
		line(image, cv::Point(center_x, center_y), indraw[0].corner, cv::Scalar(0, 255, 0), 2);
	}

	for (const auto& out : indraw) {
		// 绘制目标
		rectangle(image, out.box, Scalar(0, 255, 0), 1);
		putText(image, to_string(out.confidence), out.box.tl(), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(0, 255, 0), 2);
	}
	cv::Rect bbox_f;
	auto data = get_latest_box();
	if (data) {
		bbox_f = *data;//获取追踪结果
		float cx = bbox_f.x + bbox_f.width / 2.0f;
		float cy = bbox_f.y + bbox_f.height / 2.0f;
		if (is_track.load()) {
cv::rectangle(image, bbox_f, Scalar(0, 255, 255), 2);
		circle(image, Point(cx, cy), 5, Scalar(0, 255, 255), -1);//绘制目标中点
		}
		
	}
}