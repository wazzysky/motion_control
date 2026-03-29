// --- 必须添加的标准库头文件 ---
#include <vector>
#include <string>
#include <algorithm>
#include <iostream>

// --- OpenCV 头文件 ---
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

#include "yolo_detect.h"

// 构造函数
YoloDetector::YoloDetector(const std::string& model_path, float conf_thres, float nms_thres) {
    this->conf_threshold = conf_thres;
    this->nms_threshold = nms_thres;
    std::cout << "[YOLO] Loading model: " << model_path << "..." << std::endl;
    try {
        this->net = cv::dnn::readNetFromONNX(model_path);
        this->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        this->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        std::cout << "[YOLO] Model loaded successfully!" << std::endl;
    } catch (const cv::Exception& e) {
        std::cerr << "[YOLO] Error loading model: " << e.what() << std::endl;
    }
}

cv::Point2f YoloDetector::detect(cv::Mat &source_frame) {
    if (source_frame.empty()) return cv::Point2f(-1, -1);

    // 1. 预处理 (224x224)
    cv::Mat blob;
    cv::dnn::blobFromImage(source_frame, blob, 1.0 / 255.0, cv::Size(224, 224), cv::Scalar(), true, false);

    net.setInput(blob);

    // 2. 推理
    std::vector<cv::Mat> outputs;
    net.forward(outputs, net.getUnconnectedOutLayersNames());

    // 3. 后处理
    cv::Mat output_data = outputs[0];
    int rows = output_data.size[2]; 
    int dimensions = output_data.size[1];

    output_data = output_data.reshape(1, dimensions);
    cv::transpose(output_data, output_data);
    
    float *data = (float *)output_data.data;

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;

    float x_factor = (float)source_frame.cols / 224.0;
    float y_factor = (float)source_frame.rows / 224.0;

    for (int i = 0; i < rows; ++i) {
        float confidence = data[4]; 

        if (confidence >= this->conf_threshold) {
            int class_id = 0;
            float x = data[0];
            float y = data[1];
            float w = data[2];
            float h = data[3];

            int left = int((x - 0.5 * w) * x_factor);
            int top = int((y - 0.5 * h) * y_factor);
            int width = int(w * x_factor);
            int height = int(h * y_factor);

            class_ids.push_back(class_id);
            confidences.push_back(confidence);
            boxes.push_back(cv::Rect(left, top, width, height));
        }
        data += dimensions;
    }

    std::vector<int> nms_result;
    cv::dnn::NMSBoxes(boxes, confidences, this->conf_threshold, this->nms_threshold, nms_result);

    cv::Point2f best_target(-1, -1);
    float max_conf = 0;

    // 4. 绘制结果 & 寻找最佳目标
    for (int idx : nms_result) {
        cv::Rect box = boxes[idx];
        float conf = confidences[idx];
        // 1. 画绿色方框
        cv::rectangle(source_frame, box, cv::Scalar(0, 255, 0), 2);

        // 2. 准备标签
        std::string label = cv::format("%.2f", conf);

        // 3. 画文字背景 (为了字看得清楚)
        int baseLine;
        cv::Size labelSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseLine);
        int top = std::max(box.y, labelSize.height);
        
        // 文字背景条
        cv::rectangle(source_frame, cv::Point(box.x, top - labelSize.height),
                      cv::Point(box.x + labelSize.width, top + baseLine), cv::Scalar(0, 255, 0), cv::FILLED);

        // 4. 写黑色的字
        cv::putText(source_frame, label, cv::Point(box.x, top), 
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);

        // 寻找最佳目标
        if (conf > max_conf) {
            max_conf = conf;
            best_target = cv::Point2f(box.x + box.width / 2.0f, box.y + box.height / 2.0f);
        }
    }

    return best_target;
}