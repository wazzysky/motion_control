#pragma once
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <string>
#include <vector>

class YoloDetector {
public:
    // 构造函数：模型路径，置信度阈值，NMS阈值
    YoloDetector(const std::string& model_path, float conf_thres = 0.45f, float nms_thres = 0.5f);
    
    // 推理函数：返回检测到的酸奶瓶中心点
    cv::Point2f detect(cv::Mat& frame);

private:
    cv::dnn::Net net;
    float conf_threshold;
    float nms_threshold;

    const int INPUT_W = 320; 
    const int INPUT_H = 320;
};