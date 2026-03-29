#include "detector.h"
#include <iostream>
#include <vector>
#include <cmath> // 必须包含数学库

cv::Point2f detect_circle(cv::Mat& frame) {
    if (frame.empty()) return cv::Point2f(-1, -1);

    cv::Mat hsv;
    // 你的测试表明是 BGR 格式
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Scalar lower1(160, 100, 80); 
    cv::Scalar upper1(180, 255, 255);
    cv::Scalar lower2(0, 100, 80);   
    cv::Scalar upper2(30, 255, 255); 

    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, lower1, upper1, mask1);
    cv::inRange(hsv, lower2, upper2, mask2);
    cv::bitwise_or(mask1, mask2, mask);

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);  // 去除孤立噪点
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel); // 填补球体内部空洞

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    if (contours.empty()) return cv::Point2f(-1, -1);

    double max_score = 0;
    cv::Point2f best_center(-1, -1);

    for (const auto& cnt : contours) {
        double area = cv::contourArea(cnt);
        
        if (area < 100) continue; 

        double perimeter = cv::arcLength(cnt, true);
        if (perimeter == 0) continue;
        double circularity = (4 * CV_PI * area) / (perimeter * perimeter);

        cv::Rect rect = cv::boundingRect(cnt);
        float aspect_ratio = (float)rect.width / rect.height;

        if (circularity > 0.6 && aspect_ratio > 0.7 && aspect_ratio < 1.4) {
            
            if (area > max_score) {
                max_score = area;
                cv::Point2f center;
                float radius;
                cv::minEnclosingCircle(cnt, center, radius);
                best_center = center;
            }
        }
    }

    return best_center;
}