#ifndef DETECTOR_H
#define DETECTOR_H

#include <opencv2/opencv.hpp>

cv::Point2f detect_circle(cv::Mat& frame);

#endif // DETECTOR_H