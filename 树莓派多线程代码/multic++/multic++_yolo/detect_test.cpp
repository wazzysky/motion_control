#include <iostream>
#include <thread>
#include <chrono>
#include <csignal>
#include <atomic>
#include <mutex>
#include <vector>
#include <libcamera/libcamera.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <opencv2/opencv.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "utils/thread_safe_queue.h"
#include "detector.h"
#include "yolo_detect.h"
#include "pid.h"

using namespace libcamera;
using namespace std::chrono_literals;

// --- 全局变量 ---
struct FrameData {
    cv::Mat frame_rgb;
    uint64_t timestamp;
    bool stop = false;
};

std::atomic<bool> stop_flag(false);
ThreadSafeQueue<FrameData> g_data_queue(100); 

// --- 串口控制类 ---
class SerialPort {
public:
    int fd = -1;
    bool open_port(const std::string& device) {
        fd = open(device.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (fd == -1) return false;
        fcntl(fd, F_SETFL, 0);
        struct termios options;
        tcgetattr(fd, &options);
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);
        options.c_cflag |= (CLOCAL | CREAD | CS8);
        options.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
        tcsetattr(fd, TCSANOW, &options);
        return true;
    }
    void send_command(int v1, int v2, int v3, int v4) {
        if (fd == -1) return;
        char buffer[64];
        int len = snprintf(buffer, sizeof(buffer), "<%d,%d,%d,%d>\n", v1, v2, v3, v4);
        write(fd, buffer, len);
    }
    void close_port() { if(fd != -1) close(fd); }
};

void signal_handler(int signum) {
    std::cout << "\n>>> Interrupt signal received." << std::endl;
    stop_flag = true;
}

// --- 消费者线程 ---
void processing_worker() {
    // 初始化串口
    SerialPort serial;
    if (!serial.open_port("/dev/ttyACM0")) {
        std::cerr << "[Worker] Warning: Serial port not connected." << std::endl;
    }
    
    // 初始化YOLO检测器
    std::string model_path = "best.onnx";
    YoloDetector detector(model_path, 0.45f, 0.5f);
    
    std::cout << "[Worker] YOLO Detection Mode Started." << std::endl;
    std::cout << ">>> Press 'ESC' to quit, 's' to save current frame." << std::endl;
    
    // 创建显示窗口
    cv::namedWindow("YOLO Detection", cv::WINDOW_NORMAL);
    cv::resizeWindow("YOLO Detection", 800, 600);
    
    // 用于统计FPS
    auto last_time = std::chrono::high_resolution_clock::now();
    int frame_count = 0;
    float fps = 0;
    
    // 创建保存检测结果的文件夹
    mkdir("detection_results", 0777);
    int save_count = 0;
    
    // PID控制器 (可选)
    // PID pid_x(0.1, 0.01, 0.05);  // 用于水平方向跟踪
    
    while (!stop_flag) {
        FrameData data;
        g_data_queue.wait_and_pop(data);
        
        if (data.stop) break;
        if (data.frame_rgb.empty()) continue;
        
        // 转换为BGR格式（OpenCV默认）
        cv::Mat bgr_frame;
        cv::cvtColor(data.frame_rgb, bgr_frame, cv::COLOR_RGB2BGR);
        
        if (!bgr_frame.empty()) {
            // 克隆一份用于显示（防止绘制影响原始图像）
            cv::Mat display_frame = bgr_frame.clone();
            
            // 执行YOLO检测
            auto start_time = std::chrono::high_resolution_clock::now();
            cv::Point2f target_center = detector.detect(display_frame);
            auto end_time = std::chrono::high_resolution_clock::now();
            
            // 计算推理时间
            float inference_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();
            
            // 计算并显示FPS
            frame_count++;
            auto current_time = std::chrono::high_resolution_clock::now();
            float time_diff = std::chrono::duration<float>(current_time - last_time).count();
            
            if (time_diff >= 1.0f) {
                fps = frame_count / time_diff;
                frame_count = 0;
                last_time = current_time;
                
                // 每秒钟输出一次状态
                std::cout << "[Worker] FPS: " << fps << " | Infer: " << inference_ms << "ms" << std::endl;
            }
            
            // 在图像上显示FPS和推理时间
            std::string fps_text = "FPS: " + cv::format("%.1f", fps);
            std::string infer_text = "Infer: " + cv::format("%.1f", inference_ms) + "ms";
            cv::putText(display_frame, fps_text, cv::Point(10, 30), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
            cv::putText(display_frame, infer_text, cv::Point(10, 60), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
            
            // 如果检测到目标，绘制相关信息
            if (target_center.x >= 0 && target_center.y >= 0) {
                // 绘制中心点
                cv::circle(display_frame, target_center, 5, cv::Scalar(0, 0, 255), -1);
                
                // 绘制从图像中心到目标中心的线
                cv::Point2f image_center(display_frame.cols / 2.0f, display_frame.rows / 2.0f);
                cv::arrowedLine(display_frame, image_center, target_center, 
                               cv::Scalar(255, 0, 0), 2);
                
                // 计算偏差
                float error_x = target_center.x - image_center.x;
                float error_y = target_center.y - image_center.y;
                
                // 显示偏差信息
                std::string error_text = "Error: (" + cv::format("%.0f", error_x) + 
                                        ", " + cv::format("%.0f", error_y) + ")";
                cv::putText(display_frame, error_text, cv::Point(10, 90), 
                           cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 0, 255), 2);
                
                if (std::abs(error_x) < 30) {
                    // 目标在中心附近，前进
                    serial.send_command(100, 100, 0, 0);
                    cv::putText(display_frame, "Forward", cv::Point(10, 120), 
                               cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
                } else if (error_x > 0) {
                    // 目标在右边，右转
                    serial.send_command(80, 120, 0, 0);
                    cv::putText(display_frame, "Turn Right", cv::Point(10, 120), 
                               cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
                } else {
                    // 目标在左边，左转
                    serial.send_command(120, 80, 0, 0);
                    cv::putText(display_frame, "Turn Left", cv::Point(10, 120), 
                               cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
                }
            } else {
                serial.send_command(0, 0, 0, 0);
                cv::putText(display_frame, "No target", cv::Point(10, 90), 
                           cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
            }
            
            // 显示图像
            cv::imshow("YOLO Detection", display_frame);
            
            int key = cv::waitKey(1);
            
            if (key == 27) { // ESC
                stop_flag = true;
                break;
            }
            else if (key == 's' || key == 'S') {
                // 保存当前帧（带检测结果）
                std::string filename = "detection_results/result_" + 
                                      std::to_string(save_count++) + ".jpg";
                cv::imwrite(filename, display_frame);
                std::cout << "Saved detection result to: " << filename << std::endl;
            }
        }
    }
    
    // 清理
    serial.send_command(0, 0, 0, 0);
    serial.close_port();
    cv::destroyAllWindows();
    std::cout << "[Worker] YOLO detection thread stopped." << std::endl;
}

// --- Libcamera 辅助函数 ---
std::unique_ptr<CameraManager> cm;
std::shared_ptr<Camera> camera;
std::unique_ptr<CameraConfiguration> config;
std::unique_ptr<FrameBufferAllocator> allocator;
std::vector<std::unique_ptr<Request>> requests;

static void requestComplete(Request *request) {
    if (request->status() == Request::RequestCancelled) return;

    const std::map<const Stream *, FrameBuffer *> &buffers = request->buffers();
    FrameBuffer *buffer = buffers.begin()->second;
    const FrameBuffer::Plane &plane = buffer->planes()[0];
    
    void *data = mmap(NULL, plane.length, PROT_READ, MAP_SHARED, plane.fd.get(), 0);
    cv::Mat frame(480, 640, CV_8UC3, data);
    
    FrameData frame_data;
    frame_data.frame_rgb = frame.clone();
    frame_data.timestamp = request->metadata().get(controls::SensorTimestamp).value_or(0);
    
    munmap(data, plane.length);

    if (!stop_flag) {
        g_data_queue.push(std::move(frame_data));
    }

    if (stop_flag) return; 

    request->reuse(Request::ReuseBuffers);
    camera->queueRequest(request);
}

int main() {
    signal(SIGINT, signal_handler);

    // 1. 初始化相机
    cm = std::make_unique<CameraManager>();
    cm->start();
    if (cm->cameras().empty()) {
        std::cerr << "No cameras found!" << std::endl;
        return -1;
    }
    camera = cm->cameras()[0];
    camera->acquire();

    // 2. 配置相机
    config = camera->generateConfiguration({ StreamRole::Viewfinder });
    config->at(0).pixelFormat = formats::RGB888;
    config->at(0).size = Size(640, 480);
    if (config->validate() == CameraConfiguration::Invalid) {
        std::cerr << "Invalid config" << std::endl; 
        return -1;
    }
    camera->configure(config.get());

    // 3. 分配缓冲区
    allocator = std::make_unique<FrameBufferAllocator>(camera);
    allocator->allocate(config->at(0).stream());

    // 4. 创建请求
    Stream *stream = config->at(0).stream();
    for (const std::unique_ptr<FrameBuffer> &buffer : allocator->buffers(stream)) {
        std::unique_ptr<Request> request = camera->createRequest();
        request->addBuffer(stream, buffer.get());
        requests.push_back(std::move(request));
    }

    // 5. 连接信号
    camera->requestCompleted.connect(requestComplete);

    // 6. 启动工作线程
    std::thread worker(processing_worker);

    // 7. 启动相机
    ControlList controls;
    int64_t frame_time = 1000000 / 30; // 30 FPS
    controls.set(controls::FrameDurationLimits, { frame_time, frame_time });
    
    // 根据YOLO检测需求调整相机参数
    // 开启自动曝光可以提高适应性
    controls.set(controls::AeEnable, true);
    controls.set(controls::AeExposureMode, controls::ExposureNormal);
    controls.set(controls::AeMeteringMode, controls::MeteringCentreWeighted);
    
    // 如果需要固定曝光，可以注释上面三行，使用下面两行
    // controls.set(controls::AeEnable, false); 
    // controls.set(controls::ExposureTime, 35000); // 35ms 曝光
    
    camera->start(&controls);

    for (auto &req : requests) {
        camera->queueRequest(req.get());
    }

    std::cout << "==========================================" << std::endl;
    std::cout << ">>> YOLO Detection started." << std::endl;
    std::cout << ">>> Model: best.onnx" << std::endl;
    std::cout << ">>> Press ESC to stop." << std::endl;
    std::cout << ">>> Press S to save current frame." << std::endl;
    std::cout << "==========================================" << std::endl;
    
    while (!stop_flag) {
        std::this_thread::sleep_for(100ms);
    }
    
    std::cout << "\nCleaning up..." << std::endl;
    
    // 1. 停止相机
    camera->stop();
    camera->requestCompleted.disconnect(requestComplete);

    // 2. 发送毒丸
    FrameData poison_pill;
    poison_pill.stop = true;
    g_data_queue.push(poison_pill); 

    // 3. 等待线程
    if (worker.joinable()) {
        worker.join();
    }
    
    // 4. 释放资源
    requests.clear();
    allocator.reset();
    camera->release();
    camera.reset();
    cm->stop();

    std::cout << "Clean exit." << std::endl;
    return 0;
}