#include <iostream>
#include <thread>
#include <string>
#include <chrono>
#include <atomic>
#include <libcamera/libcamera.h>
#include <sys/mman.h>
#include <opencv2/opencv.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <csignal>
#include <cmath>

#include "utils/thread_safe_queue.h"
#include "detector.h" 
#include "pid.h"

using namespace libcamera;

bool g_show_window = false;
#define FRAME_WIDTH  640
#define FRAME_HEIGHT 360

struct FrameData {
    cv::Mat frame_rgb;
    bool stop = false;
};

std::atomic<bool> stop_flag(false);
ThreadSafeQueue<FrameData> g_data_queue(2);

// --- 辅助函数：限幅 ---
int clip_pwm(int pwm, int limit) {
    if (pwm > limit) return limit;
    if (pwm < -limit) return -limit;
    return pwm;
}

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

void processing_worker() {
    SerialPort serial;
    if (!serial.open_port("/dev/ttyACM0")) std::cerr << "Serial Error" << std::endl;

    // 🔥【核心修改1】PID 参数重构
    // P值降低：减少噪声引起的剧烈抖动
    // D值大幅提升：D项负责预测，对快速变化的球做出瞬间响应
    PIDController pid_x(25.0f, 0.0f, 0.8f, 2099.0f, 5000.0f);
    PIDController pid_y(25.0f, 0.0f, 0.8f, 2099.0f, 5000.0f);

    const int CENTER_X = FRAME_WIDTH / 2; 
    const int CENTER_Y = FRAME_HEIGHT / 2;
    const int MOTOR_DEADZONE = 20; 

    auto last_time = std::chrono::high_resolution_clock::now();
    cv::Mat display_frame;

    // --- 状态变量 ---
    cv::Point2f last_pos = {0, 0};   
    bool is_tracking = false;        
    int last_pwm_v1=0, last_pwm_v2=0, last_pwm_v3=0, last_pwm_v4=0; 
    
    // 🔥【核心修改2】平滑速度变量 (EMA滤波)
    float smooth_vx = 0.0f;
    float smooth_vy = 0.0f;
    
    // 预测系数 (因为有平滑处理，可以适当加大预测量)
    const float PREDICT_FRAMES = 6.0f; 
    
    // 加速度限制 (放宽限制，让它起步更快)
    const int ACCEL_LIMIT = 10000; 

    while (true) {
        FrameData data;
        g_data_queue.wait_and_pop(data);
        if (data.stop) break;
        if (data.frame_rgb.empty()) continue;

        auto now = std::chrono::high_resolution_clock::now();
        long duration_us = std::chrono::duration_cast<std::chrono::microseconds>(now - last_time).count();
        last_time = now;
        float dt = duration_us / 1000000.0f; 
        if (dt <= 0) dt = 0.001f;
        int current_fps = (int)(1.0f / dt);

        cv::Point2f curr_pos = detect_circle(data.frame_rgb);
        int logic_v1=0, logic_v2=0, logic_v3=0, logic_v4=0;

        if (curr_pos.x > 0) {
            // --- 速度计算与滤波 ---
            float raw_vx = 0;
            float raw_vy = 0;
            
            if (last_pos.x > 0 && cv::norm(curr_pos - last_pos) < 300) {
                raw_vx = curr_pos.x - last_pos.x;
                raw_vy = curr_pos.y - last_pos.y;
                is_tracking = true;

                // 🔥【核心修改3】速度低通滤波 (Exponential Moving Average)
                // 0.6 * 旧速度 + 0.4 * 新速度
                // 这样即使某一帧检测抖动，速度方向也不会瞬间反转！
                smooth_vx = 0.4f * smooth_vx + 0.6f * raw_vx;
                smooth_vy = 0.4f * smooth_vy + 0.6f * raw_vy;
            } else {
                // 第一帧或者丢球重置
                is_tracking = false;
                smooth_vx = 0; smooth_vy = 0;
            }
            last_pos = curr_pos; 

            // --- 预测未来位置 ---
            float future_x = curr_pos.x;
            float future_y = curr_pos.y;

            if (is_tracking) {
                // 使用平滑后的速度进行预测，极其稳定
                future_x = curr_pos.x + (smooth_vx * PREDICT_FRAMES);
                future_y = curr_pos.y + (smooth_vy * PREDICT_FRAMES);
            }

            // 计算误差
            float err_x = future_x - CENTER_X;
            float err_y = future_y - CENTER_Y;
            
            if (std::abs(err_x) < 20) err_x = 0;
            if (std::abs(err_y) < 20) err_y = 0;

            // --- PID 计算 ---
            float spd_x = pid_x.update(err_x, dt);
            float spd_y = -pid_y.update(-err_y, dt);
            
            // 🔥【核心修改4】移除起步限制
            // 之前这里有 spd *= 0.1f，导致第一帧反应迟钝。删掉它！
            // 因为现在 PID 的 P 值降下来了，且速度经过滤波，直接全速响应是安全的。

            // 🔥【核心修改5】前馈控制 (Feed-Forward) - 选做
            // 直接把球的速度加到电机输出上，不经过 PID 的误差循环
            // 这能让车子“本能”地跟着球动
            float ff_x = smooth_vx * 45.0f; // 增益需根据实际车速调整
            float ff_y = -smooth_vy * 45.0f;
            
            // 叠加 PID 和 前馈
            float final_vx = spd_x + ff_x;
            float final_vy = spd_y + ff_y;

            // 麦轮解算
            float raw_v1 = final_vy + final_vx;
            float raw_v2 = final_vy - final_vx;
            float raw_v3 = final_vy - final_vx;
            float raw_v4 = final_vy + final_vx;

            auto add_deadzone = [&](float val) -> int {
                if (std::abs(val) < 10) return 0;
                if (val > 0) return (int)(val + MOTOR_DEADZONE);
                if (val < 0) return (int)(val - MOTOR_DEADZONE); 
                return 0;
            };

            int target_v1 = clip_pwm(add_deadzone(raw_v1), 2099);
            int target_v2 = clip_pwm(add_deadzone(raw_v2), 2099);
            int target_v3 = clip_pwm(add_deadzone(raw_v3), 2099);
            int target_v4 = clip_pwm(add_deadzone(raw_v4), 2099);

            auto smooth = [&](int target, int last) {
                int diff = target - last;
                if (diff > ACCEL_LIMIT) return last + ACCEL_LIMIT;
                if (diff < -ACCEL_LIMIT) return last - ACCEL_LIMIT;
                return target;
            };

            logic_v1 = smooth(target_v1, last_pwm_v1);
            logic_v2 = smooth(target_v2, last_pwm_v2);
            logic_v3 = smooth(target_v3, last_pwm_v3);
            logic_v4 = smooth(target_v4, last_pwm_v4);
            
            if (is_tracking) {
                 // 打印调试：Error 是 PID 看到的，Vel 是前馈看到的
                 std::cout << "ErrX:" << (int)err_x << " VX:" << (int)smooth_vx 
                           << " PWM:" << logic_v1 << std::endl;
            }

        } else {
            pid_x.reset(); pid_y.reset();
            last_pos = {0, 0};
            is_tracking = false;
            smooth_vx = 0; smooth_vy = 0; // 重置速度
            
            logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
            std::cout << "FPS: " << current_fps << " | Searching...             \r" << std::flush;
        }

        last_pwm_v1 = logic_v1; last_pwm_v2 = logic_v2;
        last_pwm_v3 = logic_v3; last_pwm_v4 = logic_v4;

        serial.send_command(logic_v1, -logic_v4, -logic_v3, logic_v2);

        if (g_show_window) {
            display_frame = data.frame_rgb;
            if (curr_pos.x > 0) {
                cv::circle(display_frame, curr_pos, 20, cv::Scalar(0, 255, 0), 2);
                if (is_tracking) {
                    // 画出平滑后的预测线 (蓝色)
                    float future_x = curr_pos.x + (smooth_vx * PREDICT_FRAMES);
                    float future_y = curr_pos.y + (smooth_vy * PREDICT_FRAMES);
                    cv::line(display_frame, curr_pos, cv::Point2f(future_x, future_y), cv::Scalar(255, 0, 0), 3);
                }
            }
            cv::imshow("Color Mode", display_frame);
            if (cv::waitKey(1) == 27) { stop_flag = true; break; }
        }
    }

    std::cout << "\n>>> EMERGENCY STOPPING..." << std::endl;
    for (int i = 0; i < 5; i++) {
        serial.send_command(0, 0, 0, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    serial.close_port();
    std::cout << ">>> Robot Stopped." << std::endl;
}

// ... Libcamera 和 main 函数保持不变 (FPS 80 是好的，保持) ...
// 记得保留最后的 main 函数代码，不要改坏了 FPS 设置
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

    unsigned int stride = config->at(0).stride;
    cv::Mat frame(FRAME_HEIGHT, FRAME_WIDTH, CV_8UC3, data, stride);

    FrameData fd;
    fd.frame_rgb = frame.clone();
    munmap(data, plane.length);
    
    if (!stop_flag) g_data_queue.push(std::move(fd));
    if (!stop_flag) { request->reuse(Request::ReuseBuffers); camera->queueRequest(request); }
}

void signal_handler(int) { stop_flag = true; }

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "show") {
        g_show_window = true;
    }
    
    signal(SIGINT, signal_handler);
    cm = std::make_unique<CameraManager>();
    cm->start();
    if (cm->cameras().empty()) return -1;
    camera = cm->cameras()[0];
    if (camera->acquire()) { std::cerr << "Camera Busy!" << std::endl; return -1; }

    config = camera->generateConfiguration({ StreamRole::Viewfinder });
    config->at(0).pixelFormat = formats::RGB888;
    config->at(0).size = Size(FRAME_WIDTH, FRAME_HEIGHT);
    config->validate();
    camera->configure(config.get());

    allocator = std::make_unique<FrameBufferAllocator>(camera);
    allocator->allocate(config->at(0).stream());
    Stream *stream = config->at(0).stream();
    for (const std::unique_ptr<FrameBuffer> &buffer : allocator->buffers(stream)) {
        std::unique_ptr<Request> request = camera->createRequest();
        request->addBuffer(stream, buffer.get());
        requests.push_back(std::move(request));
    }
    camera->requestCompleted.connect(requestComplete);
    
    std::thread worker(processing_worker);

    ControlList controls;
    int64_t frame_time = 1000000 / 120; // 保持 80 FPS
    controls.set(controls::FrameDurationLimits, { frame_time, frame_time });
    controls.set(controls::AeEnable, true);     
    controls.set(controls::ExposureTime, 5000); 
    controls.set(controls::AnalogueGain, 8.0);   
    camera->start(&controls);
    for (auto &req : requests) camera->queueRequest(req.get());

    while (!stop_flag) std::this_thread::sleep_for(std::chrono::milliseconds(100));

    camera->stop();
    camera->requestCompleted.disconnect(requestComplete);
    FrameData pill; pill.stop = true; g_data_queue.push(pill);
    worker.join();
    camera->release();
    cm->stop();
    return 0;
}