#include <deque>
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
#include <iomanip>

#include "utils/thread_safe_queue.h"
#include "yolo_detect.h" 
// #include "pid.h" // 不再需要 PID

using namespace libcamera;

// --- 配置 ---
bool g_show_window = false;
#define FRAME_WIDTH  640
#define FRAME_HEIGHT 360
// -----------

struct FrameData {
    cv::Mat frame_rgb;
    bool stop = false;
};

std::atomic<bool> stop_flag(false);
ThreadSafeQueue<FrameData> g_data_queue(2); // 队列长度设小，保证取到的是最新帧

// --- 辅助函数：限幅 ---
int clip_pwm(int pwm, int limit) {
    if (pwm > limit) return limit;
    if (pwm < -limit) return -limit;
    return pwm;
}

// 串口类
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

    // 初始化 YOLO (确保 best.onnx 在运行目录)
    static YoloDetector yolo_net("best.onnx", 0.45, 0.45);
    std::cout << ">>> [Mode] YOLO: Lock & Rush + Auto Brake" << std::endl;

    const int CENTER_X = FRAME_WIDTH / 2; 
    const int CENTER_Y = FRAME_HEIGHT / 2;
    const int MOTOR_DEADZONE = 50; 

    // 🔥【YOLO 特有参数调整】
    // YOLO 帧率低 (约20-30fps)，所以观察帧数要少，否则反应太慢
    const int OBSERVATION_FRAMES = 3; 
    
    // 防抖：允许 YOLO 偶尔一帧没检测到
    const int MAX_LOST_TOLERANCE = 2; 

    // 预测系数：保持 800，确保打出屏幕外，全速追击
    const float PREDICT_FACTOR = 800.0f; 
    const int MAX_PWM = 2099;

    // 🔥【刹车参数调整】
    // YOLO 帧率低，所以倒计时数值要减小
    // 假设 30FPS，15帧 = 0.5秒
    const int MAX_RUSH_FRAMES = 15; 

    // 状态机变量
    std::deque<cv::Point2f> history;
    int lost_frames_count = 0; 
    bool is_locked = false;       
    int rush_timer = 0; 

    int locked_pwm_v1 = 0;        
    int locked_pwm_v2 = 0;
    int locked_pwm_v3 = 0;
    int locked_pwm_v4 = 0;

    // 调试与显示
    cv::Mat bgr_frame;
    cv::Mat display_frame;
    auto last_time = std::chrono::high_resolution_clock::now();
    float fps_filtered = 0.0f;
    float debug_dist = 0;

    while (true) {
        FrameData data;
        g_data_queue.wait_and_pop(data);
        if (data.stop) break;
        if (data.frame_rgb.empty()) continue;

        // 计算 FPS
        auto now = std::chrono::high_resolution_clock::now();
        float dt = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_time).count() / 1000.0f;
        last_time = now;
        if (dt <= 0) dt = 0.001f;
        float current_fps = 1.0f / dt;
        fps_filtered = 0.9f * fps_filtered + 0.1f * current_fps;

        // 转 BGR (YOLO 需要 BGR 格式)
        cv::cvtColor(data.frame_rgb, bgr_frame, cv::COLOR_RGB2BGR);

        // YOLO 推理
        cv::Point2f curr_pos = yolo_net.detect(bgr_frame);
        
        int logic_v1=0, logic_v2=0, logic_v3=0, logic_v4=0;

        // ==========================================
        // 核心状态机 (与 Color 方案一致)
        // ==========================================

        // 1. 锁定冲刺状态
        if (is_locked) {
             rush_timer++; 
             if (rush_timer > MAX_RUSH_FRAMES) {
                 // 超时停车
                 is_locked = false;
                 history.clear();
                 logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
                 std::cout << "FPS:" << (int)fps_filtered << " | [TIMEOUT] Rush Finished." << std::endl;
             } 
             else {
                 // 盲飞
                 logic_v1 = locked_pwm_v1;
                 logic_v2 = locked_pwm_v2;
                 logic_v3 = locked_pwm_v3;
                 logic_v4 = locked_pwm_v4;
                 std::cout << "FPS:" << (int)fps_filtered << " | [RUSHING] " << rush_timer << "/" << MAX_RUSH_FRAMES 
                           << " | PWM: " << logic_v1 << std::endl;
             }
        }
        // 2. 检测到目标 (追踪状态)
        else if (curr_pos.x > 0) {
            
            lost_frames_count = 0;
            history.push_back(curr_pos);
            if (history.size() > OBSERVATION_FRAMES + 1) history.pop_front();

            if (history.size() <= OBSERVATION_FRAMES) {
                // 攒数据中
                logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
            }
            else {
                // Head-to-Tail 总位移计算
                cv::Point2f p_head = history.back();
                cv::Point2f p_tail = history.front();
                
                float total_dx = p_head.x - p_tail.x;
                float total_dy = p_head.y - p_tail.y;
                float total_dist = std::sqrt(total_dx*total_dx + total_dy*total_dy);
                debug_dist = total_dist;

                // 🔥 YOLO 版触发条件：
                // 因为 FPS 低，两帧之间的位移会比 Color 版大，所以 10 像素很容易达到
                // 这里稍微设大一点，比如 15，防止误判
                if (total_dist > 15.0f) {
                    
                    // 归一化方向
                    float dir_x = total_dx / total_dist;
                    float dir_y = total_dy / total_dist;

                    // 投射超远靶点
                    float target_x = curr_pos.x + (dir_x * PREDICT_FACTOR);
                    float target_y = curr_pos.y + (dir_y * PREDICT_FACTOR);

                    // 计算驱动向量
                    float drive_x = target_x - CENTER_X;
                    float drive_y = target_y - CENTER_Y;
                    float drive_norm = std::sqrt(drive_x*drive_x + drive_y*drive_y);
                    
                    // 全速 PWM
                    float final_vx = (drive_x / drive_norm) * MAX_PWM;
                    float final_vy = -(drive_y / drive_norm) * MAX_PWM; // Y轴反向 (同 Color 版)

                    // 麦轮解算
                    float raw_v1 = final_vy + final_vx;
                    float raw_v2 = final_vy - final_vx;
                    float raw_v3 = final_vy - final_vx;
                    float raw_v4 = final_vy + final_vx;
                    
                    auto add_deadzone = [&](float val) -> int {
                        if (std::abs(val) < 10) return 0;
                        return (int)val; 
                    };

                    locked_pwm_v1 = clip_pwm(add_deadzone(raw_v1), MAX_PWM);
                    locked_pwm_v2 = clip_pwm(add_deadzone(raw_v2), MAX_PWM);
                    locked_pwm_v3 = clip_pwm(add_deadzone(raw_v3), MAX_PWM);
                    locked_pwm_v4 = clip_pwm(add_deadzone(raw_v4), MAX_PWM);
                    
                    // 锁定！
                    is_locked = true;
                    rush_timer = 0;
                    
                    logic_v1 = locked_pwm_v1;
                    logic_v2 = locked_pwm_v2;
                    logic_v3 = locked_pwm_v3;
                    logic_v4 = locked_pwm_v4;

                    std::cout << ">>> YOLO LOCK! Dist:" << total_dist << " PWM:" << logic_v1 << std::endl;
                } else {
                    // 还没触发
                    logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
                    std::cout << "FPS:" << (int)fps_filtered << " | [WAIT] Dist:" << (int)total_dist << std::endl;
                }
            }
        }
        // 3. 目标丢失 (容错)
        else {
            lost_frames_count++;
            if (lost_frames_count <= MAX_LOST_TOLERANCE) {
                // 缓冲期，保持静默
                logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
                std::cout << "FPS:" << (int)fps_filtered << " | [BUF] Lost " << lost_frames_count << std::endl;
            } else {
                if (!history.empty()) std::cout << "FPS:" << (int)fps_filtered << " | [RESET] Target Lost." << std::endl;
                history.clear();
                is_locked = false;
                logic_v1 = 0; logic_v2 = 0; logic_v3 = 0; logic_v4 = 0;
            }
        }

        // 硬件映射层 (保持与 Color 版一致)
        serial.send_command(logic_v1, -logic_v4, -logic_v3, logic_v2);

        // 可视化
        if (g_show_window) {
            display_frame = bgr_frame;
            
            if (curr_pos.x > 0) {
                cv::circle(display_frame, curr_pos, 10, cv::Scalar(0, 255, 0), 2);
            }
            // 画出历史轨迹
            if (history.size() >= 2) {
                for (size_t i = 1; i < history.size(); ++i) {
                    cv::line(display_frame, history[i-1], history[i], cv::Scalar(0, 255, 255), 2);
                }
            }
            // 状态显示
            if (is_locked) {
                cv::putText(display_frame, "YOLO LOCKED", cv::Point(50, 50), 
                            cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 3);
                int bar_width = (int)((float)rush_timer / MAX_RUSH_FRAMES * FRAME_WIDTH);
                cv::rectangle(display_frame, cv::Point(0, FRAME_HEIGHT-20), 
                              cv::Point(bar_width, FRAME_HEIGHT), cv::Scalar(0, 0, 255), -1);
            }

            cv::imshow("YOLO Mode", display_frame);
            if (cv::waitKey(1) == 27) { stop_flag = true; break; }
        }
    }
    
    // 退出逻辑
    std::cout << "\n>>> EMERGENCY STOPPING..." << std::endl;
    for (int i = 0; i < 5; i++) {
        serial.send_command(0, 0, 0, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    serial.close_port();
    std::cout << ">>> Robot Stopped." << std::endl;
}

// --- Libcamera 基础结构 (保持不变) ---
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
    // YOLO 模式下不需要太高的采集帧率，30-60 足够
    int64_t frame_time = 1000000 / 60; 
    controls.set(controls::FrameDurationLimits, { frame_time, frame_time });
    controls.set(controls::AeEnable, true);     
    controls.set(controls::ExposureTime, 5000); // 保持低曝光防拖影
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