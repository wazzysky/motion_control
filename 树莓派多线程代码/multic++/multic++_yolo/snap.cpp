#include <iostream>
#include <thread>
#include <atomic>
#include <csignal>
#include <string>
#include <libcamera/libcamera.h>
#include <sys/mman.h>
#include <opencv2/opencv.hpp>
#include <unistd.h>

#include "utils/thread_safe_queue.h"

using namespace libcamera;

// --- 配置 ---
#define FRAME_WIDTH  224
#define FRAME_HEIGHT 224

struct FrameData {
    cv::Mat frame;
    bool stop = false;
};

std::atomic<bool> stop_flag(false);
ThreadSafeQueue<FrameData> g_data_queue(2);

// 数据采集线程
void processing_worker() {
    std::string folder = "dataset_capture/";

    std::cout << ">>> [Data Collection Mode] Running..." << std::endl;
    std::cout << ">>> Press 's' to save image." << std::endl;
    std::cout << ">>> Press 'ESC' to quit." << std::endl;

    int save_count = 0; // 图片编号计数器
    cv::Mat swapped_frame;
    
    while (true) {
        FrameData data;
        g_data_queue.wait_and_pop(data);
        if (data.stop) break;
        if (data.frame.empty()) continue;

        // 1. 显示画面
        // 直接显示原始画面，不做任何画圈标记，保证所见即所得
        cv::cvtColor(data.frame, swapped_frame, cv::COLOR_BGR2RGB);
        cv::imshow("Data Collection (Swapped)", swapped_frame);
        
        // 2. 按键处理
        char key = cv::waitKey(1);
        
        // ESC 退出
        if (key == 27) { 
            stop_flag = true; 
            break; 
        }
        
        // 's' 键保存
        if (key == 's' || key == 'S') {
            std::string filename = folder + "data_" + std::to_string(save_count++) + ".jpg";
            
            // 直接保存当前帧
            // OpenCV imwrite 默认保存为 BGR，因为我们的数据显示正常，说明数据本身适配 OpenCV
            cv::imwrite(filename, swapped_frame);
            
            std::cout << ">>> [Saved] " << filename << " (Count: " << save_count << ")" << std::endl;
        }
    }
}

// --- Libcamera 驱动 (保持不变) ---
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
    fd.frame = frame.clone(); // 克隆数据
    munmap(data, plane.length);
    
    if (!stop_flag) g_data_queue.push(std::move(fd));
    if (!stop_flag) { request->reuse(Request::ReuseBuffers); camera->queueRequest(request); }
}

void signal_handler(int) { stop_flag = true; }

int main() {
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

    // 保持与 run_color 一致的相机参数
    ControlList controls;
    int64_t frame_time = 1000000 / 60; 
    controls.set(controls::FrameDurationLimits, { frame_time, frame_time });
    controls.set(controls::AeEnable, false);     
    controls.set(controls::ExposureTime, 10000); 
    controls.set(controls::AnalogueGain, 4.0);   
    camera->start(&controls); 

    for (auto &req : requests) camera->queueRequest(req.get());

    while (!stop_flag) std::this_thread::sleep_for(std::chrono::milliseconds(100));

    camera->stop();
    camera->requestCompleted.disconnect(requestComplete);
    FrameData pill; pill.stop = true; g_data_queue.push(pill);
    worker.join();
    cv::destroyAllWindows();
    camera->release();
    cm->stop();
    return 0;
}