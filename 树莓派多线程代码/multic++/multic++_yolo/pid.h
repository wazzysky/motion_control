#ifndef PID_H
#define PID_H

#include <cmath>
#include <algorithm>

class PIDController {
public:
    // 构造函数：参数直接在这里初始化
    PIDController(float kp, float ki, float kd, float max_out, float max_i) 
        : kp_(kp), ki_(ki), kd_(kd), max_out_(max_out), max_i_(max_i), integral_(0.0f), prev_error_(0.0f) {}

    // 重置
    void reset() {
        integral_ = 0.0f;
        prev_error_ = 0.0f;
    }

    // 更新计算 (直接写在头文件里)
    float update(float error, float dt) {
        if (dt <= 0.0001f) return 0.0f;

        // P
        float p_out = kp_ * error;

        // I
        integral_ += error * dt;
        if (integral_ > max_i_) integral_ = max_i_;
        else if (integral_ < -max_i_) integral_ = -max_i_;
        float i_out = ki_ * integral_;

        // D
        float derivative = (error - prev_error_) / dt;
        float d_out = kd_ * derivative;

        prev_error_ = error;

        float output = p_out + i_out + d_out;

        // 限幅
        if (output > max_out_) output = max_out_;
        else if (output < -max_out_) output = -max_out_;

        return output;
    }

private:
    float kp_, ki_, kd_;
    float max_out_, max_i_;
    float integral_, prev_error_;
};

#endif // PID_H