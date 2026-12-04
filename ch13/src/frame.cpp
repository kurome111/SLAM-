/*
这里是一个帧（Frame）类的实现。该类表示视觉里程计中的一帧图像数据，
包含左图像、右图像、时间戳、位姿等信息。它还提供了线程安全的位姿设置和获取方法，以及关键帧的标记和
创建帧的工厂方法。该类使用了智能指针来管理内存，并使用互斥锁来保证多线程环境下的安全访问。

 */

#include "myslam/frame.h"

namespace myslam {

Frame::Frame(long id, double time_stamp, const SE3 &pose, const Mat &left, const Mat &right)
        : id_(id), time_stamp_(time_stamp), pose_(pose), left_img_(left), right_img_(right) {}

Frame::Ptr Frame::CreateFrame() {
    static long factory_id = 0;
    Frame::Ptr new_frame(new Frame);
    new_frame->id_ = factory_id++;
    return new_frame;
}

void Frame::SetKeyFrame() {
    static long keyframe_factory_id = 0;
    is_keyframe_ = true;
    keyframe_id_ = keyframe_factory_id++;
}

}
