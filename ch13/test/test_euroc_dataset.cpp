#include <cmath>
#include <iostream>

#include "myslam/dataset.h"

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: test_euroc_dataset DATASET_PATH" << std::endl;
        return 1;
    }

    myslam::Dataset dataset(argv[1], 1);
    if (!dataset.Init()) return 2;

    const auto left_camera = dataset.GetCamera(0);
    const auto right_camera = dataset.GetCamera(1);
    if (left_camera->baseline_ < 0.10 || left_camera->baseline_ > 0.12 ||
        std::abs(right_camera->pose().translation().x() +
                 left_camera->baseline_) > 1e-4) {
        std::cerr << "unexpected rectified stereo baseline" << std::endl;
        return 3;
    }

    const auto frame = dataset.NextFrame();
    if (!frame || frame->left_img_.empty() || frame->right_img_.empty()) {
        std::cerr << "failed to load first stereo frame" << std::endl;
        return 4;
    }
    if (frame->left_img_.size() != cv::Size(376, 240) ||
        frame->right_img_.size() != cv::Size(376, 240)) {
        std::cerr << "unexpected rectified image size" << std::endl;
        return 5;
    }
    if (frame->time_stamp_ <= 0.0) {
        std::cerr << "timestamp was not loaded" << std::endl;
        return 6;
    }

    std::cout << "EuRoC first frame loaded: " << frame->left_img_.cols << "x"
              << frame->left_img_.rows << ", baseline="
              << left_camera->baseline_ << " m" << std::endl;
    return 0;
}
