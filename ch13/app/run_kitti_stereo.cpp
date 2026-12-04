//
// 这是一个使用gflags库的C++程序，用于运行视觉里程计（Visual Odometry）算法。
// 程序从命令行参数中读取配置文件路径，并初始化视觉里程计对象，然后运行该对象的主要功能。
//

#include <algorithm>

#include <gflags/gflags.h>
#include <glog/logging.h>
#include "myslam/config.h"
#include "myslam/visual_odometry.h"

DEFINE_string(config_file, "./config/default.yaml", "config file path");
DEFINE_string(dataset_dir, "", "override dataset_dir from the config file");
DEFINE_string(output_dir, "", "override output_dir from the config file");
DEFINE_int32(max_frames, -2,
             "override max_frames; -2 keeps the config file value");
DEFINE_string(set, "",
              "comma-separated config overrides: --set=key=value,key2=value2");
DEFINE_int32(log_level, 0,
             "minimum glog severity: 0=INFO, 1=WARNING, 2=ERROR");

namespace {

bool ApplyOverride(const std::string& assignment) {
    const std::size_t separator = assignment.find('=');
    if (separator == std::string::npos || separator == 0) {
        LOG(ERROR) << "Invalid --set value '" << assignment
                   << "'; expected key=value";
        return false;
    }
    myslam::Config::SetOverride(assignment.substr(0, separator),
                                assignment.substr(separator + 1));
    return true;
}

bool ApplyOverrides(const std::string& assignments) {
    std::size_t begin = 0;
    while (begin < assignments.size()) {
        const std::size_t end = assignments.find(',', begin);
        const std::string assignment = assignments.substr(
            begin, end == std::string::npos ? std::string::npos : end - begin);
        if (!assignment.empty() && !ApplyOverride(assignment)) return false;
        if (end == std::string::npos) break;
        begin = end + 1;
    }
    return true;
}

}  // namespace

int main(int argc, char **argv) {
    google::InitGoogleLogging(argv[0]);
    FLAGS_logtostderr = true;
    google::ParseCommandLineFlags(&argc, &argv, true);
    FLAGS_minloglevel = std::max(0, std::min(2, FLAGS_log_level));

    myslam::Config::ClearOverrides();
    if (!FLAGS_dataset_dir.empty()) {
        myslam::Config::SetOverride("dataset_dir", FLAGS_dataset_dir);
    }
    if (!FLAGS_output_dir.empty()) {
        myslam::Config::SetOverride("output_dir", FLAGS_output_dir);
    }
    if (FLAGS_max_frames != -2) {
        myslam::Config::SetOverride("max_frames",
                                    std::to_string(FLAGS_max_frames));
    }
    if (!FLAGS_set.empty() && !ApplyOverrides(FLAGS_set)) {
        google::ShutdownGoogleLogging();
        return 2;
    }

    myslam::VisualOdometry::Ptr vo(
        new myslam::VisualOdometry(FLAGS_config_file));
    if (!vo->Init()) {
        LOG(ERROR) << "Failed to initialize stereo SLAM";
        google::ShutdownGoogleLogging();
        return 1;
    }
    vo->Run();

    google::ShutdownGoogleLogging();
    return 0;
}
