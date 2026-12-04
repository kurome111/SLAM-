#include "myslam/config.h"

namespace myslam {

bool Config::SetParameterFile(const std::string &filename) {
    if (config_ == nullptr)
        config_ = std::shared_ptr<Config>(new Config);
    config_->file_ = cv::FileStorage(filename.c_str(), cv::FileStorage::READ);
    if (config_->file_.isOpened() == false) {
        LOG(ERROR) << "parameter file " << filename << " does not exist.";
        config_->file_.release();
        return false;
    }
    return true;
}

void Config::SetOverride(const std::string& key, const std::string& value) {
    overrides_[key] = value;
}

void Config::ClearOverrides() { overrides_.clear(); }

Config::~Config() {
    if (file_.isOpened())
        file_.release();
}

std::shared_ptr<Config> Config::config_ = nullptr;
std::unordered_map<std::string, std::string> Config::overrides_;

}
