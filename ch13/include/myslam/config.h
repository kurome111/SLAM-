#pragma once
#ifndef MYSLAM_CONFIG_H
#define MYSLAM_CONFIG_H

#include <sstream>
#include <unordered_map>

#include "myslam/common_include.h"

namespace myslam {

namespace detail {

template <typename T>
T ParseConfigOverride(const std::string& value) {
    std::istringstream stream(value);
    T parsed{};
    stream >> parsed;
    if (stream.fail() || !stream.eof()) {
        throw std::runtime_error("invalid config override value: " + value);
    }
    return parsed;
}

template <>
inline std::string ParseConfigOverride<std::string>(
    const std::string& value) {
    return value;
}

}  // namespace detail

/**
 * 配置类，使用SetParameterFile确定配置文件
 * 然后用Get得到对应值
 * 单例模式
 */
class Config {
   private:
    static std::shared_ptr<Config> config_;
    static std::unordered_map<std::string, std::string> overrides_;
    cv::FileStorage file_;

    Config() {}  // private constructor makes a singleton
   public:
    ~Config();  // close the file when deconstructing

    // set a new config file
    static bool SetParameterFile(const std::string &filename);

    static void SetOverride(const std::string& key, const std::string& value);

    static void ClearOverrides();

    // access the parameter values
    template <typename T>
    static T Get(const std::string &key) {
        const auto override = overrides_.find(key);
        if (override != overrides_.end()) {
            return detail::ParseConfigOverride<T>(override->second);
        }
        return T(Config::config_->file_[key]);
    }

    template <typename T>
    static T GetOr(const std::string& key, const T& fallback) {
        const auto value = overrides_.find(key);
        if (value != overrides_.end()) return detail::ParseConfigOverride<T>(value->second);
        if (!config_ || !config_->file_.isOpened() || config_->file_[key].empty()) {
            return fallback;
        }
        return T(config_->file_[key]);
    }
};
}  // namespace myslam

#endif  // MYSLAM_CONFIG_H
