#include <cmath>
#include <iostream>
#include <stdexcept>

#include "myslam/config.h"

int main() {
    myslam::Config::ClearOverrides();
    myslam::Config::SetOverride("test.integer", "42");
    myslam::Config::SetOverride("test.double", "1.25");
    myslam::Config::SetOverride("test.string", "/tmp/output path");

    if (myslam::Config::Get<int>("test.integer") != 42) return 1;
    if (std::abs(myslam::Config::Get<double>("test.double") - 1.25) > 1e-9) {
        return 2;
    }
    if (myslam::Config::Get<std::string>("test.string") !=
        "/tmp/output path") {
        return 3;
    }

    myslam::Config::SetOverride("test.invalid", "12x");
    try {
        static_cast<void>(myslam::Config::Get<int>("test.invalid"));
    } catch (const std::runtime_error&) {
        std::cout << "Config overrides parsed correctly" << std::endl;
        return 0;
    }
    return 4;
}
