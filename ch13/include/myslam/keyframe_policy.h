#pragma once

#include <algorithm>
#include <cmath>

namespace myslam {

// Allow a tracked frame to replenish landmarks before the normal cooldown
// expires. Never rescue an already LOST pose by inserting it into the map.
inline bool NeedsEmergencyKeyframe(unsigned long frame_gap, int inliers,
                                   int good_threshold, int lost_threshold,
                                   double translation, double rotation,
                                   double min_translation, double min_rotation) {
    const int critical = lost_threshold +
        std::max(1, (good_threshold - lost_threshold) / 2);
    const bool meaningful_motion =
        translation >= std::max(0.01, min_translation * 0.25) ||
        rotation >= std::max(0.01, min_rotation * 0.25);
    return frame_gap >= 2 && inliers > lost_threshold && inliers <= critical &&
           std::isfinite(translation) && std::isfinite(rotation) && meaningful_motion;
}

}  // namespace myslam
