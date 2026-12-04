/*
这里是地图（Map）类的实现。该类负责管理所有的关键帧（KeyFrame）和地图点（MapPoint），
包括插入新的关键帧和地图点、获取所有关键帧和地图点、获取激活的关键帧和地图点，以及清理不再被观测的
地图点。它还负责维护当前帧，并根据需要移除旧的关键帧以保持活跃关键帧的数量。
 */

#include "myslam/map.h"
#include "myslam/config.h"
#include "myslam/feature.h"

#include <unordered_set>

namespace myslam {

Map::Map() {
    landmark_culling_age_ =
        std::max(1, Config::Get<int>("map.landmark_culling_age"));
}

void Map::InsertKeyFrame(Frame::Ptr frame) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    if (!wheel_anchor_ && frame->has_wheel_odometry_) wheel_anchor_ = frame;
    current_frame_ = frame;
    if (keyframes_.find(frame->keyframe_id_) == keyframes_.end()) {
        keyframes_.insert(make_pair(frame->keyframe_id_, frame));
        active_keyframes_.insert(make_pair(frame->keyframe_id_, frame));
    } else {
        keyframes_[frame->keyframe_id_] = frame;
        active_keyframes_[frame->keyframe_id_] = frame;
    }

    if (active_keyframes_.size() > num_active_keyframes_) {
        RemoveOldKeyframe();
    }
}

void Map::InsertMapPoint(MapPoint::Ptr map_point) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    if (landmarks_.find(map_point->id_) == landmarks_.end()) {
        landmarks_.insert(make_pair(map_point->id_, map_point));
        active_landmarks_.insert(make_pair(map_point->id_, map_point));
    } else {
        landmarks_[map_point->id_] = map_point;
        active_landmarks_[map_point->id_] = map_point;
    }
}

bool Map::MergeMapPoints(MapPoint::Ptr target, MapPoint::Ptr source) {
    if (!target || !source || target == source) return false;

    {
        std::unique_lock<std::mutex> lck(data_mutex_);
        if (landmarks_.count(target->id_) == 0 ||
            landmarks_.count(source->id_) == 0) {
            return false;
        }
    }

    const auto source_observations = source->GetObs();
    for (const auto& weak_observation : source_observations) {
        const auto observation = weak_observation.lock();
        if (!observation) continue;
        source->RemoveObservation(observation);
        observation->map_point_ = target;
        target->AddObservation(observation);
    }

    std::unique_lock<std::mutex> lck(data_mutex_);
    landmarks_.erase(source->id_);
    active_landmarks_.erase(source->id_);
    return true;
}

void Map::RemoveOldKeyframe() {
    if (current_frame_ == nullptr) return;
    // 寻找与当前帧最近与最远的两个关键帧
    double max_dis = 0, min_dis = 9999;
    double max_kf_id = 0, min_kf_id = 0;
    auto Twc = current_frame_->Pose().inverse();
    for (auto& kf : active_keyframes_) {
        if (kf.second == current_frame_) continue;
        auto dis = (kf.second->Pose() * Twc).log().norm();
        if (dis > max_dis) {
            max_dis = dis;
            max_kf_id = kf.first;
        }
        if (dis < min_dis) {
            min_dis = dis;
            min_kf_id = kf.first;
        }
    }

    const double min_dis_th = 0.2;  // 最近阈值
    Frame::Ptr frame_to_remove = nullptr;
    if (min_dis < min_dis_th) {
        // 如果存在很近的帧，优先删掉最近的
        frame_to_remove = keyframes_.at(min_kf_id);
    } else {
        // 删掉最远的
        frame_to_remove = keyframes_.at(max_kf_id);
    }

    LOG(INFO) << "remove keyframe " << frame_to_remove->keyframe_id_;
    // Remove the keyframe from the local window, but retain its observations.
    // Global BA and relocalization need the complete historical observation
    // graph even after a keyframe is no longer locally active.
    active_keyframes_.erase(frame_to_remove->keyframe_id_);
    RefreshActiveLandmarksUnlocked();
    CleanMapUnlocked();
}

void Map::RefreshActiveLandmarksUnlocked() {
    active_landmarks_.clear();
    for (const auto& item : landmarks_) {
        const auto observations = item.second->GetObs();
        for (const auto& weak_observation : observations) {
            const auto observation = weak_observation.lock();
            if (!observation) continue;
            const auto frame = observation->frame_.lock();
            if (frame && active_keyframes_.count(frame->keyframe_id_) != 0) {
                active_landmarks_[item.first] = item.second;
                break;
            }
        }
    }
}

void Map::CleanMap() {
    std::unique_lock<std::mutex> lck(data_mutex_);
    CleanMapUnlocked();
}

void Map::CleanMapUnlocked() {
    int cnt_landmark_removed = 0;
    for (auto iter = landmarks_.begin(); iter != landmarks_.end();) {
        const auto& map_point = iter->second;
        map_point->RemoveExpiredObservations();

        const Vec3 position = map_point->Pos();
        const auto observations = map_point->GetObs();
        std::vector<Feature::Ptr> live_observations;
        std::unordered_set<unsigned long> observing_keyframes;
        unsigned long newest_observing_keyframe = 0;
        for (const auto& weak_observation : observations) {
            const auto observation = weak_observation.lock();
            if (!observation) continue;
            live_observations.push_back(observation);
            const auto frame = observation->frame_.lock();
            if (!frame || !frame->is_keyframe_) continue;
            observing_keyframes.insert(frame->keyframe_id_);
            newest_observing_keyframe =
                std::max(newest_observing_keyframe, frame->keyframe_id_);
        }

        const bool invalid = !position.allFinite() || map_point->is_outlier_;
        const bool unsupported =
            live_observations.empty() || observing_keyframes.empty();
        const bool stale_low_support =
            current_frame_ && observing_keyframes.size() <= 1 &&
            current_frame_->keyframe_id_ >
                newest_observing_keyframe + landmark_culling_age_;
        if (!invalid && !unsupported && !stale_low_support) {
            ++iter;
            continue;
        }

        // A point that has simply left the active window is still useful in
        // the persistent map and for loop/relocalization. Only remove it from
        // the active set. Invalid and persistently weak points are discarded
        // from both maps below.
        if (unsupported && !invalid) {
            active_landmarks_.erase(iter->first);
            ++iter;
            ++cnt_landmark_removed;
            continue;
        }

        map_point->is_outlier_ = true;
        for (const auto& observation : live_observations) {
            map_point->RemoveObservation(observation);
        }
        active_landmarks_.erase(iter->first);
        iter = landmarks_.erase(iter);
        ++cnt_landmark_removed;
    }
    LOG(INFO) << "Removed or deactivated " << cnt_landmark_removed
              << " invalid or weak landmarks";
}

}  // namespace myslam
