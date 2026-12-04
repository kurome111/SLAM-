/*
这里是一个地图点（MapPoint）类的实现。地图点表示在三维空间中的一个特征点，
它包含了该点的唯一ID、位置、观测次数以及与之相关联的特征（Feature）列表。
该类提供了创建新地图点的工厂方法、移除观测的方法，以及
获取和设置位置的方法。为了保证线程安全，访问和修改地图点的数据时使用了互斥锁（mutex）。
 */

#include "myslam/mappoint.h"
#include "myslam/feature.h"

namespace myslam {

MapPoint::MapPoint(long id, Vec3 position) : id_(id), pos_(position) {}

MapPoint::Ptr MapPoint::CreateNewMappoint() {
    static long factory_id = 0;
    MapPoint::Ptr new_mappoint(new MapPoint);
    new_mappoint->id_ = factory_id++;
    return new_mappoint;
}

void MapPoint::RemoveObservation(std::shared_ptr<Feature> feat) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    for (auto iter = observations_.begin(); iter != observations_.end();
         iter++) {
        if (iter->lock() == feat) {
            observations_.erase(iter);
            feat->map_point_.reset();
            observed_times_ = std::max(0, observed_times_ - 1);
            break;
        }
    }
}

int MapPoint::RemoveExpiredObservations() {
    std::unique_lock<std::mutex> lck(data_mutex_);
    int removed = 0;
    for (auto iter = observations_.begin(); iter != observations_.end();) {
        if (iter->expired()) {
            iter = observations_.erase(iter);
            ++removed;
        } else {
            ++iter;
        }
    }
    observed_times_ = static_cast<int>(observations_.size());
    return removed;
}

}  // namespace myslam
