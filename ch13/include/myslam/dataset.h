#ifndef MYSLAM_DATASET_H
#define MYSLAM_DATASET_H
#include "myslam/camera.h"
#include "myslam/common_include.h"
#include "myslam/frame.h"

namespace myslam {

/**
 * 数据集读取
 * 构造时传入配置文件路径，配置文件的dataset_dir为数据集路径
 * Init之后可获得相机和下一帧图像
 */
class Dataset {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Dataset> Ptr;
    Dataset(const std::string& dataset_path, int max_frames = -1);

    /// 初始化，返回是否成功
    bool Init();

    /// create and return the next frame containing the stereo images
    Frame::Ptr NextFrame();

    /// get camera by id
    Camera::Ptr GetCamera(int camera_id) const {
        return cameras_.at(camera_id);
    }

   private:
    enum class DatasetType { KITTI, EUROC };

    struct StereoImage {
        double timestamp = 0.0;
        std::string left_path;
        std::string right_path;
    };

    bool InitKitti();
    bool InitEuroc();

    std::string dataset_path_;
    int current_image_index_ = 0;
    int max_frames_ = -1;
    DatasetType dataset_type_ = DatasetType::KITTI;

    std::vector<Camera::Ptr> cameras_;
    std::vector<StereoImage> stereo_images_;
    cv::Mat left_map_x_, left_map_y_, right_map_x_, right_map_y_;
};
}  // namespace myslam

#endif
