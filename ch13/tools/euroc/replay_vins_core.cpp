// Time-ordered file input for the installed ch13 official VINS core.
// Track every stereo pair and solve every second pair, as in its ROS adapter.
#include "estimator/estimator.h"
#include "utility/visualization.h"
#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

extern ros::Publisher pub_keyframe_point;

struct ImuRow {
    int64_t ns;
    Eigen::Vector3d gyro, acceleration;
};

static std::map<int64_t,std::string> read_camera(const std::string& path) {
    std::ifstream f(path+"/data.csv");
    if (!f) throw std::runtime_error("cannot read "+path);
    std::map<int64_t,std::string> frames;
    std::string line;
    while (std::getline(f,line)) {
        if (line.empty() || line[0]=='#') continue;
        const auto pos=line.find(',');
        std::string filename=line.substr(pos+1);
        if (!filename.empty() && filename.back()=='\r') filename.pop_back();
        frames.emplace(std::stoll(line.substr(0,pos)), path+"/data/"+filename);
    }
    return frames;
}

static std::vector<ImuRow> read_imu(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot read "+path);
    std::vector<ImuRow> rows;
    std::string line;
    while (std::getline(f,line)) {
        if (line.empty() || line[0]=='#') continue;
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream s(line);
        ImuRow row;
        if (!(s>>row.ns>>row.gyro.x()>>row.gyro.y()>>row.gyro.z()
              >>row.acceleration.x()>>row.acceleration.y()>>row.acceleration.z()))
            throw std::runtime_error("invalid IMU row");
        rows.push_back(row);
    }
    return rows;
}

int main(int argc,char** argv) {
    ros::init(argc,argv,"vins_estimator");
    if (argc!=4) return 2;
    cv::setNumThreads(1);
    try {
        const std::string data=argv[2], output=argv[3];
        readParameters(argv[1]);
        // Process synchronously with the same 2-to-1 optimization cadence.
        MULTIPLE_THREAD=0;
        // The upstream node uses static storage for this estimator.
        static Estimator estimator;
        estimator.setParameter();
        ros::NodeHandle node;
        registerPub(node);
        const auto left=read_camera(data+"/cam0"), right=read_camera(data+"/cam1");
        const auto imu=read_imu(data+"/imu0/data.csv");
        if (imu.empty() || left.empty() || right.empty()) throw std::runtime_error("empty input");
        const auto start=imu.front().ns+1000000000LL;
        const auto finish=imu.back().ns;
        auto img_pub=ros::node()->create_publisher<sensor_msgs::msg::Image>(IMAGE0_TOPIC, rclcpp::QoS(30));
        auto original=*pub_keyframe_point.send;
        std::ofstream landmarks(output+"/landmarks.csv");
        landmarks << "stamp_ns,id,x,y,z\n";
        landmarks << std::setprecision(10);
        std::ofstream tracks;
        if (std::getenv("EUROC_RECORD_TRACKS")) {
            tracks.open(output+"/feature_tracks.csv");
            if (!tracks) throw std::runtime_error("cannot write feature tracks");
            tracks << "stamp_ns,id,camera,u,v\n" << std::fixed << std::setprecision(3);
        }
        size_t keyframe_count=0;
        int64_t last_image_ns=0;
        *pub_keyframe_point.send=[&,original](const void* data) {
            const auto& cloud=*static_cast<const sensor_msgs::PointCloud*>(data);
            const int64_t stamp=rclcpp::Time(cloud.header.stamp).nanoseconds();
            auto it=left.lower_bound(stamp-1000);
            if (it==left.end() || std::abs(it->first-stamp)>1000)
                throw std::runtime_error("keyframe timestamp not found");
            auto publish_image=[&](const std::string& file, const std_msgs::Header& header) {
                const auto image=cv::imread(file,cv::IMREAD_GRAYSCALE);
                if (image.empty()) throw std::runtime_error(file);
                img_pub->publish(*cv_bridge::CvImage(header,"mono8",image).toImageMsg());
            };
            // The loop node recognizes a >1 s image gap as a new sequence.
            // Send a few intermediate images if there were no keyframes.
            while (last_image_ns && stamp-last_image_ns>700000000LL) {
                const auto mid=left.lower_bound(last_image_ns+350000000LL);
                if (mid==left.end() || mid->first>=stamp) break;
                auto header=cloud.header;
                header.stamp=rclcpp::Time(mid->first, RCL_ROS_TIME);
                publish_image(mid->second,header);
                last_image_ns=mid->first;
            }
            publish_image(it->second,cloud.header);
            last_image_ns=stamp;
            original(data);
            for (size_t i=0; i<cloud.points.size(); ++i) {
                const auto& p=cloud.points[i];
                landmarks<<stamp<<','<<static_cast<int>(cloud.channels[i].values[4])
                         <<','<<p.x<<','<<p.y<<','<<p.z<<'\n';
            }
            ++keyframe_count;
        };

        const auto ready=std::chrono::steady_clock::now()+std::chrono::seconds(25);
        while (ros::ok() && img_pub->get_subscription_count()==0) {
            if (std::chrono::steady_clock::now()>ready) throw std::runtime_error("no loop node");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        size_t j=0, accepted=0, imu_fed=0;
        const char* limit_env=std::getenv("CH13_MAX_FRAMES");
        const size_t frame_limit=limit_env?std::stoul(limit_env):0;
        int64_t min_ns=0,max_ns=0;
        while (j<imu.size() && imu[j].ns<start) ++j;
        for (const auto& [ns,left_file]:left) {
            if (frame_limit && accepted>=frame_limit) break;
            if (!ros::ok()) throw std::runtime_error("interrupted");
            const auto ri=right.find(ns);
            if (ri==right.end() || ns<start || ns>=finish) continue;
            const double t=ns*1e-9;
            if (USE_IMU) {
                while (j<imu.size()) {
                    const auto& row=imu[j++];
                    estimator.inputIMU(row.ns*1e-9,row.acceleration,row.gyro);
                    ++imu_fed;
                    if (row.ns>=ns) break;
                }
            }
            const auto im0=cv::imread(left_file,cv::IMREAD_GRAYSCALE);
            const auto im1=cv::imread(ri->second,cv::IMREAD_GRAYSCALE);
            if (im0.empty() || im1.empty()) throw std::runtime_error("failed to load stereo files");
            auto features=estimator.featureTracker.trackImage(t,im0,im1);
            if (tracks.is_open()) {
                for (const auto& [id, observations] : features) {
                    for (const auto& [camera, pixel] : observations)
                        tracks << ns << ',' << id << ',' << camera << ','
                               << pixel(3) << ',' << pixel(4) << '\n';
                }
            }
            if (!min_ns) min_ns=ns;
            max_ns=ns;
            if (++accepted%2==0) estimator.inputFeature(t,features);
            if (accepted%100==0)
                std::cout<<"pairs "<<accepted<<", keyframe clouds "<<keyframe_count<<std::endl;
        }
        std::ofstream metadata(output+"/input.txt");
        metadata<<"pairs="<<accepted<<"\nbegin_ns="<<min_ns<<"\nend_ns="<<max_ns
                <<"\nimu_published="<<imu_fed<<"\nkeyframe_point_messages="<<keyframe_count<<"\n";
        metadata.close();
        if (tracks.is_open()) {
            tracks.close();
            if (!tracks) throw std::runtime_error("failed to save feature tracks");
        }
        *pub_keyframe_point.send=original;
        img_pub.reset();
        ros::cleanup();
        ros::shutdown();
        if (!accepted || !keyframe_count) return 3;
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<std::endl;
        ros::cleanup();
        if (ros::ok()) ros::shutdown();
        return 1;
    }
}
