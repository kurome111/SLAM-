#pragma once
// Optional, read-only diagnostics for the generated upstream compatibility copy.
// No residual weights, state values, feature masks, or solver options are changed.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <ceres/ceres.h>
#include <Eigen/Dense>
namespace ch13_diag {
using Clock = std::chrono::steady_clock;
inline bool enabled() { const char* p=std::getenv("CH13_DIAGNOSTICS_DIR"); return p && *p; }
inline double elapsed(Clock::time_point p) { return std::chrono::duration<double,std::milli>(Clock::now()-p).count(); }
inline double quantile(std::vector<double> v,double q) {
    v.erase(std::remove_if(v.begin(),v.end(),[](double x){return !std::isfinite(x);}),v.end());
    if(v.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(v.begin(),v.end()); double p=q*(v.size()-1); size_t k=static_cast<size_t>(p);
    return v[k]+(v[std::min(k+1,v.size()-1)]-v[k])*(p-k);
}
inline void row(const std::string& name,const std::string& header,const std::string& line) {
    if(!enabled()) return;
    static std::mutex m; static std::map<std::string,std::ofstream> files;
    std::lock_guard<std::mutex> guard(m);
    auto& f=files[name];
    if(!f.is_open()) {
        std::string path=std::string(std::getenv("CH13_DIAGNOSTICS_DIR"))+"/"+name+".csv";
        std::ifstream old(path); const bool empty=!old.good() || old.peek()==std::ifstream::traits_type::eof();
        f.open(path,std::ios::app); if(empty) f<<header<<'\n';
    }
    f<<line<<'\n'; f.flush();
}
inline std::ostringstream stream(double t) { std::ostringstream s; s<<std::setprecision(12)<<std::fixed<<t;return s; }
struct Arrival { Clock::time_point at; size_t queued; };
inline std::map<long long,Arrival>& arrivals() { static std::map<long long,Arrival> a;return a; }
inline std::mutex& arrivalMutex() { static std::mutex m;return m; }
inline void arrival(double t,size_t queued) {
    if(!enabled()) return;
    std::lock_guard<std::mutex> g(arrivalMutex());
    auto& a=arrivals(); a[std::llround(t*1e9)]={Clock::now(),queued};
    while(a.size()>1000) a.erase(a.begin());
}
inline void sync(double t,double skew,int dropped_left,int dropped_right) {
    if(!enabled())return;
    auto s=stream(t);s<<','<<skew<<','<<dropped_left<<','<<dropped_right;
    row("stereo_sync","stamp_s,stereo_skew_s,dropped_left,dropped_right",s.str());
}
inline void imu(double t,const Eigen::Vector3d& a,const Eigen::Vector3d& w) {
    if(!enabled())return;
    static double last=-1;auto s=stream(t);
    s<<','<<(last<0?std::numeric_limits<double>::quiet_NaN():t-last)<<','<<a.norm()<<','<<w.norm();last=t;
    row("imu_input","stamp_s,dt_s,acceleration_norm_m_s2,angular_velocity_norm_rad_s",s.str());
}
struct Frontend {
    double t; Clock::time_point start; std::set<int> previous;
    int lk_valid=-1,fb_valid=-1; std::vector<double> fb_errors;
    Frontend(double time,const std::vector<int>& ids):t(time),start(Clock::now()) {
        if(enabled())previous.insert(ids.begin(),ids.end());
    }
    template<class Points> void finish(const std::vector<int>& ids,const std::vector<int>& right,
                                      const Points& pts,int width,int height) {
        if(!enabled())return;
        const double track_ms=elapsed(start);size_t kept=0;std::set<std::pair<int,int>> cells;
        for(int id:ids)kept+=previous.count(id);
        for(auto p:pts)cells.emplace(std::max(0,std::min(7,int(p.x*8/std::max(1,width)))),std::max(0,std::min(5,int(p.y*6/std::max(1,height)))));
        double queue_ms=std::numeric_limits<double>::quiet_NaN();long queued=-1;
        {
            std::lock_guard<std::mutex> g(arrivalMutex()); auto& a=arrivals();auto i=a.find(std::llround(t*1e9));
            if(i!=a.end()){queue_ms=elapsed(i->second.at)-track_ms;queued=i->second.queued;a.erase(i);}
        }
        auto s=stream(t);s<<','<<ids.size()<<','<<right.size()<<','<<previous.size()<<','<<kept<<','
            <<(previous.empty()?std::numeric_limits<double>::quiet_NaN():double(kept)/previous.size())<<','
            <<(ids.empty()?0.:double(right.size())/ids.size())<<','<<cells.size()/48.<<','<<lk_valid<<','<<fb_valid<<','
            <<quantile(fb_errors,.5)<<','<<quantile(fb_errors,.95)<<','<<track_ms<<','<<queue_ms<<','<<queued;
        row("frontend","stamp_s,left_features,right_features,previous_features,retained_features,retention_ratio,stereo_ratio,grid_8x6_coverage,lk_valid_before_fb,fb_valid,fb_error_p50_px,fb_error_p95_px,tracking_ms,callback_to_tracking_start_ms,left_queue_at_arrival",s.str());
    }
};
inline std::vector<double> residualNorms(ceres::Problem& problem,const std::vector<ceres::ResidualBlockId>& ids,int dimension) {
    if(ids.empty())return {};
    ceres::Problem::EvaluateOptions options;options.apply_loss_function=false;options.residual_blocks=ids;
    std::vector<double> residuals;double cost;
    if(!problem.Evaluate(options,&cost,&residuals,nullptr,nullptr))return {};
    std::vector<double> norms;
    for(size_t i=0;i+dimension<=residuals.size();i+=dimension){double a=0;for(int j=0;j<dimension;j++)a+=residuals[i+j]*residuals[i+j];norms.push_back(std::sqrt(a));}
    return norms;
}
template<class E> void backend(E& e,ceres::Problem& problem,const ceres::Solver::Summary& summary,
                              const std::vector<ceres::ResidualBlockId>& visual,
                              const std::vector<ceres::ResidualBlockId>& inertial) {
    if(!enabled())return;
    const auto started=Clock::now();int k=e.frame_count;
    auto v=residualNorms(problem,visual,2),im=residualNorms(problem,inertial,15);
    std::vector<double> pos,rot,vel;
    if(!inertial.empty() && k>0 && e.pre_integrations[k] && e.pre_integrations[k]->sum_dt<=10.) {
        auto p=[](double* a){return Eigen::Vector3d(a[0],a[1],a[2]);};
        auto q=[](double* a){return Eigen::Quaterniond(a[6],a[3],a[4],a[5]);};
        auto r=e.pre_integrations[k]->evaluate(p(e.para_Pose[k-1]),q(e.para_Pose[k-1]),p(e.para_SpeedBias[k-1]),
            p(e.para_SpeedBias[k-1]+3),p(e.para_SpeedBias[k-1]+6),p(e.para_Pose[k]),q(e.para_Pose[k]),
            p(e.para_SpeedBias[k]),p(e.para_SpeedBias[k]+3),p(e.para_SpeedBias[k]+6));
        pos.push_back(r.template segment<3>(0).norm());rot.push_back(r.template segment<3>(3).norm());vel.push_back(r.template segment<3>(6).norm());
    }
    auto s=stream(e.Headers[k]);
    s<<','<<summary.iterations.size()<<','<<summary.termination_type<<','<<summary.initial_cost<<','<<summary.final_cost<<','
        <<summary.total_time_in_seconds*1000<<','<<visual.size()<<','<<inertial.size()<<','
        <<quantile(v,.5)<<','<<quantile(v,.95)<<','<<quantile(im,.5)<<','
        <<quantile(pos,.5)<<','<<quantile(rot,.5)<<','<<quantile(vel,.5);
    for(int j=3;j<9;j++)s<<','<<(inertial.empty()?std::numeric_limits<double>::quiet_NaN():e.para_SpeedBias[k][j]);
    s<<','<<e.para_Td[0][0]<<','<<elapsed(started);
    row("backend","stamp_s,solver_iterations,termination_type,initial_cost,final_cost,solver_ms,visual_factor_count,imu_factor_count,visual_whitened_norm_p50,visual_whitened_norm_p95,imu_whitened_norm_p50,latest_imu_position_residual_m,latest_imu_rotation_residual_small_angle_rad,latest_imu_velocity_residual_m_s,ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,time_offset_s,diagnostic_ms",s.str());
}
inline void outliers(double t,const std::vector<double>& errors,int rejected,int valid_depth,int candidates) {
    if(!enabled())return;auto s=stream(t);
    s<<','<<errors.size()<<','<<rejected<<','<<valid_depth<<','<<candidates<<','<<quantile(errors,.5)<<','<<quantile(errors,.95);
    row("geometry","stamp_s,evaluated_tracks,rejected_tracks,positive_depth_tracks,candidate_tracks,mean_track_reprojection_p50_normalized,mean_track_reprojection_p95_normalized",s.str());
}
} // namespace ch13_diag
