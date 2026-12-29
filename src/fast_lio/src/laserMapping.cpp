// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include "terrain.hpp"
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <chrono>
#include <unistd.h>
#include <stdexcept>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include "frontend_startup.hpp"
#include "frontend_keyframes.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>
#include "leg_shadow.hpp"
#include "leg_fusion.hpp"
#include "week8_replay.hpp"
#include "week11_trace.hpp"
#include "week11_correspondences.hpp"
#include "geometry_monitor.hpp"
#include <fast_lio/msg/geometry_diagnostics.hpp>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;


string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;
string odom_frame, imu_frame, base_frame;
Eigen::Vector3d base_to_imu_translation = Eigen::Vector3d::Zero();

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0;
bool   point_selected_surf[100000] = {0};
bool   flg_first_scan = true, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
bool    is_first_lidar = true;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
research::ScanTrace *replay_trace = nullptr;
research::CorrespondenceReplay correspondence_replay;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

struct BufferedScan
{
    PointCloudXYZI::Ptr cloud;
    double stamp;
    double duration;
    double preprocess_time;
    double end_time = -1.0;
};

// Sensor callbacks and mapping run in the node's single-threaded executor.
deque<BufferedScan> lidar_buffer;

void buffer_scan(PointCloudXYZI::Ptr cloud, double stamp, double duration, double preprocess_time)
{
    if (!is_first_lidar && stamp < last_timestamp_lidar)
    {
        std::cerr << "LiDAR time moved backward, clearing scans" << std::endl;
        lidar_buffer.clear();
    }
    is_first_lidar = false;
    last_timestamp_lidar = stamp;
    if (cloud->empty())
        return;

    if (p_pre->lidar_type == UNITREE && lidar_buffer.size() >= 150)
        lidar_buffer.pop_front();
    lidar_buffer.push_back({std::move(cloud), stamp, duration, preprocess_time});
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg)
{
    const double start = omp_get_wtime();
    auto cloud = std::make_shared<PointCloudXYZI>();
    const double duration = p_pre->process(msg, cloud);
    buffer_scan(cloud, get_time_sec(msg->header.stamp), duration, omp_get_wtime() - start);
}

double timediff_lidar_wrt_imu = 0.0;
#ifdef FAST_LIO_WITH_LIVOX
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg)
{
    const double stamp = get_time_sec(msg->header.stamp);
    const double start = omp_get_wtime();
    if (!imu_buffer.empty() && std::abs(stamp - last_timestamp_imu) > 10.0 && !time_sync_en)
        std::cerr << "IMU and LiDAR are not synchronized" << std::endl;

    if (!imu_buffer.empty() && time_sync_en && timediff_lidar_wrt_imu == 0.0 &&
        std::abs(stamp - last_timestamp_imu) > 1.0)
        timediff_lidar_wrt_imu = stamp + 0.1 - last_timestamp_imu;

    auto cloud = std::make_shared<PointCloudXYZI>();
    p_pre->process(msg, cloud);
    buffer_scan(cloud, stamp, -1.0, omp_get_wtime() - start);
}
#endif

void imu_cbk(sensor_msgs::msg::Imu::UniquePtr msg)
{
    double timestamp = get_time_sec(msg->header.stamp) - time_diff_lidar_to_imu;
    if (time_sync_en && std::abs(timediff_lidar_wrt_imu) > 0.1)
        timestamp = get_time_sec(msg->header.stamp) + timediff_lidar_wrt_imu;

    if (timestamp < last_timestamp_imu)
    {
        std::cerr << "IMU time moved backward, clearing samples" << std::endl;
        imu_buffer.clear();
    }
    last_timestamp_imu = timestamp;
    msg->header.stamp = get_ros_time(timestamp);
    if (p_pre->lidar_type == UNITREE && imu_buffer.size() >= 5000)
        imu_buffer.pop_front();
    imu_buffer.emplace_back(std::move(msg));
}

double lidar_mean_scantime = 0.0;
int scan_num = 0;

bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty())
        return false;

    auto &scan = lidar_buffer.front();
    if (scan.end_time < 0.0)
    {
        double duration = scan.duration;
        if (duration < 0.0)
        {
            const double last_offset = scan.cloud->points.back().curvature / 1000.0;
            duration = lidar_mean_scantime;
            if (scan.cloud->size() > 1 && last_offset >= 0.5 * lidar_mean_scantime)
            {
                duration = last_offset;
                lidar_mean_scantime += (last_offset - lidar_mean_scantime) / ++scan_num;
            }
        }
        scan.end_time = scan.stamp + duration;
    }
    if (last_timestamp_imu < scan.end_time)
        return false;

    meas.imu.clear();
    while (!imu_buffer.empty() && get_time_sec(imu_buffer.front()->header.stamp) <= scan.end_time)
    {
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }
    meas.lidar = scan.cloud;
    meas.lidar_beg_time = scan.stamp;
    meas.lidar_end_time = scan.end_time;
    lidar_end_time = scan.end_time;
    if (runtime_pos_log && time_log_counter < MAXN)
        s_plot11[time_log_counter] = scan.preprocess_time;
    lidar_buffer.pop_front();
    return !meas.imu.empty();
}

int process_increments = 0;

namespace terrain {
void observe_leg(double stamp, double x, double y, double z);
Pose poseOf(const state_ikfom &s){return {s.pos,s.offset_T_L_I,s.vel,s.rot.toRotationMatrix(),s.offset_R_L_I.toRotationMatrix()};}
static M priorP;
static state_ikfom beforeLaser;
static research::Matrix23d beforeLaserP;
static bool reserved=false;
static bool redo_transport=false;
static void redoLaser(){double runtime=0;kf.update_iterated_dyn_share_modified(LASER_POINT_COV,runtime,redo_transport);}
static state_ikfom saved;
static double re=0,ce=0,me=0;
static int add=0,removeCount=0,matchCount=0;
static bool refreshing=false;
static std::vector<int> ids,freeIds;
static std::vector<int>* current=nullptr;
void before(){
 if(f.audit&&priorP.size()){
   Eigen::Matrix<double,23,1> dx;kf.get_x().boxminus(dx,saved);
   re=dx.norm();ce=(kf.get_P()-priorP).norm();
 }
}
void begin(double support){
 if(!f.enabled)return;
 auto &s=kf.get_x();auto a=poseOf(s);V acc=V::Zero();double elapsed=0;
 for(auto &im:Measures.imu){
  double tm=get_time_sec(im->header.stamp);
  double dt=std::clamp(tm-f.accTime,0.,.008);
  f.accTime=tm;
  V v(im->linear_acceleration.x,im->linear_acceleration.y,im->linear_acceleration.z);
  V w(im->angular_velocity.x,im->angular_velocity.y,im->angular_velocity.z);
  double angle=w.norm()*(tm-lidar_end_time);
  if(w.norm()>1e-9)v=Eigen::AngleAxisd(angle,w.normalized())*v;
  acc+=dt*(a.r*v);elapsed+=dt;
 }
 V u(-s.grav[0],-s.grav[1],-s.grav[2]);static std::vector<V> cloud;cloud.clear();cloud.reserve(feats_down_size);
 for(auto&v:*feats_down_body)cloud.emplace_back(v.x,v.y,v.z);
 f.prepare(lidar_end_time,a,u,cloud,acc,elapsed,support);
 reserved=f.active;
 if(reserved){beforeLaser=s;beforeLaserP=kf.get_P();}
}
void commit(){
 refreshing=false;me=0;add=removeCount=matchCount=0;ids.clear();freeIds.clear();
 if(f.enabled){
 auto s=kf.get_x();auto C=kf.get_P();M P=C;f.pre=P.trace();X delta;M Q;
 int committed=f.joint&&f.n?2:0;
 if(f.solve(poseOf(s),P,delta,Q)){
  auto x=s;Eigen::Matrix<double,23,1> step=delta;x.boxplus(step);
  M T=M::Identity(23,23);
  for(const auto &entry:x.SO3_state){
    const MTK::vect<3,double> v(step.segment<3>(entry.first));
    T.block<3,3>(entry.first,entry.first)=MTK::A_matrix(v).transpose();
  }
  for(const auto &entry:x.S2_state){
    const MTK::vect<2,double> v(step.segment<2>(entry.first));
    Eigen::Matrix<double,2,3> nx;Eigen::Matrix<double,3,2> mx;
    x.S2_Nx_yy(nx,entry.first);s.S2_Mx(mx,v,entry.first);T.block<2,2>(entry.first,entry.first)=nx*mx;
  }
  M q=T*Q*T.transpose();C=.5*(q+q.transpose());
  if(f.postok(C)&&f.mapready(poseOf(x))&&research::validateLegCandidate(x)){
    kf.change_x(x);kf.change_P(C);committed=1;
  }
 }
 if(!committed && f.t==lidar_end_time){
   f.rollback();
   if(reserved){kf.change_x(beforeLaser);kf.change_P(beforeLaserP);redoLaser();}
 }
 reserved=false;
 state_point=kf.get_x();f.finish(poseOf(state_point),kf.get_P(),committed);
 refreshing=(committed&&f.mode!="stale")||(!f.shadow&&f.active&&f.mode!="stale")||f.mode=="split";
 }
 if(f.audit){priorP=kf.get_P();saved=kf.get_x();}
}
}
void terrainPoint(int index,float x,float y,float z,int op){
 using namespace terrain;
 if(!f.audit||!current)return;
 int idx=current->at(index);
 const auto pose=poseOf(state_point);
 auto &v=feats_down_body->points[idx];
 V local(v.x,v.y,v.z);
 V world(x,y,z);
 if(op>0){++terrain::add;double error=(world-(pose.lidar()+pose.r*pose.b*local)).norm();me=std::max(me,error);if(error<.0001)matchCount++;}
 else if(op<0)removeCount++;
 float rec[]={(float)lidar_end_time,(float)idx,(float)op,x,y,z,v.x,v.y,v.z};
 fwrite(rec,sizeof(float),9,f.points);
}
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        if(terrain::refreshing && (!terrain::f.option("local")||terrain::f.used[i])){
            vector<float> d(NUM_MATCH_POINTS);ikdtree.Nearest_Search(feats_down_world->points[i],NUM_MATCH_POINTS,Nearest_Points[i],d);
        }
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                if(terrain::f.audit)terrain::freeIds.push_back(i); PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) { if(terrain::f.audit)terrain::ids.push_back(i); PointToAdd.push_back(feats_down_world->points[i]); }
        }
        else
        {
            if(terrain::f.audit)terrain::ids.push_back(i); PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    terrain::current=&terrain::ids;add_point_size = ikdtree.Add_Points(PointToAdd, true);terrain::current=&terrain::freeIds;
    ikdtree.Add_Points(PointNoNeedDownsample, false);
    terrain::current=nullptr;
    if(terrain::f.audit){
      using namespace terrain;
      fprintf(f.checks,"%.9f,%.12g,%.12g,%.12g,%.10g,%d,%d,%d,%.13g,%.13g\n",lidar_end_time,re,ce,(pos_lid-poseOf(saved).lidar()).norm(),me,terrain::add,removeCount,matchCount,f.pre,kf.get_P().trace());
    } 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = odom_frame;
        pubLaserCloudFull->publish(laserCloudmsg);
    }


}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = imu_frame;
    pubLaserCloudFull_body->publish(laserCloudmsg);
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = odom_frame;
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void filter_accumulated_map()
{
    if (pcl_wait_pub->empty())
        return;
    auto filtered = std::make_shared<PointCloudXYZI>();
    downSizeFilterMap.setInputCloud(pcl_wait_pub);
    downSizeFilterMap.filter(*filtered);
    pcl_wait_pub.swap(filtered);
}

void publish_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher)
{
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(*pcl_wait_pub, cloud);
    cloud.header.stamp = get_ros_time(lidar_end_time);
    cloud.header.frame_id = odom_frame;
    publisher->publish(cloud);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped, std::unique_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
    odomAftMapped.header.frame_id = odom_frame;
    odomAftMapped.child_frame_id = imu_frame;
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    // Body-frame velocity of the Kalman filter state (needed by the
    // information analysis: leg velocity vs LIO velocity, 2026-12).
    {
        const auto kf_state = kf.get_x();
        const Eigen::Matrix3d R_wb = kf_state.rot.toRotationMatrix();
        const Eigen::Vector3d v_body = R_wb.transpose() * kf_state.vel;
        odomAftMapped.twist.twist.linear.x = v_body.x();
        odomAftMapped.twist.twist.linear.y = v_body.y();
        odomAftMapped.twist.twist.linear.z = v_body.z();
    }
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    pubOdomAftMapped->publish(odomAftMapped);

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = odom_frame;
    trans.header.stamp = odomAftMapped.header.stamp;
    // The URDF owns base -> imu, so attach the model at its base.
    trans.child_frame_id = base_frame.empty() ? imu_frame : base_frame;
    const V3D origin = state_point.pos - state_point.rot * base_to_imu_translation;
    trans.transform.translation.x = origin.x();
    trans.transform.translation.y = origin.y();
    trans.transform.translation.z = origin.z();
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    tf_br->sendTransform(trans);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = odom_frame;

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.header.stamp = msg_body_pose.header.stamp;
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

research::GeometryMonitor *scan_geometry = nullptr;

// An independent lookup at the propagated pose. All correspondences and rows
// belong to this invocation, so the real LiDAR update can follow its usual path.
void pre_leg_geometry(const state_ikfom &state)
{
    const double start = omp_get_wtime();
    research::PoseJacobian jacobian(feats_down_size, 6);
    Eigen::VectorXd residual = Eigen::VectorXd::Constant(feats_down_size, std::numeric_limits<double>::quiet_NaN());
    const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
#ifdef MP_EN
    #pragma omp parallel for num_threads(MP_PROC_NUM)
#endif
    for (int i = 0; i < feats_down_size; ++i) {
        const auto &point = feats_down_body->points[i];
        const Eigen::Vector3d in_lidar(point.x, point.y, point.z);
        const Eigen::Vector3d arm = rotation * (state.offset_R_L_I * in_lidar + state.offset_T_L_I);
        const Eigen::Vector3d position = arm + state.pos;
        PointType query;
        query.x = position.x();
        query.y = position.y();
        query.z = position.z();
        PointVector neighbors;
        vector<float> distances(NUM_MATCH_POINTS);
        ikdtree.Nearest_Search(query, NUM_MATCH_POINTS, neighbors, distances);
        if (neighbors.size() < NUM_MATCH_POINTS || distances[NUM_MATCH_POINTS - 1] > 5.) continue;
        VF(4) plane;
        if (!esti_plane(plane, neighbors, .1f)) continue;
        const float signed_distance = plane(0)*query.x + plane(1)*query.y + plane(2)*query.z + plane(3);
        if (1. - .9 * std::abs(signed_distance) / std::sqrt(in_lidar.norm()) <= .9) continue;
        const Eigen::Vector3d normal = plane.head<3>().cast<double>();
        jacobian.row(i) << normal.transpose(), arm.cross(normal).transpose();
        residual[i] = signed_distance;
    }
    int count = 0;
    for (int row = 0; row < feats_down_size; ++row) {
        if (!std::isfinite(residual[row])) continue;
        jacobian.row(count) = jacobian.row(row);
        residual[count++] = residual[row];
    }
    jacobian.conservativeResize(count, 6);
    residual.conservativeResize(count);
    scan_geometry->preliminary(jacobian, residual, 1000. * (omp_get_wtime() - start));
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            if (correspondence_replay.fixed()) {
                points_near = correspondence_replay.neighbors(i);
                for (std::size_t j=0; j<points_near.size(); ++j)
                    pointSearchSqDis[j] = (point_world.getVector3fMap()
                                          - points_near[j].getVector3fMap()).squaredNorm();
            } else {
                ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            }
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if(terrain::f.enabled && i<(int)terrain::f.used.size() && terrain::f.used[i])point_selected_surf[i]=false;
        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    correspondence_replay.record(lidar_end_time, Nearest_Points);
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        // ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    if(terrain::f.enabled)terrain::f.geometry(ekfom_data.h_x);
    if(terrain::f.joint) terrain::f.combine(terrain::poseOf(s),ekfom_data.h_x,ekfom_data.h,LASER_POINT_COV);
    if (replay_trace) replay_trace->linearize(ekfom_data.h_x, ekfom_data.h);
    if (scan_geometry) scan_geometry->linearization(ekfom_data.h_x, ekfom_data.h, s.rot.toRotationMatrix());
    solve_time += omp_get_wtime() - solve_start_;
}

class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.effect_map_en", false);
        this->declare_parameter<bool>("publish.map_en", false);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", "");
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", AVIA);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T", {0.0, 0.0, 0.0});
        this->declare_parameter<vector<double>>("mapping.extrinsic_R", {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});

        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.effect_map_en", effect_pub_en, false);
        this->get_parameter_or<bool>("publish.map_en", map_pub_en, false);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, "");
        this->get_parameter_or<string>("common.lid_topic", lid_topic, "/livox/lidar");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_corner",filter_size_corner_min,0.5);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.5);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.5);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type, AVIA);
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS, 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit, US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE, 10);
        this->get_parameter_or<int>("point_filter_num", p_pre->point_filter_num, 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R", extrinR, vector<double>());

        odom_frame = this->declare_parameter<string>("frames.odom", "odom_fast_lio2");
        imu_frame = this->declare_parameter<string>("frames.imu", "base_imu");
        base_frame = this->declare_parameter<string>("frames.base", "");
        const auto base_to_imu = this->declare_parameter<vector<double>>(
            "frames.base_to_imu_translation", {0.0, 0.0, 0.0});
        if (base_to_imu.size() != 3 || extrinT.size() != 3 || extrinR.size() != 9)
            throw std::invalid_argument("Expected three values for translations and nine for mapping.extrinsic_R");
        if (!base_frame.empty())
            base_to_imu_translation = Eigen::Map<const Eigen::Vector3d>(base_to_imu.data());
        if (p_pre->point_filter_num < 1 || p_pre->SCAN_RATE < 1)
            throw std::invalid_argument("point_filter_num and preprocess.scan_rate must be positive");

        RCLCPP_INFO(this->get_logger(), "LiDAR type %d, cloud %s, IMU %s",
            p_pre->lidar_type, lid_topic.c_str(), imu_topic.c_str());

        path.header.stamp = this->get_clock()->now();
        path.header.frame_id = odom_frame;

        // /*** variables definition ***/
        // int effect_feat_num = 0, frame_num = 0;
        // double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
        // bool flg_EKF_converged, EKF_stop_flg = 0;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));
        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));

        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        replay_input_ = declare_parameter<string>("research.input", "");
        replay_output_ = declare_parameter<string>("research.output", "");
        replay_observations_ = declare_parameter<string>("research.observations", "");
        replay_stability_ = declare_parameter<bool>("research.stability_trace", false);
        stage_detail_enabled_ = declare_parameter<bool>("research.stage_detail", false);
        scan_frequency_ = declare_parameter<int>("scan_motion.frequency_hz", 0);
        deskew_name_ = declare_parameter<string>("scan_motion.deskew", "imu");
        const auto deskew = research::deskewMode(deskew_name_);
        p_imu->setScanMotion(deskew,{},{});
        guarded_startup_=declare_parameter<bool>("frontend_start.enabled",false);
        research::FrontendStartup::Settings startup;
        startup.window=declare_parameter<double>("frontend_start.window_s",.8);
        startup.gyro_rms=declare_parameter<double>("frontend_start.gyro_rms",.045);
        startup.gyro_mean=declare_parameter<double>("frontend_start.gyro_mean",.12);
        startup.acceleration_rms=declare_parameter<double>("frontend_start.acc_rms",.40);
        startup.gravity_error=declare_parameter<double>("frontend_start.gravity_error",.70);
        startup.leg_speed=declare_parameter<double>("frontend_start.leg_speed",.08);
        startup.timeout=declare_parameter<double>("frontend_start.timeout_s",10.);
        startup.imu_gap=declare_parameter<double>("frontend_start.imu_gap_s",.040);
        startup.minimum_points=declare_parameter<int>("frontend_start.minimum_points",60);
        startup.valid_scans=declare_parameter<int>("frontend_start.validation_scans",3);
        initial_velocity_sigma_=declare_parameter<double>("frontend_start.velocity_sigma",.05);
        if (!(initial_velocity_sigma_>0.)) throw std::invalid_argument("Invalid stationary velocity sigma");
        startup_.configure(startup);
        const auto startup_log=declare_parameter<string>("frontend_start.log","");
        if (guarded_startup_ && !startup_log.empty() && replay_input_.empty()) startup_.open(startup_log);
        keyframe_requested_=declare_parameter<bool>("keyframe.export",false);
        p_imu->requireMotionCoverage(keyframe_requested_);
        keyframe_version_=declare_parameter<string>("keyframe.frontend_version","V3.2-F");
        keyframe_displacement_=declare_parameter<double>("keyframe.distance_m",.5);
        keyframe_rotation_=declare_parameter<double>("keyframe.angle_deg",10.)*M_PI/180.;
        keyframe_min_dt_=declare_parameter<double>("keyframe.min_interval_s",.5);
        keyframe_max_dt_=declare_parameter<double>("keyframe.max_interval_s",2.);
        keyframe_points_=declare_parameter<int>("keyframe.minimum_points",100);
        const auto keyframe_dir=declare_parameter<string>("keyframe.directory","");
        if (keyframe_requested_ && replay_input_.empty()) {
            if (keyframe_dir.empty()) throw std::invalid_argument("Online keyframe export needs a directory");
            open_keyframes(keyframe_dir);
        }
        scan_trace_enabled_ = declare_parameter<bool>("research.scan_motion_trace", false);
        paired_stride_ = declare_parameter<int>("research.motion_pair_stride", 0);
        if (paired_stride_ < 0 || (paired_stride_ > 0 &&
            (replay_input_.empty() || scan_frequency_ == 0 || deskew != research::DeskewMode::Imu)))
            throw std::invalid_argument("Motion pairs require an asynchronous IMU-deskew replay");
        if (scan_frequency_ < 0 || scan_frequency_ > 100 ||
            (scan_frequency_ == 0 && deskew != research::DeskewMode::Imu && deskew != research::DeskewMode::ContinuousImu))
            throw std::invalid_argument("Invalid scan_motion frequency or deskew mode");
        lidar_transport_ = declare_parameter<bool>("leg_fusion.lidar_transport", false);
        const bool synchronous_map = declare_parameter<bool>("research.sync_map_rebuild", false);
        map_mode_ = declare_parameter<string>("research.map_mode", "online");
        map_event_s_ = declare_parameter<double>("research.map_event_s", 0.0);
        correspondence_record_ = declare_parameter<string>("research.correspondence_record", "");
        correspondence_input_ = declare_parameter<string>("research.correspondence_input", "");
        correspondence_start_ = declare_parameter<double>("research.correspondence_start_s", 55.);
        correspondence_duration_ = declare_parameter<double>("research.correspondence_duration_s", .1);
        branch_reset_off_ = declare_parameter<bool>("research.branch_reset_off", false);
        if (replay_input_.empty() &&
            (!correspondence_input_.empty() || !correspondence_record_.empty() || branch_reset_off_))
            throw std::invalid_argument("Correspondence branching requires offline replay");
        if (map_mode_ != "online" && (replay_input_.empty() ||
            (map_mode_ != "imu_leg" && map_mode_ != "fixed" && map_mode_ != "rebuild")))
            throw std::invalid_argument("Map isolation modes require offline replay");
        if (synchronous_map) ikdtree.use_synchronous_rebuild();
        map_sample_stride_ = declare_parameter<int>("research.map_sample_stride", 0);
        leg_delivery_delay_ = declare_parameter<double>("research.leg_delivery_delay_ms", 0.0) * 1e-3;
        delivery_jitter_ = declare_parameter<double>("research.leg_delivery_jitter_ms", 0.0) * 1e-3;
        delivery_reorder_ = declare_parameter<bool>("research.leg_delivery_reorder", false);
        delivery_duplicate_ = declare_parameter<bool>("research.leg_delivery_duplicate", false);
        observation_wait_ms_ = declare_parameter<double>("leg_fusion.observation_wait_ms", 0.0);
        const bool geometry_enabled = declare_parameter<bool>("geometry_monitor.enabled", false);
        const bool geometry_publish = declare_parameter<bool>("geometry_monitor.publish_diagnostics", true);
        geometry_pre_match_ = declare_parameter<bool>("geometry_monitor.pre_match", true);
        const auto geometry_csv = declare_parameter<string>("geometry_monitor.output_directory", "");
        research::GeometryOptions geometry_options;
        geometry_options.min_matches = declare_parameter<int>("geometry_monitor.min_matches", 30);
        geometry_options.history_scans = declare_parameter<int>("geometry_monitor.history_scans", 1);
        geometry_options.relative_threshold = declare_parameter<double>("geometry_monitor.relative_threshold", .1);
        geometry_options.absolute_threshold = declare_parameter<double>("geometry_monitor.absolute_threshold", 0.);
        geometry_options.measurement_variance = LASER_POINT_COV;
        joint_options_.mode = declare_parameter<string>("leg_fusion.joint.mode", "off");
        joint_options_.shadow = declare_parameter<bool>("leg_fusion.joint.shadow", false);
        joint_options_.detector = declare_parameter<string>("leg_fusion.joint.detector", "g2");
        joint_options_.timing = declare_parameter<string>("leg_fusion.joint.timing", "previous");
        joint_options_.direction = declare_parameter<string>("leg_fusion.joint.direction", "true");
        joint_options_.beta = declare_parameter<double>("leg_fusion.joint.beta", 1.);
        joint_options_.gamma = declare_parameter<double>("leg_fusion.joint.gamma", .0002);
        joint_options_.scale = declare_parameter<double>("leg_fusion.joint.scale", 1.);
        joint_options_.ratio = declare_parameter<double>("leg_fusion.joint.ratio", .20);
        joint_options_.absolute = declare_parameter<double>("leg_fusion.joint.absolute", 16000.);
        joint_options_.max_age = declare_parameter<double>("leg_fusion.joint.max_age_s", .25);
        joint_options_.history = declare_parameter<int>("leg_fusion.joint.history", 1);
        joint_options_.min_matches = geometry_options.min_matches;
        joint_fault_=declare_parameter<string>("research.geometry_fault", "");
        joint_fault_start_=declare_parameter<double>("research.geometry_fault_start_s", -1.);
        joint_fault_duration_=declare_parameter<double>("research.geometry_fault_duration_s", 0.);
        joint_fault_lag_=declare_parameter<int>("research.geometry_fault_lag", 0);
        joint_options_.validate();
        joint_enabled_ = joint_options_.mode!="off" || joint_options_.shadow;
        if (joint_enabled_ && joint_options_.mode!="scale" &&
            (!geometry_enabled || (joint_options_.timing=="pre" && !geometry_pre_match_)))
            throw std::invalid_argument("Joint fusion requires diagnostics at the selected geometry stage");
        if (geometry_enabled) {
            geometry_monitor_ = std::make_unique<research::GeometryMonitor>(geometry_options);
            if (!geometry_csv.empty()) geometry_monitor_->open(geometry_csv);
            if (geometry_publish) geometry_pub_ = create_publisher<fast_lio::msg::GeometryDiagnostics>(
                "/go2_fastlio2/geometry_diagnostics", rclcpp::SensorDataQoS());
        }
        if (map_sample_stride_ < 0 || !std::isfinite(leg_delivery_delay_) || leg_delivery_delay_ < 0. ||
            !std::isfinite(delivery_jitter_) || delivery_jitter_ < 0. ||
            !std::isfinite(observation_wait_ms_) || observation_wait_ms_ < 0. || observation_wait_ms_ > 20.)
            throw std::invalid_argument("Invalid replay diagnostic stride or delay");
        {
            // Week 9: explicit off / shadow / active mode.  The legacy
            // (enabled, shadow_mode) pair is still honoured when mode is empty
            // so that every week-8 launch file keeps working untouched.
            std::string fusion_mode = this->declare_parameter<string>("leg_fusion.mode", "");
            const bool legacy_enabled = this->declare_parameter<bool>("leg_fusion.enabled", false);
            const bool legacy_shadow =
                this->declare_parameter<bool>("leg_fusion.shadow_mode", true);
            if (fusion_mode.empty())
                fusion_mode = (legacy_enabled && legacy_shadow) ? "shadow" : "disabled";
            if (fusion_mode == "off") fusion_mode = "disabled";
            if (fusion_mode != "disabled" && fusion_mode != "shadow" && fusion_mode != "active")
                throw std::invalid_argument("leg_fusion.mode must be disabled, shadow or active");
            leg_fusion_mode_ = fusion_mode;
            const string velocity_topic = this->declare_parameter<string>(
                "leg_fusion.velocity_topic", "/go2_leg_odometry/observation");
            const double max_time_difference =
                this->declare_parameter<double>("leg_fusion.max_time_difference_ms", 5.0) * 1e-3;
            const bool use_k4_gate = this->declare_parameter<bool>("leg_fusion.use_k4_gate", true);
            const bool reject_stale = this->declare_parameter<bool>("leg_fusion.reject_stale", true);
            const string observation_frame =
                declare_parameter<string>("leg_fusion.observation_frame", imu_frame);
            const string csv_path = this->declare_parameter<string>("leg_fusion.csv_path", "");
            observation_lookahead_ = max_time_difference;

            if (leg_fusion_mode_ == "shadow")
            {
                go2_leg_odometry_exp::LegShadow::Config shadow;
                shadow.enabled = true;
                shadow.shadow_mode = true;
                shadow.topic = velocity_topic;
                shadow.csv_path = csv_path;
                shadow.max_time_difference = max_time_difference;
                shadow.use_k4_gate = use_k4_gate;
                shadow.reject_stale = reject_stale;
                shadow.frame = observation_frame;
                shadow.subscribe = replay_input_.empty();
                leg_shadow_ = std::make_unique<go2_leg_odometry_exp::LegShadow>(this, shadow);
            }
            else if (leg_fusion_mode_ == "active")
            {
                go2_leg_odometry_exp::LegFusion::Config fusion;
                fusion.joint=joint_options_;
                fusion.enabled = true;
                fusion.topic = velocity_topic;
                fusion.csv_path = csv_path;
                fusion.max_time_difference = max_time_difference;
                fusion.use_k4_gate = use_k4_gate;
                fusion.reject_stale = reject_stale;
                fusion.subscribe = replay_input_.empty();
                fusion.frame = observation_frame;
                fusion.covariance_mode =
                    this->declare_parameter<string>("leg_fusion.covariance_mode", "fixed");
                fusion.fixed_sigma =
                    this->declare_parameter<double>("leg_fusion.fixed_sigma", 0.05);
                fusion.measurement_variance_multiplier =
                    declare_parameter<double>("scan_motion.variance_multiplier", 1.);
                fusion.adaptive_scale = declare_parameter<double>("leg_fusion.adaptive_covariance.scale", 1.);
                fusion.sigma_min = declare_parameter<double>("leg_fusion.adaptive_covariance.sigma_min", .01);
                fusion.sigma_max = declare_parameter<double>("leg_fusion.adaptive_covariance.sigma_max", .15);
                fusion.min_support =
                    static_cast<int>(this->declare_parameter<int>("leg_fusion.min_support", 1));
                fusion.nis_gate = this->declare_parameter<double>("leg_fusion.nis_gate", 0.0);
                fusion.max_velocity_correction = this->declare_parameter<double>(
                    "leg_fusion.max_velocity_correction", 2.0);
                fusion.max_rotation_correction = this->declare_parameter<double>(
                    "leg_fusion.max_rotation_correction", 0.35);
                fusion.dropout_start =
                    this->declare_parameter<double>("leg_fusion.dropout_start_s", -1.0);
                fusion.dropout_duration =
                    this->declare_parameter<double>("leg_fusion.dropout_duration_s", 0.0);
                fusion.scan_stride = declare_parameter<int>("leg_fusion.scan_stride", 1);
                fusion.recovery_frames = declare_parameter<int>("leg_fusion.recovery_frames", 1);
                fusion.recovery_scale = declare_parameter<double>("leg_fusion.recovery_scale", 1.0);
                fusion.huber_threshold = declare_parameter<double>("leg_fusion.huber_threshold", 0.0);
                fusion.speed_limit = declare_parameter<double>("leg_fusion.speed_limit", 0.0);
                fusion.reset_covariance = declare_parameter<bool>("leg_fusion.reset_covariance", true);
                fusion.reset_components = declare_parameter<string>("leg_fusion.reset_components", "all");
                leg_fusion_ = std::make_unique<go2_leg_odometry_exp::LegFusion>(this, fusion);
                if (scan_frequency_ > 0) {
                    if (joint_enabled_ || !fusion.reset_covariance || fusion.reset_components != "all" ||
                        fusion.scan_stride != 1 || branch_reset_off_)
                        throw std::invalid_argument("Scan motion requires independent leg fusion with full reset");
                    p_imu->setScanMotion(deskew, [this](double begin,double end) {
                        if (guarded_startup_ && !startup_.running()) return std::vector<double>{};
                        if (replay_trace)
                            observations_.feed_arrivals(end + observation_wait_ms_ * 1e-3, *leg_fusion_,
                                leg_delivery_delay_,delivery_jitter_,delivery_reorder_,delivery_duplicate_);
                        leg_fusion_->rebase_async_clock(begin);
                        return leg_fusion_->scan_events(begin,end,scan_frequency_,scan_deadline_);
                    }, [this](double stamp,ImuProcess::Filter &filter) {
                        auto update = leg_fusion_->evaluate(filter.get_x(),filter.get_P(),stamp,scan_deadline_);
                        if (update.applied) {
                            filter.change_x(*update.candidate);
                            research::Matrix23d posterior = update.update.covariance;
                            filter.change_P(posterior);
                        }
                        return update.applied;
                    });
                }
            }
            else
            {
                // Still consume the mode-specific defaults so the launch files
                // stay consistent across modes.
                this->declare_parameter<string>("leg_fusion.covariance_mode", "fixed");
                this->declare_parameter<double>("leg_fusion.fixed_sigma", 0.05);
                this->declare_parameter<int>("leg_fusion.min_support", 1);
                this->declare_parameter<double>("leg_fusion.nis_gate", 0.0);
            }
            RCLCPP_INFO(this->get_logger(), "leg_fusion.mode = %s", leg_fusion_mode_.c_str());
        }

        if (runtime_pos_log)
        {
            fp = fopen(DEBUG_FILE_DIR("pos_log.txt").c_str(), "w");
            fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), ios::out);
            fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), ios::out);
            if (!fp)
                RCLCPP_WARN(this->get_logger(), "Unable to open the position log");
        }

        if (p_pre->lidar_type == AVIA)
        {
#ifdef FAST_LIO_WITH_LIVOX
            sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                lid_topic, 20, livox_pcl_cbk);
#else
            throw std::runtime_error("LiDAR type AVIA requires livox_ros_driver2 at build time");
#endif
        }
        else
        {
            sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                lid_topic, rclcpp::SensorDataQoS(), standard_pcl_cbk);
        }
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic, rclcpp::SensorDataQoS().keep_last(1000), imu_cbk);
        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 20);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 20);
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 20);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 20);
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry", 20);
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        //------------------------------------------------------------------------------------------------------
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        if (leg_fusion_ && replay_input_.empty() && observation_wait_ms_ > 0.0)
            timer_ = this->create_wall_timer(std::chrono::milliseconds(1),
                                            std::bind(&LaserMappingNode::timer_callback, this));
        else
            timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LaserMappingNode::timer_callback, this));

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this));

        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

    bool replay_requested() const { return !replay_input_.empty(); }

    void run_replay()
    {
        if (replay_output_.empty() || time_sync_en || p_pre->lidar_type != UNITREE)
            throw std::invalid_argument("Replay requires UNITREE input, fixed timing and research.output");
        const std::filesystem::path input(replay_input_);
        const std::filesystem::path output(replay_output_);
        std::filesystem::create_directories(output);
        trace_.open(output, replay_stability_, map_sample_stride_);
        if (stage_detail_enabled_) stage_detail_.open(output);
        if (geometry_monitor_) geometry_monitor_->open(output.string());
        correspondence_replay.open(correspondence_record_, correspondence_input_);
        replay_trace = &trace_;
        if (scan_trace_enabled_) p_imu->openMotionTrace(output);
        if (guarded_startup_) startup_.open(output/"startup.csv");
        if (keyframe_requested_) open_keyframes(output/"keyframes");
        if (paired_stride_ > 0) {
            motion_pairs_.open(output / "motion_pairs.csv");
            if (!motion_pairs_) throw std::runtime_error("Cannot open motion pair trace");
            motion_pairs_ << std::setprecision(11) << "scan,offset,index";
            for (const auto *mode : {"raw","imu","m1","m2","translation","rotation","mc","mk_translation","mk_rotation"})
                for (const auto *field : {"x","y","z","residual","fixed_residual"})
                    motion_pairs_ << ',' << mode << '_' << field;
            motion_pairs_ << '\n';
        }
        observations_.open(replay_observations_);
        std::ifstream imu(input / "imu.bin", std::ios::binary);
        std::ifstream clouds(input / "cloud.bin", std::ios::binary);
        if (!imu || !clouds) throw std::runtime_error("Missing offline LiDAR or IMU input");
        auto sample = research::read_imu(imu);
        size_t input_scans = 0;
        for (auto scan = research::read_scan(clouds); scan.msg; scan = research::read_scan(clouds))
        {
            const double begin = rclcpp::Time(scan.msg->header.stamp).seconds();
            if ((scan_frequency_ > 0 || guarded_startup_) && begin < last_timestamp_lidar - .5) {
                imu_buffer.clear();
                last_timestamp_imu = -1.;
                while (sample && rclcpp::Time(sample->header.stamp).seconds() > scan.end_seconds + .5)
                    sample = research::read_imu(imu);
                observations_.rewind(scan.end_seconds);
            }
            standard_pcl_cbk(std::move(scan.msg));
            if (lidar_buffer.empty()) continue;
            const auto &buffered = lidar_buffer.back();
            const double end = buffered.stamp + buffered.duration;
            while (sample && last_timestamp_imu < end)
            {
                imu_cbk(std::move(sample));
                sample = research::read_imu(imu);
            }
            if (last_timestamp_imu < end) break;
            timer_callback();
            ++input_scans;
        }
        PointVector points;
        ikdtree.flatten(ikdtree.Root_Node, points, NOT_RECORD);
        PointCloudXYZI map;
        map.points = std::move(points);
        map.width = map.size();
        map.height = 1;
        if (trace_.count == 0 || map.empty() ||
            pcl::io::savePCDFileBinary((output / "map.pcd").string(), map) != 0)
            throw std::runtime_error("Replay produced no trace or final map");
        RCLCPP_INFO(get_logger(), "Replay input scans %zu, traced scans %zu, final map points %zu",
                    input_scans, trace_.count, map.size());
        replay_trace = nullptr;
    }

    ~LaserMappingNode()
    {
        fout_out.close();
        fout_pre.close();
        if (fp) fclose(fp);
    }

private:
    void open_keyframes(const std::filesystem::path &path) {
        keyframes_.open(path,keyframe_version_,keyframe_displacement_,keyframe_rotation_,
                        keyframe_min_dt_,keyframe_max_dt_,keyframe_points_);
    }

    void restart_frontend() {
        state_ikfom reset;
        kf.change_x(reset);
        p_imu->restartInitialization();
        joint_geometry_.clear();
        ikdtree.Build({});
        Localmap_Initialized=false;
        pcl_wait_pub->clear();
        feats_undistort->clear();
        ++map_epoch_;
    }

    void write_keyframe(const research::GeometryResult &geometry) {
        if (!keyframes_.enabled()) return;
        auto leg=leg_fusion_ ? leg_fusion_->windowStatus(Measures.lidar_beg_time,lidar_end_time)
                             : go2_leg_odometry_exp::LegFusion::WindowStatus{};
        double omega2=0.;
        Eigen::Vector2d angle=Eigen::Vector2d::Zero(), lower=angle, upper=angle;
        double previous=Measures.lidar_beg_time;
        for (const auto &imu : Measures.imu) {
            const V3D w(imu->angular_velocity.x,imu->angular_velocity.y,imu->angular_velocity.z);
            const auto unbiased=w-state_point.bg;
            const double stamp=get_time_sec(imu->header.stamp);
            angle+=std::max(0.,stamp-previous)*unbiased.head<2>();
            previous=std::max(stamp,previous);
            lower=lower.cwiseMin(angle);
            upper=upper.cwiseMax(angle);
            omega2+=unbiased.squaredNorm();
        }
        const auto actual_mode=p_imu->motionApplied() ? deskew_name_ : "imu";
        keyframes_.record(lidar_end_time,map_epoch_,odom_frame,"utlidar_lidar",
            actual_mode,p_imu->motionCovered(),state_point,kf.get_P(),*feats_undistort,geometry,
            effct_feat_num,leg.valid_ratio,leg.covariance,std::sqrt(omega2/Measures.imu.size()),
            upper.x()-lower.x(),upper.y()-lower.y());
    }

    void record_motion_pairs(const state_ikfom &prior) {
        if (!motion_pairs_ || motion_pair_counter_++ % paired_stride_ != 0) return;
        std::array<PointCloudXYZI,9> clouds;
        clouds[0] = *Measures.lidar;
        std::sort(clouds[0].points.begin(),clouds[0].points.end(),time_list);
        clouds[1] = *feats_undistort;
        size_t index = 2;
        for (const auto mode : {research::DeskewMode::Filter,research::DeskewMode::Continuous,
              research::DeskewMode::Translation,research::DeskewMode::Rotation,
              research::DeskewMode::ContinuousImu,research::DeskewMode::MixedTranslation,
              research::DeskewMode::MixedRotation})
            if (!p_imu->renderMotion(Measures,mode,clouds[index++])) return;
        const size_t count = clouds[0].size();
        if (std::any_of(clouds.begin(),clouds.end(),
                [count](const auto &cloud) { return cloud.size() != count; })) return;
        for (size_t i=0; i<count; i+=24) {
            motion_pairs_ << lidar_end_time << ',' << clouds[0][i].curvature * 1e-3 << ',' << i;
            auto world_at=[&](const PointType &p) {
                const V3D local(p.x,p.y,p.z);
                const V3D xyz=prior.rot*(prior.offset_R_L_I*local+prior.offset_T_L_I)+prior.pos;
                PointType world;
                world.x=xyz.x(); world.y=xyz.y(); world.z=xyz.z();
                return world;
            };
            const auto reference=world_at(clouds[1][i]);
            PointVector fixed_neighbors;
            std::vector<float> fixed_distances(NUM_MATCH_POINTS);
            ikdtree.Nearest_Search(reference,NUM_MATCH_POINTS,fixed_neighbors,fixed_distances);
            VF(4) fixed_plane;
            const bool fixed_ok=fixed_neighbors.size()==NUM_MATCH_POINTS &&
                fixed_distances.back()<=5 && esti_plane(fixed_plane,fixed_neighbors,.1f);
            for (const auto &cloud : clouds) {
                const auto &p = cloud[i];
                const V3D local(p.x,p.y,p.z);
                const auto world=world_at(p);
                PointVector neighbors;
                std::vector<float> distances(NUM_MATCH_POINTS);
                ikdtree.Nearest_Search(world,NUM_MATCH_POINTS,neighbors,distances);
                float error = std::numeric_limits<float>::quiet_NaN();
                VF(4) plane;
                if (neighbors.size()==NUM_MATCH_POINTS && distances.back() <= 5 && esti_plane(plane,neighbors,.1f)) {
                    const float residual = std::abs(plane.head<3>().dot(world.getVector3fMap()) + plane[3]);
                    if (residual < std::sqrt(local.norm()) / 9.) error = residual;
                }
                const double fixed_error=fixed_ok ? fixed_plane.head<3>().dot(world.getVector3fMap())+fixed_plane[3]
                      : std::numeric_limits<double>::quiet_NaN();
                motion_pairs_ << ',' << p.x << ',' << p.y << ',' << p.z << ',' << error << ',' << fixed_error;
            }
            motion_pairs_ << '\n';
        }
    }

    void timer_callback()
    {
        if (scan_waiting_ || sync_packages(Measures))
        {
            std::optional<go2_leg_odometry_exp::LegFusion::Clock::time_point> observation_deadline;
            double actual_wait_ms = 0.;
            if (leg_fusion_ && replay_input_.empty() && observation_wait_ms_ > 0.) {
                using Clock = go2_leg_odometry_exp::LegFusion::Clock;
                const auto now = Clock::now();
                if (!scan_waiting_) scan_ready_ = now;
                observation_deadline = scan_ready_ + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double, std::milli>(observation_wait_ms_));
                scan_waiting_ = now < *observation_deadline;
                if (scan_waiting_) return;
                actual_wait_ms = std::chrono::duration<double, std::milli>(now - scan_ready_).count();
            }
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            scan_deadline_ = observation_deadline;
            if (guarded_startup_) {
                if (lidar_end_time<last_guarded_scan_-.5) {
                    restart_frontend();
                    startup_.restart(lidar_end_time,"clock_epoch");
                    if (leg_fusion_) leg_fusion_->rebase_async_clock(lidar_end_time);
                }
                last_guarded_scan_=lidar_end_time;
                if (startup_.waiting()) {
                    if (leg_fusion_ && replay_trace)
                        observations_.feed_arrivals(lidar_end_time+observation_wait_ms_*1e-3,
                            *leg_fusion_,leg_delivery_delay_,delivery_jitter_,delivery_reorder_,delivery_duplicate_);
                    const double leg_speed=leg_fusion_ ? leg_fusion_->windowStatus(lidar_end_time-.18,lidar_end_time).median_speed
                        : std::numeric_limits<double>::quiet_NaN();
                    if (!startup_.ingest(Measures,leg_speed)) return;
                    MeasureGroup stationary=Measures;
                    stationary.imu=startup_.samples();
                    p_imu->Process(stationary,kf,feats_undistort);
                    research::Matrix23d initial_cov=kf.get_P();
                    initial_cov.block<3,3>(12,12).diagonal().setConstant(initial_velocity_sigma_*initial_velocity_sigma_);
                    // E: initialize the attitude in the map gauge of the IMU at rest.
                    const std::string experiment=std::getenv("E_MODE")?std::getenv("E_MODE"):"";
                    if (experiment.find("pin")!=std::string::npos) {
                        initial_cov.block<3,3>(3,3).diagonal().setConstant(1.e-6);
                        initial_cov.block<3,3>(15,15).diagonal().setConstant(1.e-7);
                    }
                    // Numerical fixed-state limit, retain positive pivots for information inversions.
                    if (experiment.find("fixg")!=std::string::npos)
                        initial_cov.block<2,2>(21,21).diagonal().setConstant(1.e-14);
                    if (experiment.find("fixa")!=std::string::npos)
                        initial_cov.block<3,3>(18,18).diagonal().setConstant(1.e-14);
                    kf.change_P(initial_cov);
                    const auto &g=kf.get_x().grav;
                    startup_.initialized(lidar_end_time,V3D(g[0],g[1],g[2]));
                    return;
                }
                if (!p_imu->guardImuCoverage(Measures,startup_.imuGap())) {
                    startup_.gap(lidar_end_time);
                    return;
                }
            }
            terrain::before();p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            const bool at_map_event = lidar_end_time - first_lidar_time >= map_event_s_;
            const bool fixed_map = map_mode_ == "fixed" && at_map_event && ikdtree.Root_Node;
            if (!fixed_map) lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            if (map_mode_ == "rebuild" && at_map_event && !map_restarted_ && feats_down_size > 5) {
                joint_geometry_.clear();
                ++map_epoch_;
                feats_down_world->resize(feats_down_size);
                for (int i = 0; i < feats_down_size; ++i)
                    pointBodyToWorld(&feats_down_body->points[i], &feats_down_world->points[i]);
                ikdtree.Build(feats_down_world->points);
                Localmap_Initialized = false;
                map_restarted_ = true;
            }
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                joint_geometry_.clear();
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5 && (!guarded_startup_ ||
                    static_cast<int>(feats_down_size)>=startup_.minimumPoints()))
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                    if (guarded_startup_ && startup_.phase()==research::FrontendStartup::Phase::Map)
                        startup_.mapReady(lidar_end_time);
                    if (map_pub_en || pcd_save_en)
                        *pcl_wait_pub += *feats_down_world;
                }
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            if (runtime_pos_log) fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            const double elapsed = lidar_end_time - first_lidar_time;
            const bool in_branch = elapsed >= correspondence_start_ &&
                                   elapsed < correspondence_start_ + correspondence_duration_;
            correspondence_replay.scan(lidar_end_time, feats_down_size, in_branch);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            const bool async_prior = scan_frequency_ > 0 && p_imu->imuOnlyAvailable();
            const auto predicted_state = async_prior ? p_imu->imuOnlyState() : state_point;
            const bool geometry_active = geometry_monitor_ && geometry_monitor_->start(lidar_end_time, feats_down_size);
            scan_geometry = geometry_active ? geometry_monitor_.get() : nullptr;
            if (geometry_active && geometry_pre_match_) pre_leg_geometry(predicted_state);
            research::JointGeometry joint_input;
            double joint_geometry_ms=0.;
            if (geometry_active && joint_enabled_) {
                const double start=omp_get_wtime();
                joint_geometry_.advance(lidar_end_time);
                const double in_fault=elapsed-joint_fault_start_;
                const bool active_fault=!replay_input_.empty() && joint_fault_start_>=0. &&
                    in_fault>=0. && in_fault<joint_fault_duration_;
                if (active_fault && (joint_fault_=="map_reset" || joint_fault_=="clock_reset")) joint_geometry_.clear();
                std::optional<research::JointSample> pre;
                if (joint_options_.timing=="pre")
                    pre.emplace(research::JointSample{geometry_monitor_->beforeLeg(),lidar_end_time,
                                                     geometry_monitor_->sequence(),odom_frame});
                joint_input=joint_geometry_.select(lidar_end_time,geometry_monitor_->sequence(),odom_frame,
                    joint_options_,pre ? &*pre : nullptr,active_fault ? joint_fault_lag_ : 0);
                if (active_fault) joint_input=research::faultGeometry(joint_input,joint_fault_,in_fault);
                joint_geometry_ms=(omp_get_wtime()-start)*1000.;
                if (pre) joint_geometry_ms+=pre->geometry.compute_ms;
            }
            if (replay_trace) replay_trace->reset();
            const bool record_stages = replay_trace && replay_trace->stages_enabled();
            Eigen::Matrix<double, 23, 1> pred_diagonal, leg_diagonal;
            if (record_stages)
                pred_diagonal = async_prior ? p_imu->imuOnlyCovariance().diagonal() : kf.get_P().diagonal();
            research::Matrix23d pred_cov, leg_cov;
            if (stage_detail_.enabled() || geometry_active)
                pred_cov = async_prior ? p_imu->imuOnlyCovariance() : kf.get_P();
            research::NumericalFingerprint observation_hash;
            double reset_norm = 0., covariance_change = 0.;
            double arrival = std::numeric_limits<double>::quiet_NaN();
            std::int64_t stamp = -1;
            bool timing_timeout = false;
            double shadow_seconds = 0.0;
            if (leg_shadow_) {
                const double shadow_start = omp_get_wtime();
                if (replay_trace) observations_.feed(lidar_end_time, observation_lookahead_, *leg_shadow_);
                leg_shadow_->evaluate(state_point.rot.toRotationMatrix(), state_point.vel, kf.get_P(),
                                       lidar_end_time);
                shadow_seconds = omp_get_wtime() - shadow_start;
            }
            else if (leg_fusion_ && scan_frequency_ == 0 && (!guarded_startup_ || startup_.running())) {
                // Week 9 active mode: one leg velocity update per scan, applied
                // to the scan-end propagated state and used as the prior of the
                // original LiDAR iterated update below.
                const double fusion_start = omp_get_wtime();
                if (replay_trace) {
                    if (observation_wait_ms_ > 0. || delivery_jitter_ > 0. ||
                        delivery_reorder_ || delivery_duplicate_) {
                        actual_wait_ms = observation_wait_ms_;
                        observations_.feed_arrivals(lidar_end_time + actual_wait_ms * 1e-3,
                            *leg_fusion_, leg_delivery_delay_, delivery_jitter_,
                            delivery_reorder_, delivery_duplicate_);
                    } else
                        observations_.feed(lidar_end_time, observation_lookahead_, *leg_fusion_,
                                           leg_delivery_delay_);
                }
                auto evaluation = leg_fusion_->evaluate(state_point, kf.get_P(), lidar_end_time,
                                            observation_deadline, branch_reset_off_ && in_branch,
                                            joint_input,joint_geometry_ms);
                if (stage_detail_.enabled()) {
                    timing_timeout = observation_wait_ms_ > 0. && !evaluation.matched;
                    reset_norm = evaluation.reset_norm;
                    covariance_change = evaluation.covariance_change;
                    if (evaluation.matched) {
                        const auto &leg = evaluation.message;
                        stamp = rclcpp::Time(leg.header.stamp).nanoseconds();
                        arrival = research::Observations::arrival(stamp, leg_delivery_delay_,
                                                                  delivery_jitter_, delivery_reorder_);
                        observation_hash.add(stamp);
                        observation_hash.xyz(leg.velocity);
                        for (const auto covariance : leg.covariance) observation_hash.add(covariance);
                        observation_hash.add(leg.valid);
                    }
                }
                if (evaluation.applied) {
                    const auto &lv=evaluation.message.velocity; terrain::observe_leg(lidar_end_time,lv.x,lv.y,lv.z);
                    kf.change_x(*evaluation.candidate);
                    research::Matrix23d posterior = evaluation.update.covariance;
                    kf.change_P(posterior);
                    state_point = kf.get_x();
                }
                shadow_seconds = omp_get_wtime() - fusion_start;
            }
            const auto after_leg = state_point;
            if (paired_stride_ > 0) record_motion_pairs(after_leg);
            if (record_stages) leg_diagonal = kf.get_P().diagonal();
            if (stage_detail_.enabled() || geometry_active) leg_cov = kf.get_P();
            const bool lidar_update = map_mode_ != "imu_leg" || !at_map_event;
            if(terrain::f.enabled&&startup_.running()&&lidar_update)terrain::begin(leg_fusion_?leg_fusion_->windowStatus(Measures.lidar_beg_time,lidar_end_time).valid_ratio:0.);
            terrain::redo_transport=lidar_transport_ && static_cast<bool>(leg_fusion_);
            if (lidar_update) kf.update_iterated_dyn_share_modified(
                LASER_POINT_COV, solve_H_time, lidar_transport_ && static_cast<bool>(leg_fusion_));
            state_point = kf.get_x();
            scan_geometry = nullptr;
            const bool geometry_finished=geometry_active && geometry_monitor_->finish();
            if (geometry_finished) {
                geometry_monitor_->covariance(pred_cov, leg_cov, kf.get_P());
                if (joint_enabled_)
                    joint_geometry_.store({geometry_monitor_->lastIteration(),lidar_end_time,
                                           geometry_monitor_->sequence(),odom_frame});
                if (geometry_pub_) publishGeometry();
            }
            if (guarded_startup_ && startup_.validating()) {
                const bool numeric=research::validateLegCandidate(state_point) &&
                    kf.get_P().allFinite() && state_point.vel.norm()<.6;
                if (!startup_.validate(lidar_end_time,effct_feat_num,res_mean_last,numeric)) {
                    restart_frontend();
                    return;
                }
                if (!startup_.running()) return;
            }
            if(terrain::f.t==lidar_end_time||terrain::f.audit)terrain::commit();
            // Post-LiDAR velocity for the scan that just took a leg update
            // (fusion_post.csv).  Read-only diagnostic: it never writes the filter.
            if (leg_fusion_ && scan_frequency_ == 0) {
              leg_fusion_->record_post_lidar(state_point, kf.get_P(), lidar_end_time);
            }
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            if (lidar_update && !fixed_map) map_incremental();
            if (map_pub_en || pcd_save_en)
                *pcl_wait_pub += *feats_down_world;
            t5 = omp_get_wtime();
            if (record_stages)
                replay_trace->stage(lidar_end_time, after_leg, pred_diagonal, leg_diagonal, kf.get_P().trace());
            if (replay_trace && map_sample_stride_ > 0)
                replay_trace->map_scan(lidar_end_time, *feats_down_body, map_sample_stride_);
            if (replay_trace)
                replay_trace->frame(lidar_end_time, ikdtree.validnum(), t5 - t0,
                                    shadow_seconds, predicted_state, state_point, kf.get_P());
            if (stage_detail_.enabled()) {
                research::NumericalFingerprint match;
                if (lidar_update)
                    for (std::size_t i = 0; i < Nearest_Points.size(); ++i) {
                        match.add(point_selected_surf[i]);
                        match.add(Nearest_Points[i].size());
                        for (const auto &point : Nearest_Points[i]) match.xyz(point);
                    }
                std::uint64_t map_hash = 0;
                if (replay_trace->count % 25 == 1) {
                    research::NumericalFingerprint map;
                    PointVector points;
                    ikdtree.flatten(ikdtree.Root_Node, points, NOT_RECORD);
                    for (const auto &point : points) map.xyz(point);
                    map_hash = map.value();
                }
                stage_detail_.frame(lidar_end_time, Measures, predicted_state, after_leg, state_point,
                    pred_cov, leg_cov, kf.get_P(), match.value(), map_hash, observation_hash.value(),
                    reset_norm, covariance_change, actual_wait_ms, arrival, stamp, timing_timeout);
            }
            if (keyframes_.enabled())
                write_keyframe(geometry_finished ? geometry_monitor_->lastIteration() : research::GeometryResult{});
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath_);
            if (scan_pub_en)      publish_frame_world(pubLaserCloudFull_);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body_);
            if (effect_pub_en) publish_effect_world(pubLaserCloudEffect_);
            // if (map_pub_en) publish_map(pubLaserCloudMap_);

            /*** Debug variables ***/
            if (runtime_pos_log && time_log_counter < MAXN)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                if (fp) dump_lio_state_to_log(fp);
            }
        }
    }

    void map_publish_callback()
    {
        if (!map_pub_en && !pcd_save_en)
            return;
        filter_accumulated_map();
        if (map_pub_en && !pcl_wait_pub->empty())
            publish_map(pubLaserCloudMap_);
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        if (!pcd_save_en || map_file_path.empty() || pcl_wait_pub->empty())
        {
            res->message = "Map saving requires pcd_save_en, a map_file_path and a populated map.";
            return;
        }
        filter_accumulated_map();
        try
        {
            res->success = pcl::io::savePCDFileBinary(map_file_path, *pcl_wait_pub) == 0;
            res->message = res->success ? "Map saved to " + map_file_path : "PCD write failed";
        }
        catch (const std::exception &error)
        {
            res->message = error.what();
        }
    }

private:
    void publishGeometry()
    {
        const auto &record = geometry_monitor_->beforeLeg();
        fast_lio::msg::GeometryDiagnostics msg;
        msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(lidar_end_time * 1e9)));
        msg.header.frame_id = odom_frame;
        msg.scan_id = geometry_monitor_->sequence();
        msg.stage = "pre_leg";
        msg.valid = record.valid;
        msg.match_count = record.matches;
        msg.candidate_count = record.candidates;
        msg.weak_rank = record.weak_rank;
        msg.translation_ratio = record.translation_ratio;
        msg.rotation_ratio = record.rotation_ratio;
        msg.residual_p95 = record.residual_p95;
        msg.compute_time_ms = record.compute_ms;
        for (int i = 0; i < 3; ++i) {
            msg.translation_eigenvalues[i] = record.g2[i];
            msg.rotation_eigenvalues[i] = record.rotation[i];
            for (int j = 0; j < 3; ++j) {
                msg.translation_eigenvectors[i*3+j] = record.axes(i,j);
                msg.weak_projector[i*3+j] = record.projector(i,j);
                msg.degeneracy_matrix[i*3+j] = record.degeneracy(i,j);
            }
        }
        geometry_pub_->publish(msg);
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
#ifdef FAST_LIO_WITH_LIVOX
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;
#endif

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    bool effect_pub_en = false, map_pub_en = false;
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};

    string replay_input_, replay_output_, replay_observations_;
    int scan_frequency_ = 0;
    research::FrontendStartup startup_;
    research::FrontendKeyframes keyframes_;
    bool guarded_startup_=false,keyframe_requested_=false;
    unsigned map_epoch_=0;
    std::string deskew_name_,keyframe_version_;
    double keyframe_displacement_=.5,keyframe_rotation_=.1745,keyframe_min_dt_=.5,keyframe_max_dt_=2.;
    double initial_velocity_sigma_=.05,last_guarded_scan_=-std::numeric_limits<double>::infinity();
    int keyframe_points_=100;
    bool scan_trace_enabled_ = false;
    int paired_stride_ = 0;
    size_t motion_pair_counter_ = 0;
    std::ofstream motion_pairs_;
    std::optional<go2_leg_odometry_exp::LegFusion::Clock::time_point> scan_deadline_;
    double observation_lookahead_ = 0.0, leg_delivery_delay_ = 0.0;
    double observation_wait_ms_ = 0.0, delivery_jitter_ = 0.0, map_event_s_ = 0.;
    bool delivery_reorder_ = false, delivery_duplicate_ = false;
    bool scan_waiting_ = false, stage_detail_enabled_ = false, map_restarted_ = false;
    bool lidar_transport_ = false;
    string map_mode_;
    string correspondence_input_, correspondence_record_;
    double correspondence_start_=55., correspondence_duration_=.1;
    bool branch_reset_off_=false;
    std::chrono::steady_clock::time_point scan_ready_;
    bool replay_stability_ = false;
    int map_sample_stride_ = 0;
    research::ScanTrace trace_;
    research::StageDetail stage_detail_;
    std::unique_ptr<research::GeometryMonitor> geometry_monitor_;
    rclcpp::Publisher<fast_lio::msg::GeometryDiagnostics>::SharedPtr geometry_pub_;
    bool geometry_pre_match_ = true;
    research::JointOptions joint_options_;
    research::JointGeometryCache joint_geometry_;
    std::string joint_fault_;
    double joint_fault_start_=-1.,joint_fault_duration_=0.;
    int joint_fault_lag_=0;
    bool joint_enabled_=false;
    research::Observations observations_;
    std::unique_ptr<go2_leg_odometry_exp::LegShadow> leg_shadow_;
    std::unique_ptr<go2_leg_odometry_exp::LegFusion> leg_fusion_;
    std::string leg_fusion_mode_ = "off";
    FILE *fp = nullptr;
    ofstream fout_pre, fout_out;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    try
    {
        auto node = std::make_shared<LaserMappingNode>();
        if (node->replay_requested())
            node->run_replay();
        else
            rclcpp::spin(node);
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    if (rclcpp::ok())
        rclcpp::shutdown();
    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        if (!fp2) return 0;
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
