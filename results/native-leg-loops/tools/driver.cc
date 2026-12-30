#include <glog/logging.h>
// Isolated, file-only Gazebo replay. -fno-access-control allows direct injection
// into the original queues and read-only inspection after worker shutdown.
#include "interface/ros2/ros_interface.h"
#include "preprocess/kinematics.h"
#include "core/slam/backend/backend.h"
#include "core/slam/backend/loop_closure/loop_closure.h"
#include "core/slam/tool/slam_result_saver.h"
#include "input.hpp"
#include <tbb/global_control.h>
using namespace legkilo;
int main(int argc,char** argv) {
 if(argc!=6)return 2;
 tbb::global_control limit(tbb::global_control::max_allowed_parallelism,2);
 google::InitGoogleLogging(argv[0]); FLAGS_logtostderr=true;
 rclcpp::init(0,nullptr);
 {
 RosInterface r(std::make_shared<rclcpp::Node>("offline_kilo"),nullptr);
 if(!r.initParamAndReset(argv[1]))return 3;
 r.createPublishers();
 std::ifstream cloud(argv[2],std::ios::binary), kin(argv[3],std::ios::binary);
 double b[35];kin.read((char*)b,sizeof b);
 int scans=0;const int count=atoi(argv[5]);
 while(scans<count) {
   auto scan=research::read_scan(cloud); if(!scan.msg)break;
   while(kin && b[0]<=scan.end_seconds+.008) {
     ros_compat::HighStateMsg msg;
     msg.stamp=research::stamp(llround(b[0]*1e9));
     for(int j=0;j<3;j++){msg.imu.gyroscope[j]=b[j+1];msg.imu.accelerometer[j]=b[j+4];}
     // Input order FR FL RR RL. The original processor swaps each pair;
     // its internal even-index feet have positive lateral offsets.
     for(int j=0;j<12;j++){msg.motor_state[j].q=b[j+7];msg.motor_state[j].dq=b[j+19];}
     for(int j=0;j<4;j++)msg.foot_force[j]=std::lround(std::clamp(b[j+31],0.,32767.));
     size_t prior=r.kin_imu_cache_.size();
     r.kinematicImuCallBack(std::make_shared<ros_compat::HighStateMsg>(msg));
     if(r.kin_imu_cache_.size()>prior)for(auto& foot:r.kin_imu_cache_.back().foot_pos_){foot[0]+=0.02557;foot[2]-=0.04232;}
     kin.read((char*)b,sizeof b);
   }
   r.lidarCallBack(std::move(scan.msg));
   if(std::abs(r.lidar_cache_.back().lidar_end_time_-scan.end_seconds)>1e-7)return 5;
   r.run();++scans;
 }
 // Three native one-second idle cycles for finalization, detection and consumption.
 std::this_thread::sleep_for(std::chrono::milliseconds(3200));
 r.stop();
 auto& backend=*r.backend_;auto lc=backend.loop_closure_.get();
 std::ofstream counts("counts.txt"),edges("attempts.txt");
 counts<<scans<<" "<<backend.finished_submaps_.size()<<" "<<backend.frame_queue_.size()<<" "<<(lc!=nullptr)<<" "<<(lc?lc->trigger_queue_.size():0)<<" "<<r.lidar_cache_.size()<<"\n";
 if(lc)for(auto& it:lc->history_candidates_){auto& c=it.second;
  edges<<c.i<<" "<<c.j<<" "<<c.attempts<<" "<<c.valid<<" "<<c.fetched<<"\n";}
 SLAMResultSaver saver;
 saver.setInputFolder(argv[4]);saver.setResultFolder(".");
 saver.setTrajectoryEnable(CoordType::IMU,TrajectoryFormat::TUM,TrajectoryType::ALL);
 saver.loadRuntimeRecords();std::vector<std::string> names;saver.saveTrajectories(names);
 }
 rclcpp::shutdown();
}
