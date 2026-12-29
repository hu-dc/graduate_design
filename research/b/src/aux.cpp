#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <Eigen/Eigenvalues>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>

using namespace gtsam;
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point t) {
  return std::chrono::duration<double,std::milli>(Clock::now()-t).count();
}

struct Node {
  Key id;
  int epoch;
  int64_t ns;
  Pose3 pose;
};
struct Edge {
  size_t token;
  char type;
  Key i,j;
  double huber;
  Pose3 measurement;
  Matrix6 information;
};

Pose3 readPose(std::istream& in) {
  double x=0,y=0,z=0,qx=0,qy=0,qz=0,qw=0;
  in>>x>>y>>z>>qx>>qy>>qz>>qw;
  Vector3 p(x,y,z);
  Vector4 q(qw,qx,qy,qz);
  if (!in || !p.allFinite() || !q.allFinite() || std::abs(q.norm()-1.)>1e-5)
    throw std::runtime_error("invalid pose");
  return Pose3(Rot3::Quaternion(qw,qx,qy,qz),p);
}

void poseColumns(std::ostream& out,const Pose3& pose) {
  auto p=pose.translation();
  auto q=pose.rotation().toQuaternion();
  out<<p.x()<<','<<p.y()<<','<<p.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w();
}

// LC-B uses a projected, potentially rank-deficient whitened residual.

class PlaneHeight : public NoiseModelFactor1<Pose3>{
 Vector3 u;double d;
 public:
 PlaneHeight(Key id,Vector3 a,double b,double sig):NoiseModelFactor1<Pose3>(noiseModel::Isotropic::Sigma(1,sig),id),u(a),d(b){}
 Vector evaluateError(const Pose3&p,boost::optional<Matrix&> J=boost::none)const override{
 if(J){*J=Matrix::Zero(1,6);J->rightCols(3)=u.transpose()*p.rotation().matrix();}
 Vector r(1);r[0]=u.dot(p.translation())-d;return r;}
};
class ProjectedBetween final : public NoiseModelFactor2<Pose3,Pose3> {
  Pose3 measurement_;
  Matrix6 squareRoot_;
 public:
  ProjectedBetween(const Edge& e,const Matrix6& sqrtInfo)
      : NoiseModelFactor2(noiseModel::Unit::Create(6),e.i,e.j),
        measurement_(e.measurement),squareRoot_(sqrtInfo) {}
  Vector evaluateError(const Pose3& a,const Pose3& b,
                       boost::optional<Matrix&> ha=boost::none,
                       boost::optional<Matrix&> hb=boost::none) const override {
    Matrix6 da,db,dc;
    const auto predicted=a.between(b,da,db);
    const auto relative=measurement_.inverse().compose(predicted);
    const Vector6 residual=Pose3::Logmap(relative,dc);
    if (ha) *ha=squareRoot_*dc*da;
    if (hb) *hb=squareRoot_*dc*db;
    return squareRoot_*residual;
  }
};

NonlinearFactor::shared_ptr factor(const Edge& e) {
  const auto symmetric=(e.information+e.information.transpose())*.5;
  if (!e.information.allFinite() || (e.information-e.information.transpose()).norm()>1e-4
      || !std::isfinite(e.huber) || e.huber<0.)
    throw std::runtime_error("invalid information");
  Eigen::SelfAdjointEigenSolver<Matrix6> eigen(symmetric);
  if (eigen.eigenvalues().minCoeff()<-1e-7)
    throw std::runtime_error("indefinite information");
  if (e.type=='W') {
    const Matrix6 root=eigen.eigenvalues().cwiseMax(0.).cwiseSqrt().asDiagonal()
      *eigen.eigenvectors().transpose();
    return boost::make_shared<ProjectedBetween>(e,root);
  }
  if (eigen.eigenvalues().minCoeff()<=0.) throw std::runtime_error("singular full factor");
  SharedNoiseModel model=noiseModel::Gaussian::Information(e.information);
  if (e.huber>0.) model=noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(e.huber),model);
  return boost::make_shared<BetweenFactor<Pose3>>(e.i,e.j,e.measurement,model);
}

struct Engine {
  std::map<Key,Node> nodes;
  std::map<Key,std::vector<Edge>> pending;
  std::map<size_t,Edge> committed;
  std::set<std::pair<Key,Key>> loopPairs;
  std::set<size_t> tokens;
  NonlinearFactorGraph graph;
  Values initial;
  ISAM2 isam;
  bool live, guard;
  double jumpLimit, angleLimit;
  std::ostream& events;
  double updateSum=0.;
  size_t rejected=0;

  static ISAM2Params params() {
    ISAM2Params p;
    p.setRelinearizeThreshold(0.001);
    p.relinearizeSkip=1;
    return p;
  }
  Engine(bool incremental,bool guardEdges,double jump,double angle,std::ostream& eventStream)
      : isam(params()),live(incremental),guard(guardEdges),jumpLimit(jump),angleLimit(angle),events(eventStream) {
    events<<"token,kind,i,j,status,update_ms,jump_m,jump_deg\n";
  }
  void log(const Edge& e,const std::string& status,double elapsed,double m=0,double deg=0) {
    events<<e.token<<','<<e.type<<','<<e.i<<','<<e.j<<','<<status<<','<<elapsed<<','<<m<<','<<deg<<'\n';
  }
  void node(const Node& n) {
    if (nodes.count(n.id) || n.ns<=0) throw std::runtime_error("duplicate or invalid node");
    if (!nodes.empty() && (n.id<=nodes.rbegin()->first || n.epoch<nodes.rbegin()->second.epoch ||
         (n.epoch==nodes.rbegin()->second.epoch && n.ns<=nodes.rbegin()->second.ns)))
      throw std::runtime_error("out of order node");
    const bool anchor=nodes.empty() || n.epoch!=nodes.rbegin()->second.epoch;
    nodes.emplace(n.id,n);
    initial.insert(n.id,n.pose);
    if (anchor) {
      auto prior=boost::make_shared<PriorFactor<Pose3>>(n.id,n.pose,noiseModel::Isotropic::Sigma(6,1e-4));
      graph.add(prior);
      if (live) {
        NonlinearFactorGraph g; g.add(prior);
        Values v; v.insert(n.id,n.pose);
        isam.update(g,v);
      }
    }
  }
  void edge(const Edge& e) {
    auto start=Clock::now();
    auto invalid=[&](const std::string& why) {++rejected; log(e,why,ms(start));};
    if (!nodes.count(e.i) || !nodes.count(e.j) || e.i>=e.j
         || nodes.at(e.i).epoch!=nodes.at(e.j).epoch || !tokens.insert(e.token).second)
      return invalid("invalid_scope_or_token");
    if (e.type!='O' && e.type!='L' && e.type!='F' && e.type!='W')
      return invalid("invalid_type");
    if (e.type!='O' && !loopPairs.insert({e.i,e.j}).second)
      return invalid("duplicate_loop");
    NonlinearFactor::shared_ptr f;
    try { f=factor(e); } catch (const std::exception&) { return invalid("invalid_information"); }
    double m=0.,deg=0.;
    if (live) {
      NonlinearFactorGraph added; added.add(f);
      if(e.type=='O' && std::getenv("AUX")){
        std::ifstream file(std::getenv("AUX"));Key k;Vector3 a,b;double sigma,d,sh;
        while(file>>k>>a[0]>>a[1]>>a[2]>>b[0]>>b[1]>>b[2]>>sigma>>d>>sh)if(k==e.j){
         auto att=boost::make_shared<Pose3AttitudeFactor>(k,Unit3(a),noiseModel::Isotropic::Sigma(2,sigma),Unit3(b));added.add(att);graph.add(att);
         if(sh>0){auto height=boost::make_shared<PlaneHeight>(k,a,d,sh);added.add(height);graph.add(height);}
        }
      }
      Values v;
      if (!isam.valueExists(e.j)) {
        if (e.type!='O' || !isam.valueExists(e.i)) return invalid("missing_odometry");
        v.insert(e.j,isam.calculateEstimate<Pose3>(e.i).compose(e.measurement));
      }
      if (guard && e.type!='O') {
        try {
          const auto previous=isam.calculateEstimate<Pose3>(e.j);
          const auto priorPose=isam.calculateEstimate<Pose3>(e.i);
          const auto priorError=e.measurement.between(priorPose.between(previous));
          const auto priorAngle=Rot3::Logmap(priorError.rotation()).norm()*180./3.141592653589793;
          if (priorAngle>40. || priorError.translation().norm()>5.)
            return invalid("quarantined_innovation");
          ISAM2 trial=isam;
          trial.update(added,v);
          const auto candidate=trial.calculateEstimate<Pose3>(e.j);
          const auto delta=previous.between(candidate);
          m=delta.translation().norm();
          deg=Rot3::Logmap(delta.rotation()).norm()*180./3.141592653589793;
          if (!Pose3::Logmap(candidate).allFinite() || m>jumpLimit || deg>angleLimit) {
            ++rejected; log(e,"rolled_back",ms(start),m,deg); return;
          }
          isam=std::move(trial);
        } catch (const std::exception&) { return invalid("rolled_back_numeric"); }
      } else {
        isam.update(added,v);
      }
    }
    graph.add(f);
    committed[e.token]=e;
    const auto elapsed=ms(start);
    updateSum+=elapsed;
    log(e,"committed",elapsed,m,deg);
  }
  Values result(bool polish) {
    if (!live) {
      LevenbergMarquardtParams p;
      p.setMaxIterations(100);
      p.setRelativeErrorTol(1e-10);
      p.setAbsoluteErrorTol(1e-10);
      return LevenbergMarquardtOptimizer(graph,initial,p).optimize();
    }
    if (polish) {
      ISAM2UpdateParams args;
      args.force_relinearize=true;
      for (int i=0;i<7;++i) isam.update(NonlinearFactorGraph(),Values(),args);
    }
    return isam.calculateEstimate();
  }
  void correction(Key id,std::ostream& out) {
    const auto before=nodes.at(id).pose;
    const auto best=isam.calculateEstimate<Pose3>(id);
    out<<"C,"<<id<<','<<nodes.at(id).ns<<',';
    poseColumns(out,best.compose(before.inverse()));
    out<<std::endl;
  }
};

int main(int argc,char** argv) {
  try {
    std::cout<<std::setprecision(16);
    if (argc<6) throw std::runtime_error("usage: pose_graph batch|incremental|stream input output events scores [jump_m angle_deg]");
    std::string mode(argv[1]);
    bool stream=mode=="stream";
    bool live=mode=="incremental" || stream;
    if (!live && mode!="batch") throw std::runtime_error("unknown mode");
    bool guard=argc>=8;
    std::ifstream input(argv[2]);
    std::istream& source=stream?std::cin:input;
    std::ofstream events(argv[4]);
    events<<std::setprecision(12);
    Engine engine(live,guard,guard?std::stod(argv[6]):0.,guard?std::stod(argv[7]):0.,events);
    const auto began=Clock::now();
    std::string line;
    while (std::getline(source,line)) {
      std::istringstream in(line);
      char op=0;
      in>>op;
      if (op=='N') {
        Node n{};
        in>>n.id>>n.epoch>>n.ns;
        n.pose=readPose(in);
        engine.node(n);
      } else if (op=='E') {
        Edge e{};
        in>>e.token>>e.type>>e.i>>e.j>>e.huber;
        e.measurement=readPose(in);
        for (unsigned r=0;r<6;++r) for (unsigned c=0;c<6;++c) in>>e.information(r,c);
        if (!in) throw std::runtime_error("incomplete edge");
        engine.edge(e);
      } else if (op=='C' && stream) {
        Key key; in>>key;
        if (!in) throw std::runtime_error("invalid correction request");
        engine.correction(key,std::cout);
      } else if (op=='Q') break;
      else if (op) throw std::runtime_error("invalid command");
    }
    if (engine.nodes.empty()) throw std::runtime_error("no nodes");
    const auto values=engine.result(true);
    const double total_ms=ms(began);
    std::ofstream out(argv[3]),scores(argv[5]);
    out<<std::setprecision(16)<<"id,epoch,stamp_ns,x,y,z,qx,qy,qz,qw\n";
    scores<<std::setprecision(14)<<"token,kind,i,j,before_cost,after_cost\n";
    for (const auto& [key,n]:engine.nodes) {
      out<<key<<','<<n.epoch<<','<<n.ns<<',';
      poseColumns(out,values.at<Pose3>(key));
      out<<'\n';
    }
    for (const auto& [token,e]:engine.committed) {
      auto f=factor(e);
      scores<<token<<','<<e.type<<','<<e.i<<','<<e.j<<','<<f->error(engine.initial)<<','<<f->error(values)<<'\n';
    }
    scores<<"summary,all,0,0,"<<engine.graph.error(engine.initial)<<','<<engine.graph.error(values)<<'\n';
    std::cerr<<std::setprecision(12)<<"solve_ms="<<total_ms<<" update_ms="<<engine.updateSum
             <<" rejected="<<engine.rejected<<" factors="<<engine.committed.size()<<'\n';
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 2; }
}
