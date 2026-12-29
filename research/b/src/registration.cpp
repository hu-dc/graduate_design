// Point-to-point, point-to-plane and generalized ICP in the historical LiDAR frame.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using V6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
using J36 = Eigen::Matrix<double, 3, 6>;
using Points = pcl::PointCloud<pcl::PointXYZ>;

struct Cloud {
  Points::Ptr points{new Points};
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  std::vector<Mat> cov;
  std::vector<Vec> normal;

  Cloud(const float* data, int count) : cov(count), normal(count) {
    points->reserve(count);
    for (int i = 0; i < count; ++i) {
      points->emplace_back(data[3*i], data[3*i+1], data[3*i+2]);
    }
    tree.setInputCloud(points);
    pcl::Indices ids(12);
    std::vector<float> distances(12);
    for (int i = 0; i < count; ++i) {
      const int n = tree.nearestKSearch((*points)[i], 12, ids, distances);
      Vec mean = Vec::Zero();
      for (int k = 0; k < n; ++k) mean += at(ids[k]);
      mean /= n;
      Mat scatter = Mat::Zero();
      for (int k = 0; k < n; ++k) {
        const Vec d = at(ids[k]) - mean;
        scatter.noalias() += d * d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Mat> eigen(scatter);
      const Mat basis = eigen.eigenvectors();
      normal[i] = basis.col(0);
      cov[i] = Mat::Identity() - .99 * normal[i] * normal[i].transpose();
    }
  }
  Vec at(const int i) const { return (*points)[i].getVector3fMap().cast<double>(); }
};

Mat skew(const Vec& p) {
  Mat m;
  m << 0, -p.z(), p.y(), p.z(), 0, -p.x(), -p.y(), p.x(), 0;
  return m;
}

struct Equation {
  M6 h = M6::Zero(), plane = M6::Zero();
  V6 b = V6::Zero();
  double squared = 0, surface_squared = 0;
  int count = 0;
};

Equation evaluate(const Cloud& src, const Cloud& ref, int mode, const Mat& rotation,
                  const Vec& translation, double gate, bool diagnostics) {
  Equation eq;
  pcl::Indices ids(1);
  std::vector<float> distances(1);
  for (size_t i = 0; i < src.points->size(); ++i) {
    const Vec p = rotation * src.at(i) + translation;
    if (!ref.tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()), 1, ids, distances)
        || distances[0] > gate*gate) continue;
    const int j = ids[0];
    const Vec residual = p - ref.at(j);
    const Vec& n = ref.normal[j];
    Mat w = Mat::Identity();
    if (mode == 1) w.noalias() = n*n.transpose();
    if (mode == 2) w = (ref.cov[j] + rotation * src.cov[i] * rotation.transpose()).inverse();
    const double norm = std::sqrt(distances[0]);
    const double robust = std::min(1., .18/std::max(norm,1e-10));
    J36 jacobian;
    jacobian.leftCols<3>().setIdentity();
    jacobian.rightCols<3>() = -skew(p);
    const Eigen::Matrix<double,6,3> jt_w = jacobian.transpose() * (robust*w);
    eq.h.noalias() += jt_w * jacobian;
    eq.b.noalias() += jt_w * residual;
    if (diagnostics) {
      const Eigen::Matrix<double,1,6> surface = n.transpose() * jacobian;
      eq.plane.noalias() += robust/(.05*.05)*surface.transpose()*surface;
    }
    eq.squared += distances[0];
    eq.surface_squared += std::pow(n.dot(residual),2);
    ++eq.count;
  }
  return eq;
}

extern "C" void* make_cloud(const float* points, int n) {
  if (n < 12) return nullptr;
  return new Cloud(points, n);
}

extern "C" void close_cloud(void* cloud) { delete static_cast<Cloud*>(cloud); }

static Vec up=Vec::UnitZ();extern "C" void set_up(double x,double y,double z){up=Vec(x,y,z).normalized();}
extern "C" int align_clouds(const void* source, const void* target, int method, double gate,
                           int max_iterations, double* transform, double* metrics, double* info) {
  if (!source || !target || method < 0 || method > 2 || gate <= 0 || max_iterations <= 0) return -1;
  const auto& src = *static_cast<const Cloud*>(source);
  const auto& ref = *static_cast<const Cloud*>(target);
  using RM4 = Eigen::Matrix<double,4,4,Eigen::RowMajor>;
  Eigen::Map<RM4> output(transform);
  Mat rotation = output.topLeftCorner<3,3>();
  Vec translation = output.topRightCorner<3,1>();
  bool converged = false;
  int it = 0;
  for (; it < max_iterations; ++it) {
    const double threshold = std::min(gate, std::max(.30, gate*std::pow(.83,it)));
    Equation eq = evaluate(src, ref, method, rotation, translation, threshold, false);
    if (eq.count < 25) break;
    eq.h.diagonal().array() += 1e-6 * std::max(1., eq.h.diagonal().maxCoeff());
    Eigen::Matrix<double,6,4> P=Eigen::Matrix<double,6,4>::Zero();P.topLeftCorner<3,3>().setIdentity();P.bottomRightCorner<3,1>()=up; V6 d = P*(P.transpose()*eq.h*P).ldlt().solve(-P.transpose()*eq.b);
    if (!d.allFinite()) break;
    d *= std::min({1., .35/std::max(1e-12,d.head<3>().norm()), .16/std::max(1e-12,d.tail<3>().norm())});
    const double angle = d.tail<3>().norm();
    Mat increment = Mat::Identity();
    if (angle > 1e-12) increment = Eigen::AngleAxisd(angle,d.tail<3>()/angle).toRotationMatrix();
    rotation = increment * rotation;
    translation = increment * translation + d.head<3>();
    if (threshold <= std::min(gate,.30)+1e-6 && d.head<3>().norm() < 5e-4 && angle < 1e-4) {
      converged = true;
      ++it;
      break;
    }
  }
  const Equation final = evaluate(src, ref, method, rotation, translation, std::min(.30,gate), true);
  if (final.count < 25 || !rotation.allFinite() || !translation.allFinite()) return 0;
  output.topLeftCorner<3,3>() = rotation;
  output.topRightCorner<3,1>() = translation;
  metrics[0] = final.count;
  metrics[1] = double(final.count)/src.points->size();
  metrics[2] = std::sqrt(final.squared/final.count);
  metrics[3] = std::sqrt(final.surface_squared/final.count);
  metrics[4] = it;
  metrics[5] = converged;
  using RM6 = Eigen::Matrix<double,6,6,Eigen::RowMajor>;
  Eigen::Map<RM6> information(info);
  information = final.plane;
  return 1;
}
