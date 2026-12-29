#include "terrain.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
namespace terrain{
using namespace Eigen;
Filter f;
R skew(V v){R K;K<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return K;}
Filter::Filter(){
 mode=getenv("D_MODE")?getenv("D_MODE"):"off";dir=getenv("D_DIR")?getenv("D_DIR"):"";
 enabled=mode!="off"&&!dir.empty();audit=getenv("D_AUDIT")&&atoi(getenv("D_AUDIT"));joint=mode=="joint";shadow=mode=="shadow"||mode=="split";
 if(enabled){
 stats=fopen((dir+"/terrain.csv").c_str(),"w");
 fprintf(stats,"t,inliers,sd,d,gap,flat,valid,weight,anchor_age,nis,rows,commit,shift,pmin,sym,pre,post,gx,gy,gz,nx,ny,nz,support,dx,dy,dz,split\n");
 }
 if(audit){points=fopen((dir+"/tree.bin").c_str(),"wb");checks=fopen((dir+"/check.csv").c_str(),"w");fprintf(checks,"t,read_error,cov_read_error,publish_error,map_error,added,removed,matched,prior_trace,post_trace\n");}
}
void Filter::prepare(double time,const Pose&s,const V&up,const std::vector<V>&cloud,const V&integral,double elapsed,double support){
 t=time;used.assign(cloud.size(),0);cnt=0;active=valid=false;n=0;nis=0;weight=0;shift=0;sd=0;gap=0;dist=0;validity=std::isfinite(support)?support:0;ix=0;normal.setZero();
 if(first||t-lastT>.30||t<=lastT){patches.clear();sm.clear();win.clear();u=up.normalized();origin=u;sum.setZero();last=s.lidar();flat=false;first=false;travel=0;}
 lastT=t;sum+=integral;
 win.push_back({t,sum,s.v});double sec=mode=="short"?1.2:mode=="long"?3.6:2.4;
 while(win.size()>2&&t-win.front().t>sec+.001)win.pop_front();
 V g=sum-win.front().sum-s.v+win.front().v;g.normalize();
 if(t-win.front().t<sec*.82||(g-u).norm()>.05||!g.allFinite())g=u;
 sm.push_back(g);if(sm.size()>10)sm.pop_front();av.setZero();for(auto&v:sm)av+=v;av.normalize();
 gravityL=s.r.transpose()*av;V upL=s.b.transpose()*s.r.transpose()*av;
 std::vector<size_t> ids;
 for(size_t i=0;i<cloud.size();++i){
  auto z=cloud[i].dot(upL);
  if(z<-.14&&z>-.85&&cloud[i].squaredNorm()<5.76&&i%3!=0)ids.push_back(i);}
 V center=V::Zero();
 for(int step=0;step<4;++step){
  if(ids.size()<30)return;
  center.setZero();R A=R::Zero();for(auto i:ids){center+=cloud[i];A+=cloud[i]*cloud[i].transpose();}
  center/=ids.size();A=A/ids.size()-center*center.transpose();
  SelfAdjointEigenSolver<R> eig(A);
  if(eig.info()!=Success||eig.eigenvalues()[1]<.008)return;
  local=eig.eigenvectors().col(0);if(local.dot(upL)<0)local=-local;
  dist=-center.dot(local);sd=sqrt(std::max(0.,eig.eigenvalues()[0]));
  if(step<3)ids.erase(std::remove_if(ids.begin(),ids.end(),[&](auto i){return fabs(local.dot(cloud[i])+dist)>(step?.018:.04);}),ids.end());
 }
 cnt=ids.size();normal=s.r*s.b*local;gap=(normal-av).norm();if(sd>.009||dist<.18||dist>.66||gap>.82)return;
 valid=true;V p=s.lidar();double stride=(p-last).norm();last=p;
 if(win.size()==1&&gap<.015)origin=normal;
 bool next=flat?gap<.014835:gap<.007854;
 if(next!=flat){travel+=std::min(.1,stride);if(travel>=.2){flat=next;travel=0;}}else travel=0;
 if(mode=="single")flat=gap<.012;
 if(patches.empty())return;
 const Patch* best=nullptr;double cost=1e6;
 for(auto it=patches.rbegin();it!=patches.rend();++it){
  double age=t-it->t;if(age<.19)continue;
  bool far=mode=="revisit"&&age>=20;
  if(!far&&age>2.6)continue;
  V delta=p-it->p;double dr=delta.norm(),dn=(normal-it->n).norm();
  double err=fabs(it->n.dot(delta)-(dist-it->d));
  if(dr>.95||err>.022||dn>(mode=="nearest"?.12:.021))continue;
  double value=mode=="nearest"?dr:dn*4+err*2+fabs(dr-.25)*.05-(far?.2:0);
  if(value<cost){best=&*it;cost=value;}
 }
 if(!best)return;
 anchor=*best;axis=anchor.n;ref=anchor.n;
 if(mode=="legacy"&&!flat)return;
 if(mode=="strict"&&validity<.8)return;
 weight=1.;
 if(mode=="soft")weight=.35+.65*std::clamp((.014835-gap)/.00698,0.,1.);
 else if(mode!="nogate"&&!flat)weight=.65;
 if(mode=="support")weight*=.35+.65*validity;
 if(mode=="legacy")axis=origin;
 else if(mode!="nograv"&&mode!="gravitygate"&&mode!="normal"){
  V delta=av-origin;if(mode=="gyro")delta.setZero();
  if(delta.norm()<.035)axis=(axis-axis.dot(u)*delta).normalized();
 }
 if(mode=="slope" || mode=="anchor" || mode=="tight" || mode=="tilt" || mode=="gyro"){
   // Grade-aware projection. Reconstruct local inclination in inertial coordinates.
   if(gap>.15||sd>.006) return;
   V correction=av-origin;
   if(correction.norm()>.035)return;
   weight=std::clamp(1.0-sd/.01,.25,1.);
   if(mode=="anchor"||mode=="tight"){
     axis=(.5*(normal+ref)-correction).normalized();
     if(gap<.0035)axis=origin;
   }
 }
 if(mode.rfind("axis",0)==0) {
  // Plane offset and a separately gated, bounded tilt observation. No height reset.
  weight=mode=="axisflat"&&flat?1.:.75;
  if(mode=="axisnogate")weight=1.;
  if(mode=="axisnomotion")axis=anchor.n;
  if(mode=="axisflat"&&gap<.003)axis=origin;
 }
 if(mode=="gravitygate"&&(av-u).norm()>.015)return;
 active=true;
 if(mode!="shadow"&&mode!="overlap")for(auto i:ids)used[i]=1;
}
void Filter::model(const Pose&s,M&H,X&b,X&sigma)const{
 const bool d=mode!="normal"&&mode!="axisnodist",orient=mode!="dist"&&mode!="axisnonormal"&&mode!="legacy";
 int rows=int(d)+2*int(orient)+2*int((mode=="softgravity"||mode.rfind("axis",0)==0||mode=="tilt"||mode=="anchor"||mode=="tight"||mode=="slope"||mode=="gyro"));H=M::Zero(rows,23);b=X::Zero(rows);sigma=b;
 if(d){
  H.block<1,3>(0,0)=axis.transpose();H.block<1,3>(0,3)=-axis.transpose()*s.r*skew(s.l);
  b[0]=dist-anchor.d-axis.dot(s.lidar()-anchor.p);
  sigma[0]=sqrt(.003*.003+sd*sd/cnt+anchor.var)/sqrt(weight);
 }
 if(orient){
  V y=s.b*local;Eigen::Matrix<double,2,3> B;B.row(0)=ref.unitOrthogonal();B.row(1)=ref.cross(B.row(0).transpose());
  H.block<2,3>(int(d),3)=-B*s.r*skew(y);
  b.segment(int(d),2)=B*(ref-s.r*y);sigma.segment(int(d),2).setConstant(.008/sqrt(weight));
 }
 if((mode=="softgravity"||mode.rfind("axis",0)==0||mode=="tilt"||mode=="anchor"||mode=="tight"||mode=="slope"||mode=="gyro")){
  Eigen::Matrix<double,2,3> U;U.row(0)=origin.unitOrthogonal();U.row(1)=origin.cross(U.row(0).transpose());
  H.block<2,3>(rows-2,3)=-U*s.r*skew(gravityL);
  b.tail(2)=U*(origin-s.r*gravityL);sigma.tail(2).setConstant(mode=="tight"?.0015:mode=="anchor"?.005:mode=="gyro"?.003:.01);
 }
 if((mode=="tight"||mode=="anchor")&&d)sigma[0]=std::max(.001,sigma[0]*.35);
 if(mode.rfind("axis",0)==0){
   double noise=mode=="axislow"?.0015:mode=="axishigh"?.0005:.00085;
   auto tilt=b.tail(2);
   sigma.tail(2).setConstant(noise);
   if(tilt.norm()>noise*2.0)tilt*=noise*2.0/tilt.norm();
   if(mode=="axisnoimu")sigma.tail(2).setConstant(10.);
 }
 for(int i=0;i<rows;i++)sigma[i]*=sqrt(std::max(1.,fabs(b[i])/(2.5*sigma[i])));
}
void Filter::combine(const Pose&s,M&h,X&y,double variance){
 if(!joint||!active)return;
 M H;X b,sd;model(s,H,b,sd);n=b.size();nis=(b.array()/sd.array()).matrix().squaredNorm();
 if(nis>11.345){n=0;return;}
 int m=y.size();h.conservativeResize(m+n,12);y.conservativeResize(m+n);
 for(int i=0;i<n;i++){h.row(m+i)=H.row(i).head(12)*sqrt(variance)/sd[i];y[m+i]=b[i]*sqrt(variance)/sd[i];}
}
bool Filter::solve(const Pose&s,const M&P,X&dx,M&Q){
 if(!active||joint)return false;
 M H;X b,sigma;model(s,H,b,sigma);n=b.size();
 M N=sigma.array().square().matrix().asDiagonal();
 M S=H*P*H.transpose()+N;
 LDLT<M> l(S);if(l.info()!=Success||!l.isPositive()||!b.allFinite()||!P.allFinite())return false;
 nis=b.dot(l.solve(b));if(!std::isfinite(nis)||nis>(n==1?6.635:n==2?9.211:n==5?15.086:n==4?13.277:11.345))return false;
 M K=l.solve(H*P).transpose();
 dx=K*b;M I=M::Identity(23,23)-K*H;Q=I*P*I.transpose()+K*N*K.transpose();
 shift=dx.head(3).norm();return !shadow&&dx.allFinite()&&Q.allFinite()&&shift<.018&&dx.segment(3,3).norm()<.012;
}
void Filter::finish(const Pose&s,const M&P,int status){
 if(valid&&(!active||status||shadow)){
  patches.push_back({s.lidar(),s.r*s.b*local,dist,t,std::max(1e-6,(P.topLeftCorner(3,3)*normal).dot(normal))+sd*sd/cnt});
  while(!patches.empty()&&t-patches.front().t>(mode=="revisit"?900:3.0))patches.pop_front();
 }
 if(!enabled)return;
 rel=(P-P.transpose()).norm()/P.norm();post=P.trace();V v=s.lidar();
 fprintf(stats,"%.9f,%d,%.9g,%.9g,%.9g,%d,%d,%.6g,%.6g,%.8g,%d,%d,%.9g,%.8g,%.6g,%.10g,%.10g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.5g,%.10g,%.10g,%.10g,%ld\n",t,cnt,sd,dist,gap,flat,valid,weight,active?t-anchor.t:0.,nis,n,status,shift,pmin,rel,pre,post,av.x(),av.y(),av.z(),normal.x(),normal.y(),normal.z(),validity,v.x(),v.y(),v.z(),std::count(used.begin(),used.end(),1));
}
}
double terrain::minimum(const M &v){Eigen::SelfAdjointEigenSolver<M> es(v,Eigen::EigenvaluesOnly);return es.info()==Eigen::Success?es.eigenvalues().minCoeff():-1;}
