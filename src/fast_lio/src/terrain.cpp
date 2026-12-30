#include "terrain.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
namespace terrain{
using namespace Eigen;
Filter f;
struct HistoryL {
 struct Frame {V move,leg;double dt;bool ok;};
 std::deque<Frame> window;
 std::deque<double> scales;
 V last=V::Zero(),velocity=V::Zero(),slow=V::Zero(),ground=V::Zero(),gn=V::Zero();
 double stamp=-1,prev=-1,groundT=-1,dist=0,scale=.99,ds=0,dz=0,rate=0,fast=0,trend=0;
 int cnt=0;
 FILE *log=nullptr;
 void clear(){window.clear();scales.clear();slow.setZero();prev=groundT=-1;scale=.99;cnt=0;}
} hl;
void observe_leg(double t,double x,double y,double z){hl.stamp=t;hl.velocity=V(x,y,z);}

namespace {
struct Spatial {
 V start=V::Zero(),last=V::Zero(),slope=V::Zero(),memory=V::Zero();
 R info=R::Identity();
 int frame=0; double residual=0, mix=0, obs=0, applied=0;
 FILE *in=nullptr,*out=nullptr; double row[6]{}; bool held=false;
 void reset(const V& x){start=last=x;memory.setZero();slope.setZero();info.setIdentity();frame=0;}
 void step(const V& x,const V& up,const V& av,bool valid,bool dual,double t){
  frame++; applied=0;residual=0;
  V d=x-last;last=x;d-=up*up.dot(d);
  if(dual){
   if(!in)in=fopen(getenv("H_PAIR"),"rb");
   if(!in)return;
   while(!held||row[0]<t-1e-7){
    if(fread(row,sizeof(double),6,in)!=6)return;
    held=true;
   }
   if(row[0]>t+1e-7)return;
   held=false;
   if(!valid)return;
   V a(row[1],row[2],0);double w=1./(1.+pow((row[3]-a.dot(slope))/.03,2));
   info+=w*a*a.transpose();memory+=w*a*row[3];slope=info.ldlt().solve(memory);
   residual=std::clamp(a.dot(slope)+row[4]-up.dot(x-start),-.025,.025);
  }else if(valid){
   V g=av-up*av.dot(up);
   slope+=.08*(g-slope)/(1.+(g-slope).squaredNorm()/.0004);
   residual=std::clamp(slope.dot(d),-.003,.003);
  }
 }
} spatial;
}
namespace {
struct Monitor {
 FILE *stream=nullptr,*log=nullptr;double stamp=-1;V l=V::Zero();V recent=V::Zero();double seen=-1;
 bool read(double now){
  if(!stream) {
   const char *name=getenv("E_VQF");if(!name)return false;
   stream=fopen(name,"rb"); if(!stream)return false;
   log=fopen((f.dir+"/tilt.csv").c_str(),"w");
   fprintf(log,"t,angle,trust,age,gx,gy,gz,ux,uy,uz,span\n");
  }
  while(stamp<=now) {
   if(stamp>=0){recent=l;seen=stamp;}
   double a[4]; if(fread(a,sizeof(double),4,stream)!=4){stamp=1e25;break;}
   if(!std::isfinite(a[0])||a[0]<=stamp)return false;
   stamp=a[0];l=V(a[1],a[2],a[3]);
  }
  return now>=seen&&now-seen<.012&&recent.allFinite()&&fabs(recent.norm()-1)<1e-6;
 }
} mon;
struct Revisit {
 std::deque<Patch> history;
 FILE* log=nullptr;
 double dz=0,used=0,vel=0,age=0;
 V weakAxis=V::Zero();
 bool eligible=false;
} jh;
bool assisted=false,ci=false;
double span=0;
}

R skew(V v){R K;K<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return K;}
bool safeNoise(const M& Q){
 if(!Q.allFinite()||Q.rows()==0||Q.rows()!=Q.cols()||!Q.isApprox(Q.transpose(),1.e-11))return false;
 Eigen::LDLT<M> ld(Q);
 return ld.info()==Eigen::Success&&ld.vectorD().minCoeff()>1.e-13;
}
bool normalOK(const V& u){return u.allFinite()&&fabs(u.norm()-1.)<1.e-6;}
bool Filter::contact(double support,double latency,bool slip){
 if(!leg)return true;
 if(!std::isfinite(support)||support<=0||support>1||!std::isfinite(latency)||latency>.055||latency<0||slip||support<ratio){streak=0;return false;}
 streak=std::min(streak+1,recovery);return streak>=recovery;
}
bool Filter::mapready(const Pose& s)const{
 return s.lidar().allFinite()&&s.r.allFinite()&&s.b.allFinite()&&s.v.allFinite()&&(!active||(normalOK(axis)&&normalOK(anchor.n)&&normalOK(local)&&std::isfinite(anchor.d)&&std::isfinite(anchor.var)&&anchor.var>0&&cnt>=30&&anchor.p.allFinite()));
}
bool Filter::postok(const M& p){
 if(!p.allFinite()||p.norm()<1.e-15||(p-p.transpose()).norm()>1.e-9*p.norm())return false;
 if(optimized){
  Eigen::LLT<M> chol(p);
  if(chol.info()==Success){pmin=0.;return true;}
 }
 pmin=minimum(p);return pmin>=-1.e-10;
}
void Filter::rollback(){
 reject=true;active=valid=false;std::fill(used.begin(),used.end(),0);n=0;shift=0;
}
void Filter::geometry(M& H){
 if(!enabled||H.rows()<5||(!option("weak")&&!option("cut")&&!option("soft")&&!option("spect")))return;
 Eigen::Matrix<double,6,6> G=H.leftCols(6).transpose()*H.leftCols(6)/H.rows();
 G.bottomRows(3)/=3.;G.rightCols(3)/=3.;
 SelfAdjointEigenSolver<R> ev(G.topLeftCorner(3,3));
 if(ev.info()!=Success)return;
 V u0=ev.eigenvectors().col(0);jh.weakAxis=u0;weakLambda=ev.eigenvalues()[0];weakYaw=std::atan2(u0.y(),u0.x());
 weak=std::clamp(weakLambda/.018,0.,1.);
 if(option("cut")||option("soft")){
  double gain=option("cut")?double(weakLambda>.005):std::sqrt(weak);
  H.leftCols(3)=(H.leftCols(3)*(R::Identity()-(1.-gain)*u0*u0.transpose())).eval();
 }
}
Filter::Filter(){
 variant=getenv("F_VARIANT")?getenv("F_VARIANT"):"";
 optimized=option("fast");leg=!option("noleg");
 if(getenv("F_RATIO"))ratio=atof(getenv("F_RATIO"));
 if(getenv("F_RECOVERY"))recovery=atoi(getenv("F_RECOVERY"));
 if(getenv("F_FAULT"))fault=getenv("F_FAULT");
 if(getenv("F_TIME"))startfault=atof(getenv("F_TIME"));
 mode=getenv("D_MODE")?getenv("D_MODE"):"off";dir=getenv("D_DIR")?getenv("D_DIR"):"";
 enabled=mode!="off"&&!dir.empty();audit=getenv("D_AUDIT")&&atoi(getenv("D_AUDIT"));joint=mode=="joint";shadow=mode=="shadow"||mode=="split";
 if(enabled){
 health=fopen((dir+"/guard.csv").c_str(),"w");
 fprintf(health,"t,valid_ratio,ground,attitude,rows,accepted,rejected,streak,lambda,axis,weight,span\n");
 stats=fopen((dir+"/terrain.csv").c_str(),"w");
 fprintf(stats,"t,inliers,sd,d,gap,flat,valid,weight,anchor_age,nis,rows,commit,shift,pmin,sym,pre,post,gx,gy,gz,nx,ny,nz,support,dx,dy,dz,split\n");
 }
 if(audit){points=fopen((dir+"/tree.bin").c_str(),"wb");checks=fopen((dir+"/check.csv").c_str(),"w");fprintf(checks,"t,read_error,cov_read_error,publish_error,map_error,added,removed,matched,prior_trace,post_trace\n");}
}
void Filter::prepare(double time,const Pose&s,const V&up,const std::vector<V>&cloud,const V&integral,double elapsed,double support){
 const bool backward=(!first&&time<=lastT)||during("back",time,.095);
 if(backward){patches.clear();win.clear();sm.clear();first=true;streak=0;}
 reject=false;
 if(during("zero",time,.5))support=0;
 if(during("missing",time,1.))support=NAN;
 if(option("close"))support=0;
 bool groundOK=contact(support,during("late",time,2.)?.1:0.,during("slide",time,1.));
 hl.ds=hl.dz=hl.rate=hl.fast=hl.trend=0;
 if(first||backward||t-lastT>.30||time-lastT>.30)hl.clear();
 jh.dz=jh.used=jh.vel=jh.age=0;jh.eligible=false;
 t=time;used.assign(cloud.size(),0);cnt=0;active=valid=false;n=0;nis=0;weight=0;shift=0;sd=0;gap=0;dist=0;validity=std::isfinite(support)?support:0;ix=0;normal.setZero();
 assisted=mode.rfind("ci",0)==0;ci=false;span=0;
 if(first||t-lastT>.30||t<=lastT){patches.clear();sm.clear();win.clear();u=up.normalized();origin=u;jh.history.clear();sum.setZero();last=s.lidar();flat=false;first=false;travel=0;}
 lastT=t;sum+=integral;
 win.push_back({t,sum,s.v});double sec=mode=="short"?1.2:mode=="long"?3.6:2.4;
 while(win.size()>2&&t-win.front().t>sec+.001)win.pop_front();
 V g=sum-win.front().sum-s.v+win.front().v;g.normalize();
 if(t-win.front().t<sec*.82||(g-u).norm()>.05||!g.allFinite())g=u;
 sm.push_back(g);if(sm.size()>10)sm.pop_front();av.setZero();for(auto&v:sm)av+=v;av.normalize();
 if(first||win.size()==1||backward)spatial.reset(s.lidar());
 if(backward||!normalOK(u)||!s.r.allFinite()||!s.lidar().allFinite()){rollback();return;}
 if(assisted){
  if(!mon.read(t)||!u.allFinite())return;
  V obs=s.r*mon.recent;double dif=(obs-u).norm();
  ci=(dif<.055&&elapsed>.08&&elapsed<.13);
  if(mode.find("gate")!=std::string::npos)ci=ci&&validity>.70;
  jh.eligible=ci&&groundOK&&!during("noise",time,.3);
  if(jh.eligible&&av.allFinite()&&t-win.front().t>=1.98&&(av-u).norm()<.04)
    hl.slow+=.045*((av-u)-hl.slow);
  V refJ=obs;
  if(jh.eligible&&!option("novel")&&t-win.front().t>=1.98&&av.allFinite()&&(av-obs).norm()<.04){
    refJ=(.65*obs+.35*av).normalized();
    jh.vel=(refJ-obs).norm();
  }
  gravityL=s.r.transpose()*refJ;av=refJ;
  spatial.step(s.lidar(),u,av,ci&&groundOK&&!during("noise",time,.3),option("dual"),time);
  if(option("heightonly")){gravityL=mon.recent;av=obs;}
  if(!option("every")&&spatial.frame%3!=1&&dif<.008&&validity>=.5){ci=false;return;}
  if(!option("dense")&&spatial.frame%3!=1){if(!groundOK)patches.clear();return;}
  if(!ci||!groundOK||mode.find("plane")==std::string::npos||during("noise",time,.3)){
    if(!groundOK)patches.clear();
    return;
  }
 }else gravityL=s.r.transpose()*av;V upL=s.b.transpose()*s.r.transpose()*av;
 thread_local std::vector<size_t> ids;ids.clear();
 for(size_t i=0;i<cloud.size();++i){
  auto z=cloud[i].dot(upL);
  if(z<-.14&&z>-.85&&cloud[i].squaredNorm()<5.76&&i%3!=0&&(!option("sector")||fabs(cloud[i].y())<1.25))ids.push_back(i);}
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
 if(!normalOK(normal)||!normalOK(local)||!std::isfinite(sd)||!std::isfinite(dist))return;
 if(option("break")&&!patches.empty()&&((patches.back().n-normal).norm()>.015||fabs(patches.back().n.dot(s.lidar()-patches.back().p)-(dist-patches.back().d))>.01))patches.clear();
 valid=true;V p=s.lidar();double stride=(p-last).norm();last=p;
 if(!assisted&&win.size()==1&&gap<.015)origin=normal;
 bool next=flat?gap<.014835:gap<.007854;
 if(next!=flat){travel+=std::min(.1,stride);if(travel>=.2){flat=next;travel=0;}}else travel=0;
 if(mode=="single")flat=gap<.012;
 if(patches.empty())return;
 const Patch* best=nullptr;double cost=1e6;
 for(auto it=patches.rbegin();it!=patches.rend();++it){
  double age=t-it->t;if(age<.19)continue;
  bool far=mode=="revisit"&&age>=20;
  if(assisted&&ci){
   const double maxspan=mode.find("short")!=std::string::npos?.95:mode.find("five")!=std::string::npos?5.:mode.find("ten")!=std::string::npos?10.:20.;
   V delta=p-it->p;double dr=delta.norm();if(dr>maxspan||age>std::min(105.,maxspan*5.+3.))break;
   double dn=(normal-it->n).norm(),err=fabs(it->n.dot(delta)-(dist-it->d));
   if(dn>.021||err>.012+.0015*dr)break;
   if(dr>.06&&dn<.012&&sd<.006){best=&*it;span=dr;}
   continue;
  }
  if(!far&&age>2.6)continue;
  V delta=p-it->p;double dr=delta.norm(),dn=(normal-it->n).norm();
  double err=fabs(it->n.dot(delta)-(dist-it->d));
  if(dr>.95||err>.022||dn>(mode=="nearest"?.12:.021))continue;
  double value=mode=="nearest"?dr:dn*4+err*2+fabs(dr-.25)*.05-(far?.2:0);
  if(value<cost){best=&*it;cost=value;}
 }
 if(!best||(assisted&&!ci))return;
 if(option("handoff")&&s.v.dot(p-best->p)<-.018){patches.clear();return;}
 anchor=*best;axis=anchor.n;ref=anchor.n;
 if(mode=="legacy"&&!flat)return;
 if(mode=="strict"&&validity<.8)return;
 weight=1.;
 if(mode=="soft")weight=.35+.65*std::clamp((.014835-gap)/.00698,0.,1.);
 else if(mode!="nogate"&&!flat)weight=.65;
 if(mode=="support")weight*=.35+.65*validity;
 if(mode=="legacy")axis=origin;
 else if(mode!="nograv"&&mode!="gravitygate"&&mode!="normal"){
  V delta=av-origin;
  if(delta.norm()<.035)axis=(axis-axis.dot(u)*delta).normalized();
 }
 if(option("sym")){axis=(normal+ref).normalized();if(axis.dot(u)<0)axis=-axis;}
 if(!normalOK(axis)||!normalOK(ref)||anchor.var<=0||!std::isfinite(anchor.var))return;
 if(mode=="gravitygate"&&(av-u).norm()>.015)return;
 active=true;
 if(mode!="shadow"&&mode!="overlap")for(auto i:ids)used[i]=1;
}
void Filter::model(const Pose&s,M&H,X&b,X&sigma)const{
 const bool d=mode!="normal",orient=mode!="dist"&&mode!="legacy";
 int rows=int(d)+2*int(orient)+2*int(mode=="softgravity");H=M::Zero(rows,23);b=X::Zero(rows);sigma=b;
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
 if(mode=="softgravity"){
  Eigen::Matrix<double,2,3> U;U.row(0)=origin.unitOrthogonal();U.row(1)=origin.cross(U.row(0).transpose());
  H.block<2,3>(rows-2,3)=-U*s.r*skew(gravityL);
  b.tail(2)=U*(origin-s.r*gravityL);sigma.tail(2).setConstant(.05);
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
 if(assisted){
  if(mon.log)fprintf(mon.log,"%.9f,%.9g,%d,%.9g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.5g\n",t,(av-u).norm(),int(ci),t-mon.seen,av.x(),av.y(),av.z(),u.x(),u.y(),u.z(),span);
  if(!ci||!mapready(s)||!P.allFinite()||P.trace()>.10||mode=="cimon")return false;
  // Generalized covariance intersection for a partial observation with unknown prior correlation.
  bool useSpace=!option("omit")&&fabs(spatial.residual)>1e-9;
  int n0=active?3:2;
  n=n0+int(useSpace);M H=M::Zero(n,23);X b=X::Zero(n);M N=M::Identity(n,n);
  Eigen::Matrix<double,2,3> U;U.row(0)=u.unitOrthogonal();U.row(1)=u.cross(U.row(0).transpose());
  H.block<2,3>(0,3)=-U*s.r*skew(gravityL);b.head(2)=U*(u-s.r*gravityL);
  // Limit cumulative inflation on unobserved directions. Stop before ill-conditioning.
  const double mix=option("fixed")?.55:std::clamp(.55-.18*std::min(1.,(av-u).norm()/.025)-.08*(1.-weak)-.06*(1.-validity),.22,.55);
  spatial.mix=mix;
  if(P.trace()>.05||!postok(P)||P.diagonal().minCoeff()<=0)return false;
  const double stddev=mode.find("strong")!=std::string::npos?.0016:.002;
  N(0,0)=N(1,1)=stddev*stddev;
  if(active){
   V y=s.b*local;
   H.block<1,3>(2,0)=axis.transpose();H.block<1,3>(2,3)=-axis.transpose()*s.r*skew(s.l);
   b[2]=dist-anchor.d-axis.dot(s.lidar()-anchor.p);
   N(2,2)=9.e-6+anchor.var+sd*sd/cnt+span*span*4.e-6;
  }
  if(active)N(2,2)*=1.+pow(sd/.005,2)+pow(gap/.20,2);
  if(useSpace){
   H.block<1,3>(n0,0)=u.transpose();b[n0]=spatial.residual;
   N(n0,n0)=option("dual")?.000225:.000025;
  }
  if(!safeNoise(N))return false;
  if(mode.find("notilt")!=std::string::npos){
    if(!active)return false;
    n=1; H=H.bottomRows(1).eval();b=b.tail(1).eval();N=N.bottomRightCorner(1,1).eval();
  }
  M prior=P;
  if(mode.find("walk")!=std::string::npos&&mode.find("notilt")==std::string::npos){
    const double q=mode.find("wide")!=std::string::npos?36.e-6:mode.find("mild")!=std::string::npos?1.e-6:9.e-6;
    prior.block<3,3>(3,3)+=q*(R::Identity()-gravityL*gravityL.transpose());
  }
  M A=prior/(1.-mix);N/=mix;
  if(mode.find("split")!=std::string::npos){
   // CI in the observable marginal, retain the prior conditional distribution in the null space.
   M G=H*prior*H.transpose();LDLT<M> test(G);
   if(test.info()!=Success||!test.isPositive()||test.vectorD().minCoeff()<1.e-13)return false;
   M C=prior*H.transpose(); A=prior+(mix/(1.-mix))*C*test.solve(C.transpose());
  }M S=H*A*H.transpose()+N;
  LDLT<M> decomp(S);if(decomp.info()!=Success||!decomp.isPositive()||!b.allFinite())return false;
  nis=b.dot(decomp.solve(b));if(!std::isfinite(nis)||nis>(active?11.345:9.211))return false;
  M K=decomp.solve(H*A).transpose();
  if(!safeNoise(S))return false;
  if(option("limit"))K.topRows(2)*=.10;
  if(option("weak"))K.topRows(2)*=weak;
  // Restrict only the ground column before the Joseph covariance update.
  if(active&&!option("coupled")){
   double k=u.dot(K.block<3,1>(0,2));
   K.col(2).setZero(); K.block<3,1>(0,2)=u*k;
  }
  if(option("guard")&&weak<1.){
    V w=jh.weakAxis-u*u.dot(jh.weakAxis);
    if(w.norm()>.5){
      w.normalize();
      K.topRows(3)=(K.topRows(3)-(.8*(1.-weak))*w*(w.transpose()*K.topRows(3))).eval();
    }
  }
  if(useSpace)spatial.applied=u.dot(K.block<3,1>(0,n0))*b[n0];
  dx=K*b;M I=M::Identity(23,23)-K*H;
  Q=I*A*I.transpose()+K*N*K.transpose();
  // One bounded scalar height observation after CI, before posterior validation and map insertion.
  if(jh.eligible&&valid&&sd<.006&&!option("nohist")){
    double best=.35*.35;
    V here=s.lidar()+dx.head(3);
    for(auto it=jh.history.rbegin();it!=jh.history.rend();++it){
      if(t-it->t<15.)continue;
      V dr=here-it->p;
      double horizontal=(dr-u*u.dot(dr)).squaredNorm();
      if(horizontal>=best||(normal-it->n).norm()>.045)continue;
      double dz=dist-it->d-.5*(normal+it->n).dot(dr);
      if(fabs(dz)>=.12)continue;
      best=horizontal;jh.dz=dz;jh.age=t-it->t;
    }
    if(jh.age>0){
      double v=u.dot(Q.topLeftCorner(3,3)*u);
      double r=.00010+sd*sd+best*.0001;
      double k=std::min({.20,v/(v+r),.003/(fabs(jh.dz)+1.e-12)});
      jh.used=k*jh.dz;dx.head(3)+=u*jh.used;
      M J=M::Identity(23,23);J.topLeftCorner(3,3)-=k*u*u.transpose();
      Q=(J*Q*J.transpose()).eval();Q.topLeftCorner(3,3)+=k*k*r*u*u.transpose();
    }
  }
  if(option("causal")&&hl.prev>0){
   const double dt=t-hl.prev;
   V move=s.p+dx.head(3)-hl.last;
   const bool usable=jh.eligible&&std::abs(hl.stamp-t)<1e-5&&hl.velocity.allFinite()&&hl.velocity.norm()<1.2&&dt>.07&&dt<.14;
   V leg=s.r*hl.velocity*dt;
   hl.window.push_back({move,leg,dt,usable});
   while(hl.window.size()>50)hl.window.pop_front();
   auto project=[&](V a){a-=u*u.dot(a);return a;};
   auto scalar=[&](const V& axis,double innovation,double cap,double gain){
     double var=axis.dot(Q.topLeftCorner(3,3)*axis);
     double noise=std::max(1e-9,var*(1.-gain)/gain);
     double k=std::min(var/(var+noise),cap/(fabs(innovation)+1e-12));
     M J=M::Identity(23,23);J.topLeftCorner(3,3)-=k*axis*axis.transpose();
     Q=(J*Q*J.transpose()).eval();Q.topLeftCorner(3,3)+=noise*k*k*axis*axis.transpose();
     dx.head(3)+=axis*(k*innovation);
     return k*innovation;
   };
   if(usable&&hl.window.size()==50){
     V a=V::Zero(),b=V::Zero();double elapsed=0,path=0;int count=0;
     for(auto &w:hl.window)if(w.ok){a+=w.move;b+=w.leg;elapsed+=w.dt;path+=project(w.move).norm();count++;}
     a=project(a);b=project(b);
     if(count>=42&&a.norm()>.60&&b.norm()>.60&&a.norm()>.95*path&&a.dot(b)>.98*a.norm()*b.norm()){
       V dir=a.normalized();double ratio=a.norm()/b.norm();
       if(!option("noscale")&&++hl.cnt%45==0&&ratio>.96&&ratio<1.03){
         hl.scales.push_back(ratio);if(hl.scales.size()>31)hl.scales.pop_front();
         if(hl.scales.size()>=4){auto q=hl.scales;std::sort(q.begin(),q.end());hl.scale=std::clamp(q[q.size()/2],.98,1.005);}
       }
       hl.rate=(dir.dot(b)*(option("noscale")?1.:hl.scale)-a.norm())/elapsed;
       double w=option("openrate")?1.:std::clamp((fabs(hl.rate)-.007)/.012,0.,1.);
       if(!option("openrate"))w*=.83+.17*(1.-weak);
       if(!option("nolong")&&w>0)hl.ds=scalar(dir,hl.rate*dt*w,.005,.90);
     }
   }

   // Position-only pseudo-observation in the gravity-orthogonal plane.
   // Use pre-correction increments to avoid integrating our own adjustments.
   const char* qmode=std::getenv("Q_HORIZONTAL");
   if(qmode && *qmode!='0'){
     static double smooth=.16;
     smooth=.96*smooth+.04*weakLambda;
     double confidence=std::clamp((.15-smooth)/.075,0.,1.);
     V a=V::Zero(),b=V::Zero(),step=V::Zero();
     int count=0;double path=0,elapsed=0,weight=0,error=0;
     for(auto it=hl.window.rbegin();it!=hl.window.rend()&&elapsed<3.95;++it){
       if(!(it->dt>.07&&it->dt<.14))break;
       elapsed+=it->dt;
       if(!it->ok)continue;
       a+=project(it->move);b+=project(it->leg);path+=project(it->leg).norm();++count;
     }
     if(usable&&count>=32&&elapsed>=3.95&&path>.42&&b.norm()>.93*path&&a.dot(b)>.86*a.norm()*b.norm()){
       V axis=b.normalized();
       V residual=b*hl.scale-a;
       if(*qmode=='d')residual=axis*axis.dot(residual);
       error=residual.norm();
       weight=*qmode=='a'?1.:std::clamp((error-.035)/.060,0.,.96);
       if (*qmode=='g'||*qmode=='s'||*qmode=='v'){
         double gate=std::clamp((error-.025)/.065,0.,1.);
         weight=confidence;
         if(*qmode=='s') weight*=.79+.21*gate;
         if(*qmode=='v') residual-=(.8*(1.-gate)*axis.dot(residual))*axis;
       }
       if(error>1e-8 && weight>0){
         V gain_input=weight*residual/count;
         // Avoid double counting the frozen longitudinal step.
         if(a.norm()>1e-8)gain_input-=a.normalized()*hl.ds*((*qmode=='g'||*qmode=='s'||*qmode=='v')?confidence:1.);
         double norm=gain_input.norm();
         if(norm>1e-8){
           V dir=gain_input/norm;
           step=dir*scalar(dir,norm,.005,.86);
         }
       }
     }
     static FILE* audit_q=fopen((dir+"/horizontal.csv").c_str(),"w");
     fprintf(audit_q,"%.9f,%d,%d,%.9g,%.9g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",t,int(usable),count,error,weight,step.x(),step.y(),step.z(),u.dot(step),Q.diagonal().minCoeff(),Q.trace());
   }
   if(jh.eligible&&!option("noheight")&&dt>.07&&dt<.14){
     hl.trend=project(move).dot(hl.slow);
     double medium=hl.trend;
     if(valid&&sd<.006&&hl.groundT>0&&t-hl.groundT<.55&&gap<.012&&(normal-hl.gn).norm()<.011){
       V d=s.lidar()+dx.head(3)-hl.ground;
       double err=dist-hl.dist-u.dot(d);
       if(fabs(err)<.012&&d.norm()<.26){hl.fast=err;medium=.32*err+.68*hl.trend;}
     }
     if(fabs(medium)>1e-10)hl.dz=scalar(u,medium,.0012,.45);
   }
  }
  shift=dx.head(3).norm();
  return dx.allFinite()&&Q.allFinite()&&shift<.018&&dx.segment(3,3).norm()<.012;
 }
 if(!active||joint)return false;
 M H;X b,sigma;model(s,H,b,sigma);n=b.size();
 M N=sigma.array().square().matrix().asDiagonal();
 M S=H*P*H.transpose()+N;
 LDLT<M> l(S);if(l.info()!=Success||!l.isPositive()||!b.allFinite()||!P.allFinite())return false;
 nis=b.dot(l.solve(b));if(!std::isfinite(nis)||nis>(n==1?6.635:n==2?9.211:n==5?15.086:11.345))return false;
 M K=l.solve(H*P).transpose();
 dx=K*b;M I=M::Identity(23,23)-K*H;Q=I*P*I.transpose()+K*N*K.transpose();
 shift=dx.head(3).norm();return !shadow&&dx.allFinite()&&Q.allFinite()&&shift<.018&&dx.segment(3,3).norm()<.012;
}
void Filter::finish(const Pose&s,const M&P,int status){
 if(option("causal")){
   if(!hl.log){hl.log=fopen((dir+"/causal.csv").c_str(),"w");fprintf(hl.log,"t,ok,eligible,leg,rate,scale,ds,fast,trend,dz\n");}
   fprintf(hl.log,"%.9f,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",t,status,int(jh.eligible),int(fabs(hl.stamp-t)<1e-5),hl.rate,hl.scale,hl.ds,hl.fast,hl.trend,hl.dz);
   hl.last=s.p;hl.prev=t;
   if(status&&valid&&jh.eligible&&sd<.006&&gap<.012){hl.ground=s.lidar();hl.gn=s.r*s.b*local;hl.groundT=t;hl.dist=dist;}
 }
 if(!jh.log){jh.log=fopen((dir+"/online.csv").c_str(),"w");fprintf(jh.log,"t,status,blend,age,dz,step,weak,eligible\n");}
 if(jh.log)fprintf(jh.log,"%.9f,%d,%.10g,%.6g,%.10g,%.10g,%.8g,%d\n",t,status,jh.vel,jh.age,jh.dz,jh.used,weak,int(jh.eligible));
 if(status>0&&valid&&!reject&&jh.eligible&&sd<.006){
   jh.history.push_back({s.lidar(),s.r*s.b*local,dist,t,sd*sd});
   while(!jh.history.empty()&&t-jh.history.front().t>900.)jh.history.pop_front();
 }
 if(!spatial.out){spatial.out=fopen((dir+"/spatial.csv").c_str(),"w");fprintf(spatial.out,"t,mix,residual,contribution,accepted,ground\n");}
 if(spatial.out)fprintf(spatial.out,"%.9f,%.6g,%.9g,%.9g,%d,%d\n",t,spatial.mix,spatial.residual,spatial.applied,status,int(active));
 if(health)fprintf(health,"%.9f,%.6g,%d,%d,%d,%d,%d,%d,%.9g,%.8g,%.6g,%.6g\n",t,validity,int(active),int(ci),n,status,int(reject),streak,weakLambda,weakYaw,weak,span);
 if(valid&&!reject&&(!assisted||status)&&(!active||status||shadow)){
  patches.push_back({s.lidar(),s.r*s.b*local,dist,t,std::max(1e-6,(P.topLeftCorner(3,3)*normal).dot(normal))+sd*sd/cnt});
  while(!patches.empty()&&t-patches.front().t>(assisted?110.:mode=="revisit"?900:3.0))patches.pop_front();
 }
 if(!enabled)return;
 rel=(P-P.transpose()).norm()/P.norm();post=P.trace();V v=s.lidar();
 fprintf(stats,"%.9f,%d,%.9g,%.9g,%.9g,%d,%d,%.6g,%.6g,%.8g,%d,%d,%.9g,%.8g,%.6g,%.10g,%.10g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.5g,%.10g,%.10g,%.10g,%ld\n",t,cnt,sd,dist,gap,flat,valid,weight,active?t-anchor.t:0.,nis,n,status,shift,pmin,rel,pre,post,av.x(),av.y(),av.z(),normal.x(),normal.y(),normal.z(),validity,v.x(),v.y(),v.z(),std::count(used.begin(),used.end(),1));
}
}
double terrain::minimum(const M &v){Eigen::SelfAdjointEigenSolver<M> es(v,Eigen::EigenvaluesOnly);return es.info()==Eigen::Success?es.eigenvalues().minCoeff():-1;}
