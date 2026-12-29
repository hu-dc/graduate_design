#include "terrain.hpp"
#include <iostream>
#include <cassert>
using namespace terrain;
using Eigen::AngleAxisd;
int main(){
 f.mode="hybrid";f.active=true;f.weight=.7;f.cnt=80;f.sd=.004;
 double err=0,absolute=0,worst=0,psd=1,sym=0,seq=0;int tests=0;
 for(double th:{-.7854,-.12,-.03,0.,.01,.03,.12,.7854}){
  f.axis=V(sin(th),0,cos(th));f.ref=f.axis;f.dist=.31;
  Pose s{V(.1,0,.3),V(.03,-.08,.16),V::Zero(),AngleAxisd(.5,V::UnitY()).toRotationMatrix(),AngleAxisd(-.7,V::UnitX()).toRotationMatrix()};
  f.local=s.b.transpose()*s.r.transpose()*f.ref;
  f.anchor={s.lidar()+V(0,.15,0)-.001*f.axis,f.axis,.31,0,.00001};
  M H;X b,sigma;f.model(s,H,b,sigma);
  auto measure=[&](Pose a){M h;X v,w;f.model(a,h,v,w);return v;};
  for(int i=0;i<23;i++){
   double eps=1e-6;Pose plus=s,minus=s;
   if(i<3){plus.p[i]+=eps;minus.p[i]-=eps;}
   else if(i<6){plus.r=s.r*AngleAxisd(eps,V::Unit(i-3));minus.r=s.r*AngleAxisd(-eps,V::Unit(i-3));}
   X num=(measure(minus)-measure(plus))/(2*eps);
   absolute=std::max(absolute,(num-H.col(i)).norm());
   if(num.norm()>1e-6)err=std::max(err,(num-H.col(i)).norm()/num.norm());
   tests++;
  }
  auto shift=V(0,.1,0);s.p+=shift;worst=std::max(worst,(measure(s)-b).norm());s.p-=shift;
  M D=M::Random(23,23);M P=1e-5*(D*D.transpose()+M::Identity(23,23));
  X dx;M Q;assert(f.solve(s,P,dx,Q));psd=std::min(psd,minimum(Q));sym=std::max(sym,(Q-Q.transpose()).norm()/Q.norm());
  M L=M::Random(10,23);X y=X::Random(10)*.001;
  M A=(P.inverse()+L.transpose()*L/.001).inverse();X a=A*L.transpose()*y/.001;
  M U=(A.inverse()+H.transpose()*sigma.array().square().inverse().matrix().asDiagonal()*H).inverse();
  M K=A*H.transpose()*(H*A*H.transpose()+sigma.array().square().matrix().asDiagonal().toDenseMatrix()).inverse();
  X j=U*(L.transpose()*y/.001+H.transpose()*sigma.array().square().inverse().matrix().asDiagonal()*b);
  seq=std::max(seq,(j-a-K*(b-H*a)).norm());
  f.dist=1.6;assert(!f.solve(s,P,dx,Q));
  f.dist=.31;M corrupt=-P*100;assert(!f.solve(s,corrupt,dx,Q));
  f.active=false;assert(!f.solve(s,P,dx,Q));f.active=true;
 }
 std::cout<<"directions,relative,absolute,invariance,min_eigen,symmetry,joint_delta\n"<<tests<<","<<err<<","<<absolute<<","<<worst<<","<<psd<<","<<sym<<","<<seq<<std::endl;
 assert(err<1e-4&&absolute<1e-6&&sym<1e-9&&psd>=-1e-10&&seq<1e-10);
}
