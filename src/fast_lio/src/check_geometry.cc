#include "terrain.hpp"
#include <iostream>
#include <cassert>
using namespace terrain;
int main(){
 Pose s{V::Zero(),V::Zero(),V::Zero(),R::Identity(),R::Identity()};
 M P=1e-6*M::Identity(23,23),Q;X dx;
 std::cout<<"case,valid,used,pass\n";
 auto test=[&](const char *label,bool ok){
  std::cout<<label<<","<<f.valid<<","<<f.active<<","<<int(ok)<<std::endl;
  assert(ok);
 };
 auto run=[&](double t,double k,int form){
  std::vector<V> cloud;
  for(int a=-10;a<=10;a++)for(int b=-10;b<=10;b++){
   double x=.06*a,y=.06*b;
   if(form==1)cloud.emplace_back(.2,y,-.43+.02*a);
   if(form==2)cloud.emplace_back(x,y,-.38+.23*abs(x));
   if(!form)cloud.emplace_back(x,y,-.38+k*x);
  }
  f.prepare(t,s,V::UnitZ(),cloud,V::Zero(),.1,1.);
 };
 f.mode="hybrid";f.enabled=false;f.shadow=false;f.joint=false;
 int i=0;
 for(double k:{0.,.03,-.03,.35,-.35}){
  double t=2+2*i++;
  run(t,k,0);V v=V(-k,0,1).normalized();
  test(k==0?"level":k>0?"up":"down",f.valid&&!f.active&&(f.normal-v).norm()<1e-8);
  f.finish(s,P,0);run(t+.2,k,0);
  test("associate",f.active&&f.solve(s,P,dx,Q)&&dx.norm()<1e-8);
  f.finish(s,P,1);
 }
 run(12,0,1);test("wall",!f.valid&&!f.active);
 run(13,0,2);test("break",!f.active);
 run(14,0,3);test("missing",!f.valid&&!f.active);
 run(15,0,0);f.finish(s,P,0);run(14.9,0,0);test("backwards",f.patches.empty()&&!f.active);
 f.finish(s,P,0);run(17,0,0);test("gap",f.patches.empty()&&!f.active);
 f.finish(s,P,0);run(17.2,0,0);
 f.local=-f.local;f.ref=-f.ref;test("normal_sign",f.solve(s,P,dx,Q)&&dx.norm()<1e-8);
 f.dist=100;test("outlier",!f.solve(s,P,dx,Q));f.dist=.38;
 f.weight=0;test("zero_weight",!f.solve(s,P,dx,Q));f.weight=1;
 f.sd=NAN;test("invalid_noise",!f.solve(s,P,dx,Q));
}
