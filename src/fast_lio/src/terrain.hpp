#pragma once
#include <Eigen/Dense>
#include <vector>
#include <deque>
#include <string>
#include <cstdio>
namespace terrain{
using V=Eigen::Vector3d; using R=Eigen::Matrix3d;using M=Eigen::MatrixXd;using X=Eigen::VectorXd;
struct Pose{V p,l,v;R r,b;V lidar() const{return p+r*l;}};
struct Patch{V p,n;double d,t,var;};
struct Sample{double t;V sum,v;};
struct Filter{
 std::string mode,dir;bool audit,enabled,joint,shadow,reset=false;
 std::vector<unsigned char> used;std::deque<Patch> patches;std::deque<Sample> win;std::deque<V> sm;
 FILE* stats=nullptr;FILE* points=nullptr;FILE* checks=nullptr;
 V gravityL,u,origin,av,local,normal,ref,axis,sum=V::Zero(),last;Patch anchor;
 double t=0,dist=0,gap=0,sd=0,travel=0,nis=0,weight=0,lastT=-10,shift=0,dp=0,pmin=0,rel=0,post=0,pre=0,accTime=0,validity=0;
 int cnt=0,n=0,ix=0,prior=0;bool valid=false,active=false,flat=false,first=true,doit=false;
 int streak=0, recovery=1;double ratio=.5,weak=1,quality=1,weakLambda=0,weakYaw=0;
 bool leg=true, reject=false, optimized=false; std::string variant,fault; double startfault=0;
 FILE* health=nullptr; bool option(const char* k)const{return variant.find(k)!=std::string::npos;}
 bool during(const char* k,double now,double len)const{return fault==k&&now>=startfault&&now<startfault+len;}
 void geometry(M& H);
 bool contact(double ratio,double latency,bool slip);
 bool mapready(const Pose& s)const;
 bool postok(const M& P);
 void rollback();
 Filter();void prepare(double,const Pose&,const V&,const std::vector<V>&,const V&,double,double);
 void model(const Pose&,M&,X&,X&) const;
 void combine(const Pose&,M&,X&,double);
 bool solve(const Pose&,const M&,X&,M&);
 void finish(const Pose&,const M&,int);
};
extern Filter f;
}
namespace terrain {double minimum(const M &);}
