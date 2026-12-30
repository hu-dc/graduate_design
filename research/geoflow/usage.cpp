#include <cstdio>
#include <dlfcn.h>
#include <atomic>
static std::atomic<int> calls{0},ok{0};
extern "C" bool _ZN9ORB_SLAM38Tracking16PredictStateOdomEv(void* self) {
 static auto original=(bool(*)(void*))dlsym(RTLD_NEXT,"_ZN9ORB_SLAM38Tracking16PredictStateOdomEv");
 bool result=original(self);++calls;if(result)++ok;
 if(calls%50==1) std::fprintf(stderr,"OdomUpdate %d %d\n",calls.load(),ok.load());
 return result;
}
__attribute__((destructor)) static void report(){std::fprintf(stderr,"OdomUpdate %d %d\n",calls.load(),ok.load());}
