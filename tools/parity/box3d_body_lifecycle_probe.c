#include "test_world.c"
int main(void){typedef uint64_t(*Scene)(int,int*);Scene scenes[]={LocatorSleepWakeScene,LocatorAwakeNeighborScene,LocatorDestroyScene,LocatorKinematicScene,LocatorTransferScene};for(int i=0;i<5;i++){int failed=0;uint64_t h=scenes[i](1,&failed);printf("%d %016llx %d\n",i,(unsigned long long)h,failed);}return LocatorFastFlagTest();}
