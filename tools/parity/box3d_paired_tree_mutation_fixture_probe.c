// Generate against f36d061 with scalar C, -DNDEBUG and -ffp-contract=off.
// Pass a temporary native tree file path as argv[1]; gzip stdout with no timestamp.
#include "dynamic_tree.h"
#include <stdint.h>
#include <stdio.h>
#include <float.h>
#include <stdlib.h>
static uint32_t seed=0x071f6e3a;
static uint32_t rng(void){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void w64(uint64_t v){w32((uint32_t)v);w32((uint32_t)(v>>32));}
static b3AABB box(void){float x=.125f*(float)((int)(rng()%257)-128),y=.125f*(float)((int)(rng()%257)-128),z=.125f*(float)((int)(rng()%257)-128),r=.125f*(float)(1+rng()%8);return(b3AABB){{x-r,y-r,z-r},{x+r,y+r,z+r}};}

typedef struct Event { int id; uint64_t user; float argument; float result; } Event;
typedef struct QueryContext { const b3DynamicTree* tree; b3Vec3 point; int mode; int count; Event events[300]; } QueryContext;
static bool queryCallback(int id,uint64_t user,void* raw){QueryContext* c=raw;bool proceed=c->mode==0||id%4!=0;c->events[c->count++]=(Event){id,user,0,proceed?1.f:0.f};return proceed;}
static float closestCallback(float min,int id,uint64_t user,void* raw){QueryContext* c=raw;float value=b3DistanceSquared(c->point,b3AABB_Center(c->tree->nodes[c->tree->proxies[id].node].aabb));c->events[c->count++]=(Event){id,user,min,value};return value;}
static float castValue(int id,float fraction,int mode){return mode==0?fraction:id%4==0?-1.f:id%4==1?.5f*fraction:id%4==2?0.f:fraction;}
static float rayCallback(const b3RayCastInput* input,int id,uint64_t user,void* raw){QueryContext* c=raw;float value=castValue(id,input->maxFraction,c->mode);c->events[c->count++]=(Event){id,user,input->maxFraction,value};return value;}
static float boxCallback(const b3BoxCastInput* input,int id,uint64_t user,void* raw){QueryContext* c=raw;float value=castValue(id,input->maxFraction,c->mode);c->events[c->count++]=(Event){id,user,input->maxFraction,value};return value;}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void queries(b3DynamicTree* t,int step){
 for(int kind=0;kind<4;kind++){
  uint64_t mask=step%5==0?0:step%5==1?1:step%5==2?~0ull:step%5==3?0x101ull:((uint64_t)rng()<<32)|rng();bool all=(step&1)!=0;
  b3AABB root=b3DynamicTree_GetRootBounds(t);b3Vec3 center=b3AABB_Center(root),point=kind==1?b3MulSV(.5f,b3Add(root.lowerBound,center)):(b3Vec3){-32,center.y,center.z};
  b3AABB bounds=kind==0?(b3AABB){{-100,-100,-100},{100,100,100}}:(b3AABB){{point.x-3,point.y-3,point.z-3},{point.x+3,point.y+3,point.z+3}};
  b3Vec3 delta={64,0,0};float fraction=(step%7==0)?.125f:1.f;
  QueryContext c={.tree=t,.point=point,.mode=step%3};b3TreeStats stats;float minimum=step%7==0?1.f:FLT_MAX;
  w32(kind);w64(mask);w32(all?1:0);w32(c.mode);wv(point);wv(bounds.lowerBound);wv(bounds.upperBound);wv(delta);wf(fraction);wf(minimum);
  if(kind==0)stats=b3DynamicTree_Query(t,bounds,mask,all,queryCallback,&c);
  else if(kind==1)stats=b3DynamicTree_QueryClosest(t,point,mask,all,closestCallback,&c,&minimum);
  else if(kind==2){b3RayCastInput input={point,delta,fraction};stats=b3DynamicTree_RayCast(t,&input,mask,all,rayCallback,&c);}
  else{b3BoxCastInput input={bounds,delta,fraction};stats=b3DynamicTree_BoxCast(t,&input,mask,all,boxCallback,&c);}
  wf(minimum);w32(stats.nodeVisits);w32(stats.leafVisits);w32(c.count);
  for(int i=0;i<c.count;i++){Event e=c.events[i];w32(e.id);w64(e.user);wf(e.argument);wf(e.result);}
 }
}


static const char* savePath;
static void writeFile(void){FILE* f=fopen(savePath,"rb");if(!f)exit(21);fseek(f,0,SEEK_END);long size=ftell(f);fseek(f,0,SEEK_SET);w32((uint32_t)size);uint8_t* data=malloc((size_t)size);if(fread(data,1,(size_t)size,f)!=(size_t)size)exit(22);fwrite(data,1,(size_t)size,stdout);free(data);fclose(f);}
static void saveCases(b3DynamicTree* t,int step){
 if(step%64!=0)return;
 b3DynamicTree_Save(t,savePath);
 FILE* f=fopen(savePath,"rb");if(!f)exit(23);fseek(f,0,SEEK_END);long size=ftell(f);fseek(f,0,SEEK_SET);uint8_t* original=malloc((size_t)size);if(fread(original,1,(size_t)size,f)!=(size_t)size)exit(24);fclose(f);
 writeFile();float scales[]={0,.5f,2.25f};
 for(int i=0;i<3;i++){f=fopen(savePath,"wb");if(!f)exit(25);fwrite(original,1,(size_t)size,f);fclose(f);b3DynamicTree loaded=b3DynamicTree_Load(savePath,scales[i]);if(loaded.version==0)exit(26);b3DynamicTree_Save(&loaded,savePath);wf(scales[i]);writeFile();b3DynamicTree_Destroy(&loaded);}
 free(original);
}

static void dump(b3DynamicTree* t){
 w32(t->nodeEnd);w32(t->nodeCapacity);w32(t->proxyCount);w32(t->proxyCapacity);w32((uint32_t)t->pairFreeList);w32((uint32_t)t->proxyFreeList);w32(t->dfsOrdered?1:0);w32(t->swapNodes?1:0);w32(t->rebuildCapacity);
 fwrite(t->nodes,sizeof(b3TreeNode),(size_t)t->nodeEnd,stdout);fwrite(t->parents,sizeof(int32_t),(size_t)t->nodeEnd,stdout);fwrite(t->proxies,sizeof(b3TreeProxy),(size_t)t->proxyCapacity,stdout);
 int moved[300];int count=b3DynamicTree_GatherMovedProxies(t,moved);w32((uint32_t)count);fwrite(moved,sizeof(int),(size_t)count,stdout);
}
int main(int argc,char** argv){
 if(argc!=2)return 2;savePath=argv[1];
 b3DynamicTree t=b3DynamicTree_Create(1);w32(1024);
 for(int step=0;step<1024;step++){
  int op=(int)(rng()%11),id=-1,result=0;uint64_t category=0,user=0;b3AABB bounds={0};
  if(t.proxyCount==0)op=0;else if(t.proxyCount>128&&op==0)op=1;
  if(op!=0){int nth=(int)(rng()%(uint32_t)t.proxyCount);for(int i=0;i<t.proxyCapacity;i++)if(t.proxies[i].node!=-1&&nth--==0){id=i;break;}}
  if(op==0){bounds=box();category=((uint64_t)rng()<<32)|rng();user=0xfedcba9800000000ull|rng();id=b3DynamicTree_CreateProxy(&t,bounds,category,user);result=id;}
  else if(op==1)b3DynamicTree_DestroyProxy(&t,id);
  else if(op==2){bounds=box();b3DynamicTree_MoveProxy(&t,id,bounds);}
  else if(op==3||op==5){bounds=t.nodes[t.proxies[id].node].aabb;bounds.lowerBound.x-=.125f;bounds.lowerBound.y-=.25f;bounds.lowerBound.z-=.375f;bounds.upperBound.x+=.125f;bounds.upperBound.y+=.25f;bounds.upperBound.z+=.375f;if(op==3)b3DynamicTree_EnlargeProxy(&t,id,bounds);else b3DynamicTree_MarkProxyMoved(&t,id,bounds);}
  else if(op==4)b3DynamicTree_MarkProxyMovedSerial(&t,id);
  else if(op==6)b3DynamicTree_ClearMoved(&t);
  else if(op==7)result=b3DynamicTree_Rebuild(&t,false);
  else if(op==8)result=b3DynamicTree_Rebuild(&t,true);
  else if(op==9)b3DynamicTree_Refit(&t);
  else{category=((uint64_t)rng()<<32)|rng();b3DynamicTree_SetCategoryBits(&t,id,category);}
  w32((uint32_t)op);w32((uint32_t)id);w64(category);w64(user);fwrite(&bounds,sizeof(bounds),1,stdout);w32((uint32_t)result);dump(&t);queries(&t,step);saveCases(&t,step);
 }
 b3DynamicTree_Destroy(&t);return ferror(stdout)?1:0;
}
