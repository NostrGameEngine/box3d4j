// Generate against 804557e with scalar C and -ffp-contract=off.
// Pass a temporary native tree file path as argv[1].
#include "box3d/box3d.h"
#include "broad_phase.h"
#include "dynamic_tree.h"
#include "physics_world.h"
#include "pairs_probe.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static uint32_t seed=0x721b93a5;
static uint32_t rng(void){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void w64(uint64_t v){w32((uint32_t)v);w32((uint32_t)(v>>32));}
static void dumpTree(b3DynamicTree* tree,const char* path){
 b3DynamicTree_Save(tree,path);FILE* f=fopen(path,"rb");if(!f)exit(21);fseek(f,0,SEEK_END);long size=ftell(f);fseek(f,0,SEEK_SET);uint8_t* data=malloc((size_t)size);if(fread(data,1,(size_t)size,f)!=(size_t)size)exit(22);w32((uint32_t)size);fwrite(data,1,(size_t)size,stdout);free(data);fclose(f);
}
int main(int argc,char** argv){
 if(argc!=2)return 2;w32(128);
 for(int sample=0;sample<128;sample++){
  b3WorldDef wd=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&wd);b3World* world=b3GetWorldFromId(id);
  int counts[3]={(int)(rng()%65),(int)(rng()%33),(int)(rng()%129)};
  if(sample<8){counts[0]=(sample&1)?1:0;counts[1]=(sample&2)?1:0;counts[2]=(sample&4)?1:0;}
  for(int type=0;type<3;type++)for(int i=0;i<counts[type];i++){
   b3BodyDef body=b3DefaultBodyDef();body.type=(b3BodyType)type;
   float separation=sample%7==0?8.f:.25f;
   body.position=(b3Pos){separation*(float)((int)(rng()%17)-8),separation*(float)((int)(rng()%17)-8),separation*(float)((int)(rng()%17)-8)};
   b3BodyId bodyId=b3CreateBody(id,&body);b3ShapeDef shape=b3DefaultShapeDef();b3Sphere sphere={{0,0,0},.125f*(float)(1+rng()%8)};
   b3CreateSphereShape(bodyId,&shape,&sphere);
  }
  for(int type=0;type<3;type++){
   b3DynamicTree* tree=world->broadPhase.trees+type;
   if(sample%3==0)b3DynamicTree_Rebuild(tree,true);
   b3DynamicTree_ClearMoved(tree);
   for(int proxy=0;proxy<tree->proxyCapacity;proxy++)if(tree->proxies[proxy].node!=-1){
    bool moved=sample%9==0?false:sample%9==1?true:sample%9==2?type==b3_staticBody:sample%9==3?type==b3_kinematicBody:(rng()%4)==0;
    if(moved)b3DynamicTree_MarkProxyMovedSerial(tree,proxy);
   }
  }
  w32((uint32_t)sample);for(int type=0;type<3;type++)dumpTree(world->broadPhase.trees+type,argv[1]);
  UpdatePairs(world);
  int count=world->taskContexts.data[0].pairKeys.count;w32((uint32_t)count);
  for(int i=0;i<count;i++)w64(world->taskContexts.data[0].pairKeys.data[i]);
  b3DestroyWorld(id);
 }
 return ferror(stdout)?1:0;
}
