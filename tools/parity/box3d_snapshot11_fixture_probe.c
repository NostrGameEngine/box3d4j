// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "physics_world.h"
#include "shape.h"
#include "recording.h"
#include "world_snapshot.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
// Geometry registry IDs carry replay identity; normalize process-local pointers in POD images.
static int normalizePointers(b3RecBuffer*buffer,b3World*world){
 for(int i=0;i<world->shapes.count;i++){
  b3Shape shape=world->shapes.data[i];
  if(shape.type!=b3_hullShape&&shape.type!=b3_meshShape&&shape.type!=b3_heightShape&&shape.type!=b3_compoundShape)continue;
  shape.materials=NULL;shape.userData=NULL;shape.userShape=NULL;
  int matches=0;
  for(int offset=0;offset<=buffer->size-(int)sizeof(shape);offset++)if(memcmp(buffer->data+offset,&shape,sizeof(shape))==0){
   memset(buffer->data+offset+offsetof(b3Shape,hull),0,sizeof(shape.hull));matches++;
  }
  if(matches!=1){fprintf(stderr,"expected one shape POD image, found %d\n",matches);return 0;}
 }
 return 1;
}
int main(void){w32(10);for(int scene=0;scene<10;scene++){
 b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;wd.enableSleep=false;wd.enableContinuous=false;
 if(scene%2){wd.restitutionIterations=5;wd.enableRestitutionPropagation=true;wd.isotropicInertiaTolerance=.75f;}
 b3WorldId world=b3CreateWorld(&wd);b3Recording*rec=b3CreateRecording(64);b3RecBuffer buffer={0};
 if(scene>=2){b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){.125f,-.25f,.375f};bd.name="static-snapshot";bd.allowFastRotation=true;bd.safetyFactor=.125f;b3BodyId ground=b3CreateBody(world,&bd);
 b3ShapeDef sd=b3DefaultShapeDef();sd.enableSensorEvents=true;
 if(scene>=4){if(scene==7)sd.isSensor=true;b3Sphere sphere={{.125f,0,-.25f},.75f};b3CreateSphereShape(ground,&sd,&sphere);sd.isSensor=false;}
 if(scene>=3){bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){.625f,.5f,.375f};bd.name="dynamic-snapshot";bd.safetyFactor=2.f;b3BodyId body=b3CreateBody(world,&bd);
 if(scene>=4){if(scene==8){b3Capsule capsule={{-.25f,0,0},{.25f,0,0},.5f};b3CreateCapsuleShape(body,&sd,&capsule);}else if(scene==9){b3BoxHull box=b3MakeBoxHull(.5f,.25f,.375f);b3CreateHullShape(body,&sd,&box.base);}else{b3Sphere sphere={{-.125f,.125f,0},.5f};b3CreateSphereShape(body,&sd,&sphere);}}
 }
 }
 if(scene==5||scene==7)b3World_Step(world,0.f,1);
 if(scene==6||scene==8||scene==9)b3World_Step(world,1.f/60.f,4);
 b3SerializeWorld(b3GetWorldFromId(world),&buffer,rec);if(!normalizePointers(&buffer,b3GetWorldFromId(world)))return 3;w32(scene);w32(buffer.size);fwrite(buffer.data,1,(size_t)buffer.size,stdout);
 w32(rec->registry.entries.count);for(int i=0;i<rec->registry.entries.count;i++){b3GeometryEntry*e=rec->registry.entries.data+i;w32(e->kind);w32(e->byteCount);fwrite(e->bytes,1,(size_t)e->byteCount,stdout);}
 b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(world);
 }return ferror(stdout)?1:0;}
