// Generate with the pinned 804557e release library and -ffp-contract=off.
#include "box3d/box3d.h"
#include "contact.h"
#include "recording.h"
#include "physics_world.h"
#include "sensor.h"
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void w32(unsigned x){unsigned char b[4]={x,x>>8,x>>16,x>>24};fwrite(b,1,4,stdout);}
static int complexScene(int scene){
 int kind=(scene-84)%9,variant=(scene-84)/9;
 b3WorldDef wd=b3DefaultWorldDef();wd.enableSleep=variant==2;wd.enableContinuous=false;
 b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&bd);
 b3BoxHull floor=b3MakeBoxHull(20,.5f,20);b3ShapeDef sd=b3DefaultShapeDef();b3CreateHullShape(ground,&sd,&floor.base);
 b3BodyId bodies[16];b3Sphere sphere={{0,0,0},.5f};
 for(int i=0;i<16;i++){bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){(i%4)*1.02f,.95f+(i/4)*1.02f,0};bodies[i]=b3CreateBody(world,&bd);b3CreateSphereShape(bodies[i],&sd,&sphere);}
 for(int i=0;i<4;i++)b3World_Step(world,1.f/60,4);
 b3DestroyBody(bodies[1]);b3DestroyBody(bodies[6]);b3DestroyBody(bodies[12]);
 for(int i=0;i<2;i++){bd.position=(b3Pos){10+i*2.f,5,0};bodies[i?6:12]=b3CreateBody(world,&bd);b3CreateSphereShape(bodies[i?6:12],&sd,&sphere);}
 b3FilterJointDef dead=b3DefaultFilterJointDef();dead.base.bodyIdA=bodies[0];dead.base.bodyIdB=bodies[15];b3JointId deadId=b3CreateFilterJoint(world,&dead);b3DestroyJoint(deadId,false);
 b3JointDef base=b3DefaultDistanceJointDef().base;base.bodyIdA=bodies[0];base.bodyIdB=bodies[15];base.collideConnected=true;
 if(kind==0){b3DistanceJointDef d=b3DefaultDistanceJointDef();d.base=base;b3CreateDistanceJoint(world,&d);}
 if(kind==1){b3FilterJointDef d=b3DefaultFilterJointDef();d.base=base;b3CreateFilterJoint(world,&d);}
 if(kind==2){b3MotorJointDef d=b3DefaultMotorJointDef();d.base=base;b3CreateMotorJoint(world,&d);}
 if(kind==3){b3ParallelJointDef d=b3DefaultParallelJointDef();d.base=base;b3CreateParallelJoint(world,&d);}
 if(kind==4){b3WeldJointDef d=b3DefaultWeldJointDef();d.base=base;b3CreateWeldJoint(world,&d);}
 if(kind==5){b3SphericalJointDef d=b3DefaultSphericalJointDef();d.base=base;b3CreateSphericalJoint(world,&d);}
 if(kind==6){b3RevoluteJointDef d=b3DefaultRevoluteJointDef();d.base=base;b3CreateRevoluteJoint(world,&d);}
 if(kind==7){b3PrismaticJointDef d=b3DefaultPrismaticJointDef();d.base=base;b3CreatePrismaticJoint(world,&d);}
 if(kind==8){b3WheelJointDef d=b3DefaultWheelJointDef();d.base=base;b3CreateWheelJoint(world,&d);}
 if(variant==1)b3Body_Disable(bodies[4]);
 for(int i=0;i<3;i++)b3World_Step(world,1.f/60,4);
 if(variant==2){for(int i=0;i<16;i++)if(i!=1)b3Body_SetAwake(bodies[i],false);}
 b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);
 for(int i=0;i<12;i++)b3World_Step(world,1.f/60,4);b3World_StopRecording(world);
 int size=b3Recording_GetSize(rec);const unsigned char*data=b3Recording_GetData(rec);
 if(!b3ValidateReplay(data,size,1)){fprintf(stderr,"native complex fixture replay failed %d\n",scene);return 2;}
 w32(scene);w32(size);fwrite(data,1,size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);return 0;
}
static uint32_t snapshotSeed=0x123edfab;
static float randomSnapshotFloat(float extent){snapshotSeed^=snapshotSeed<<13;snapshotSeed^=snapshotSeed>>17;snapshotSeed^=snapshotSeed<<5;return extent*(float)((int)(snapshotSeed%2049)-1024)/1024.f;}
static int meshSnapshotScene(int scene){
 int sample=scene-120,terrain=sample%3,kind=sample/3%3;bool dense=sample>=72;
 b3WorldDef wd=b3DefaultWorldDef();wd.enableSleep=false;wd.enableContinuous=false;wd.gravity=b3Vec3_zero;
 b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();
 bd.position=(b3Pos){randomSnapshotFloat(2),randomSnapshotFloat(1),randomSnapshotFloat(2)};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisY,.125f*(sample%3));
 b3BodyId ground=b3CreateBody(world,&bd);
 b3SurfaceMaterial materials[3];for(int i=0;i<3;i++){materials[i]=b3DefaultSurfaceMaterial();materials[i].friction=.125f*(i+1);materials[i].restitution=.25f*(i%3);materials[i].rollingResistance=.0625f*i;materials[i].tangentVelocity=(b3Vec3){.125f*i,0,-.25f*i};materials[i].userMaterialId=10+i;}
 b3ShapeDef sd=b3DefaultShapeDef();sd.materials=materials;sd.materialCount=3;sd.enableSpeculativeContact=(sample&2)==0;
 b3MeshData* mesh=NULL;b3HeightFieldData*height=NULL;b3CompoundData*compound=NULL;b3Vec3 scale={sample&1?-1.f:1.f,1,1};
 if(terrain==1){height=sample&1?b3CreateGrid(dense?33:7,dense?33:8,(b3Vec3){.25f,1,.25f},false):b3CreateWave(dense?33:7,dense?33:8,(b3Vec3){.25f,.125f,.25f},.25f,.5f,0);b3CreateHeightFieldShape(ground,&sd,height);}
 else{mesh=sample&4?b3CreateGridMesh(dense?33:7,dense?33:8,.25f,3,true):b3CreateWaveMesh(dense?33:7,dense?33:8,.25f,.125f,.25f,.5f);
  if(terrain==0)b3CreateMeshShape(ground,&sd,mesh,scale);
  else{b3CompoundMeshDef md={.meshData=mesh,.transform={{.125f,0,-.25f},b3Quat_identity},.scale=scale,.materials=materials,.materialCount=mesh->materialCount};b3CompoundDef cd={.meshes=&md,.meshCount=1};compound=b3CreateCompound(&cd);b3CreateBakedCompoundShape(ground,&sd,compound);}}
 bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.enableSleep=false;bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.0625f*(sample%7));b3BodyId moving=b3CreateBody(world,&bd);
 b3ShapeDef convex=b3DefaultShapeDef();convex.materials=materials+2;convex.materialCount=1;convex.enableSpeculativeContact=sd.enableSpeculativeContact;float radius=dense?3.f:.25f;
 if(kind==0){b3Sphere sphere={{.0625f,0,-.125f},radius};b3CreateSphereShape(moving,&convex,&sphere);}
 else if(kind==1){b3Capsule capsule={{-.25f,0,0},{.375f,.125f,.25f},radius};b3CreateCapsuleShape(moving,&convex,&capsule);}
 else{b3BoxHull hull=b3MakeOffsetBoxHull(radius,.25f,radius,(b3Vec3){.0625f,0,-.125f});b3CreateHullShape(moving,&convex,&hull.base);}
 for(int phase=0;phase<3;phase++){
  b3Vec3 local={randomSnapshotFloat(dense?.25f:.5f),.125f+randomSnapshotFloat(.25f),randomSnapshotFloat(.5f)};
  b3Pos position=b3TransformWorldPoint((b3WorldTransform){b3Body_GetPosition(ground),b3Body_GetRotation(ground)},local);
  b3Body_SetTransform(moving,position,b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.0625f*((sample+phase)%7)));b3World_Step(world,0,1);
 }
 // The solver only uses the active member of each contact cache union.
 // Fill the remaining bytes to exercise replay independently of the native allocator.
 b3World* source = b3GetWorldFromId(world);
 for (int i = 0; i < source->contacts.count; ++i) {
  b3Contact* contact = source->contacts.data + i;
  if (contact->contactId < 0 || !(contact->flags & b3_simMeshContact)) continue;
  for (int j = 0; j < contact->meshContact.triangleCache.count; ++j) {
   b3ContactCache* cache = &contact->meshContact.triangleCache.data[j].cache;
   size_t used = kind == 2 ? sizeof(b3SATCache)
                           : offsetof(b3SimplexCache, indexB) + sizeof(cache->simplexCache.indexB);
   memset((unsigned char*)cache + used, 0xa5, sizeof(*cache) - used);
  }
 }
 b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);
 for(int i=0;i<12;i++)b3World_Step(world,1.f/60,4);b3World_StopRecording(world);
 int size=b3Recording_GetSize(rec);const uint8_t* data=b3Recording_GetData(rec);
 if(!b3ValidateReplay(data,size,1)){fprintf(stderr,"native mesh snapshot replay failed %d\n",scene);return 2;}
 w32(scene);w32(size);fwrite(data,1,size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);if(mesh)b3DestroyMesh(mesh);if(height)b3DestroyHeightField(height);if(compound)b3DestroyCompound(compound);return 0;
}
static int wrappedGenerationScene(int scene){
 b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&bd);
 bd.type=b3_dynamicBody;bd.position=(b3Pos){0,10,0};b3ShapeDef sd=b3DefaultShapeDef();b3Sphere sphere={{0,0,0},.5f};
 for(int i=0;i<65536;i++){
  b3BodyId body=b3CreateBody(world,&bd);b3ShapeId shape=b3CreateSphereShape(body,&sd,&sphere);
  b3FilterJointDef jd=b3DefaultFilterJointDef();jd.base.bodyIdA=ground;jd.base.bodyIdB=body;b3JointId joint=b3CreateFilterJoint(world,&jd);
  if(i==65535){if(body.generation!=0||shape.generation!=0||joint.generation!=0)return 3;}
  else b3DestroyBody(body);
 }
 b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);for(int i=0;i<12;i++)b3World_Step(world,1.f/60,4);b3World_StopRecording(world);
 int size=b3Recording_GetSize(rec);const uint8_t*data=b3Recording_GetData(rec);
 if(!b3ValidateReplay(data,size,1)){fprintf(stderr,"native generation-wrap replay failed\n");return 2;}
 w32(scene);w32(size);fwrite(data,1,size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);return 0;
}
static int manySleepingSetsScene(int scene){
 b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.isAwake=false;
 for(int i=0;i<1100;i++){bd.position=(b3Pos){(float)i,10,0};b3CreateBody(world,&bd);}
 b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);for(int i=0;i<12;i++)b3World_Step(world,1.f/60,4);b3World_StopRecording(world);
 int size=b3Recording_GetSize(rec);const uint8_t*data=b3Recording_GetData(rec);if(!b3ValidateReplay(data,size,1))return 2;
 w32(scene);w32(size);fwrite(data,1,size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);return 0;
}
static int reorderedSensorsScene(int scene){
 b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;wd.enableSleep=false;
 b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&bd);
 b3ShapeDef sd=b3DefaultShapeDef();sd.isSensor=true;sd.enableSensorEvents=true;b3Sphere sphere={{0,0,0},2};
 b3ShapeId sensors[3];for(int i=0;i<3;i++)sensors[i]=b3CreateSphereShape(ground,&sd,&sphere);
 b3DestroyShape(sensors[0],false);sensors[0]=b3CreateSphereShape(ground,&sd,&sphere);
 bd.type=b3_dynamicBody;bd.position=(b3Pos){10,0,0};b3BodyId visitor=b3CreateBody(world,&bd);sd.isSensor=false;sphere.radius=.5f;b3CreateSphereShape(visitor,&sd,&sphere);
 b3World_Step(world,0,1);b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);
 b3Body_SetTransform(visitor,(b3Pos){0,0,0},b3Quat_identity);
 for(int i=0;i<12;i++){
  b3World_Step(world,1.f/60,4);
  if(i==0){b3SensorEvents events=b3World_GetSensorEvents(world);if(events.beginCount!=3)return 5;
   for(int j=0;j<3;j++)if(events.beginEvents[j].sensorShapeId.index1!=3-j)return 6;}
 }
 b3World_StopRecording(world);int size=b3Recording_GetSize(rec);const uint8_t*data=b3Recording_GetData(rec);
 if(!b3ValidateReplay(data,size,1))return 2;
 w32(scene);w32(size);fwrite(data,1,size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);return 0;
}
static void snapshotLog(const char* message){fprintf(stderr,"%s\n",message);}
int main(int argc,char**argv){
 b3SetLogFcn(snapshotLog);
 if(argc==3&&strcmp(argv[1],"validate")==0){b3Recording*r=b3LoadRecordingFromFile(argv[2]);if(!r)return 3;bool ok=b3ValidateReplay(b3Recording_GetData(r),b3Recording_GetSize(r),1);b3DestroyRecording(r);return ok?0:4;}
 enum{COUNT=219};w32(COUNT);
 for(int scene=0;scene<COUNT;scene++){
  if(scene==218){if(reorderedSensorsScene(scene))return 2;continue;}
  if(scene==217){if(manySleepingSetsScene(scene))return 2;continue;}
  if(scene==216){if(wrappedGenerationScene(scene))return 2;continue;}
  if(scene>=120){if(meshSnapshotScene(scene))return 2;continue;}
  if(scene>=84){if(complexScene(scene))return 2;continue;}
  int groundKind=scene%7,otherKind=scene/7%3,variant=scene/21;
  b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){0,-2,0};wd.enableContinuous=false;wd.enableSleep=false;
  b3WorldId world=b3CreateWorld(&wd);b3Recording*rec=b3CreateRecording(64);
  b3BodyDef bd=b3DefaultBodyDef();b3BodyId removed=b3CreateBody(world,&bd),ground=b3CreateBody(world,&bd);
  b3ShapeDef sd=b3DefaultShapeDef();sd.enableSensorEvents=true;
  b3Sphere sphere={{0,0,0},.7f};b3Capsule capsule={{-.5f,0,0},{.5f,0,0},.5f};b3BoxHull hull=b3MakeBoxHull(1,.5f,1);
  b3ShapeId deadShape=b3CreateSphereShape(ground,&sd,&sphere);b3DestroyShape(deadShape,true);
  b3MeshData*mesh=NULL;b3HeightFieldData*height=NULL;b3CompoundData*compound=NULL;
  sd.isSensor=variant==2&&groundKind<5;
  if(groundKind==0)b3CreateSphereShape(ground,&sd,&sphere);
  else if(groundKind==1)b3CreateCapsuleShape(ground,&sd,&capsule);
  else if(groundKind==2)b3CreateHullShape(ground,&sd,&hull.base);
  else if(groundKind==3){mesh=b3CreateBoxMesh((b3Vec3){0,-.5f,0},(b3Vec3){3,.5f,3},true);b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one);}
  else if(groundKind==4){height=b3CreateWave(7,8,(b3Vec3){.5f,.25f,.5f},.25f,.5f,0);b3CreateHeightFieldShape(ground,&sd,height);}
  else if(groundKind==5){
   b3SurfaceMaterial mat=b3DefaultSurfaceMaterial();
   b3CompoundSphereDef sp[2]={{{{-.5f,0,0},.75f},mat},{{{.5f,0,0},.75f},mat}};
   b3CompoundCapsuleDef cp={.capsule={{-.5f,0,0},{.5f,0,0},.5f},.material=mat};
   b3CompoundHullDef hp={.hull=&hull.base,.transform={{.125f,0,-.25f},b3MakeQuatFromAxisAngle(b3Vec3_axisY,.125f)},.material=mat};
   b3CompoundDef cd={.spheres=sp,.sphereCount=variant==0?2:variant==3?1:0,
    .capsules=&cp,.capsuleCount=variant==1||variant==3?1:0,.hulls=&hp,.hullCount=variant>=2?1:0};
   compound=b3CreateCompound(&cd);b3CreateBakedCompoundShape(ground,&sd,compound);
  }
  else{mesh=b3CreateBoxMesh((b3Vec3){0,-.5f,0},(b3Vec3){3,.5f,3},true);b3SurfaceMaterial mat=b3DefaultSurfaceMaterial();b3CompoundMeshDef md={.meshData=mesh,.transform={{0,0,0},b3Quat_identity},.scale=b3Vec3_one,.materials=&mat,.materialCount=1};b3CompoundDef cd={.meshes=&md,.meshCount=1};compound=b3CreateCompound(&cd);b3CreateBakedCompoundShape(ground,&sd,compound);}
  sd.isSensor=false;bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){.125f,.55f,.25f};bd.linearVelocity=(b3Vec3){.1f,-.1f,.05f};b3BodyId body=b3CreateBody(world,&bd);
  if(otherKind==0)b3CreateSphereShape(body,&sd,&sphere);else if(otherKind==1)b3CreateCapsuleShape(body,&sd,&capsule);else b3CreateHullShape(body,&sd,&hull.base);
  b3FilterJointDef jd=b3DefaultFilterJointDef();jd.base.bodyIdA=removed;jd.base.bodyIdB=ground;b3JointId joint=b3CreateFilterJoint(world,&jd);b3DestroyJoint(joint,false);
  for(int i=0;i<4;i++)b3World_Step(world,1.f/60,4);
  b3DestroyBody(removed);
  if(variant==1){bd.position=(b3Pos){20,20,20};b3BodyId reuse=b3CreateBody(world,&bd);b3CreateSphereShape(reuse,&sd,&sphere);b3World_Step(world,1.f/60,4);b3DestroyBody(reuse);}
  if(variant==3){b3Body_SetTransform(body,(b3Pos){20,20,20},b3Quat_identity);b3World_Step(world,1.f/60,4);}
  if (scene == 42) {
   // A native snapshot copies b3Visitor verbatim, including unspecified tail padding.
   b3Sensor* sensor = b3GetWorldFromId(world)->sensors.data;
   if (sensor->overlaps2.count != 1) return 7;
   b3Visitor* visitor = sensor->overlaps2.data;
   size_t end = offsetof(b3Visitor, generation) + sizeof(visitor->generation);
   memset((unsigned char*)visitor + end, 0xa5, sizeof(*visitor) - end);
  }
  b3World_StartRecording(world,rec);
  for(int i=0;i<12;i++){if(i==3)b3Body_ApplyLinearImpulseToCenter(body,(b3Vec3){.1f,.2f,-.1f},true);b3World_Step(world,1.f/60,4);}
  b3World_StopRecording(world);
  int size=b3Recording_GetSize(rec);const unsigned char*data=b3Recording_GetData(rec);
  if(!b3ValidateReplay(data,size,1)){fprintf(stderr,"native fixture replay failed scene=%d\n",scene);return 2;}
  w32(scene);w32(size);fwrite(data,1,size,stdout);
  b3DestroyRecording(rec);b3DestroyWorld(world);if(compound)b3DestroyCompound(compound);if(height)b3DestroyHeightField(height);if(mesh)b3DestroyMesh(mesh);
 }
 return ferror(stdout)?1:0;
}
