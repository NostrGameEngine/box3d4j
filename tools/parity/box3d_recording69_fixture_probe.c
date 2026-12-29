// Build against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "recording.h"
#include "joint.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static bool keepPlanes(b3ShapeId shape,const b3PlaneResult* planes,int count,void* ctx){(void)shape;(void)planes;int* hits=ctx;*hits+=count;return true;}
int main(void){
 w32(65);
 for(int scene=0;scene<65;scene++){
  int variant=(scene<16||scene==64)?-1:(scene-16)/4;int kind=scene==64?1:scene<16?scene:(int[]){4,6,7,8}[(scene-16)%4];int substeps=variant>=0&&variant%2?1:4;
  b3WorldDef wd=b3DefaultWorldDef();wd.enableSleep=false;wd.enableContinuous=false;wd.gravity=(b3Vec3){0,-2,0};wd.isotropicInertiaTolerance=0;
  b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();bd.name="recording-ground";b3BodyId ground=b3CreateBody(world,&bd);
  b3ShapeDef sd=b3DefaultShapeDef();b3Sphere s={{0,-2,0},1};b3CreateSphereShape(ground,&sd,&s);
  bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){0,1,0};bd.safetyFactor=.125f;bd.name="recording-dynamic";b3BodyId a=b3CreateBody(world,&bd);s=(b3Sphere){{.125f,0,0},.5f};b3CreateSphereShape(a,&sd,&s);
  bd.position=(b3Pos){1,2,0};b3BodyId b=b3CreateBody(world,&bd);s=(b3Sphere){{-.125f,0,0},.25f};b3CreateSphereShape(b,&sd,&s);
  if(variant>=0){
   b3MassData ma={0};ma.mass=2;ma.center=(b3Vec3){.1f,-.2f,.3f};ma.inertia=(b3Matrix3){{1,.1f,0},{.1f,2,.2f},{0,.2f,3}};b3Body_SetMassData(a,ma);
   ma.mass=3;ma.center=(b3Vec3){-.25f,.1f,-.125f};ma.inertia=(b3Matrix3){{2,-.2f,.1f},{-.2f,3,.2f},{.1f,.2f,4}};b3Body_SetMassData(b,ma);
   b3Body_SetAngularVelocity(a,(b3Vec3){.3f,-.4f,.5f});b3Body_SetAngularVelocity(b,(b3Vec3){-.2f,.3f,-.6f});
   if(variant>=8)b3Body_SetType(variant%2?a:b,variant>=10?b3_kinematicBody:b3_staticBody);
   if(variant%3==2)b3World_EnableWarmStarting(world,false);
  }
  if(kind>=2&&kind<=10){
   b3JointDef base=b3DefaultDistanceJointDef().base;base.bodyIdA=a;base.bodyIdB=b;base.localFrameA.p=(b3Vec3){.125f,.25f,0};base.localFrameB.p=(b3Vec3){-.25f,.125f,0};
   if(kind==2){b3DistanceJointDef d=b3DefaultDistanceJointDef();d.base=base;d.enableSpring=true;d.hertz=4;d.dampingRatio=.2f;b3CreateDistanceJoint(world,&d);}
   if(kind==3){b3FilterJointDef d=b3DefaultFilterJointDef();d.base=base;b3CreateFilterJoint(world,&d);}
   if(kind==4){b3MotorJointDef d=b3DefaultMotorJointDef();d.base=base;d.linearVelocity=(b3Vec3){.5f,0,0};d.maxVelocityForce=3;if(variant>=0){d.linearHertz=variant%2?0:5;d.angularHertz=3;d.maxSpringForce=2;d.maxSpringTorque=1;d.angularVelocity=(b3Vec3){.2f,-.1f,.3f};d.maxVelocityTorque=1;}b3CreateMotorJoint(world,&d);}
   if(kind==5){b3ParallelJointDef d=b3DefaultParallelJointDef();d.base=base;d.hertz=4;d.dampingRatio=.2f;b3CreateParallelJoint(world,&d);}
   if(kind==6){b3WeldJointDef d=b3DefaultWeldJointDef();d.base=base;d.linearHertz=4;d.angularHertz=3;b3CreateWeldJoint(world,&d);}
   if(kind==7){b3SphericalJointDef d=b3DefaultSphericalJointDef();d.base=base;d.enableSpring=true;d.hertz=4;if(variant>=0){d.enableSpring=(variant&1)!=0;d.enableMotor=(variant&2)!=0;d.enableTwistLimit=(variant&4)!=0;d.enableConeLimit=variant>=8;d.lowerTwistAngle=-.125f;d.upperTwistAngle=.175f;d.coneAngle=.15f;d.maxMotorTorque=.75f;d.motorVelocity=(b3Vec3){.2f,-.3f,.1f};}b3CreateSphericalJoint(world,&d);}
   if(kind==8){b3RevoluteJointDef d=b3DefaultRevoluteJointDef();d.base=base;d.enableSpring=true;d.hertz=4;if(variant>=0){d.enableSpring=(variant&1)!=0;d.enableMotor=(variant&2)!=0;d.enableLimit=(variant&4)!=0;d.lowerAngle=-.1f;d.upperAngle=.2f;d.motorSpeed=.5f;d.maxMotorTorque=.75f;}b3CreateRevoluteJoint(world,&d);}
   if(kind==9){b3PrismaticJointDef d=b3DefaultPrismaticJointDef();d.base=base;d.enableSpring=true;d.hertz=4;b3CreatePrismaticJoint(world,&d);}
   if(kind==10){b3WheelJointDef d=b3DefaultWheelJointDef();d.base=base;d.enableSuspensionSpring=true;d.suspensionHertz=4;b3CreateWheelJoint(world,&d);}
  }
  if(kind==11){b3MassData md={0};md.mass=3;md.center=(b3Vec3){.3f,-.2f,.1f};md.inertia=(b3Matrix3){{1,.1f,0},{.1f,2,.2f},{0,.2f,3}};b3Body_SetMassData(a,md);}
  if(kind==12)b3World_SetIsotropicInertiaTolerance(world,1);
  if(kind==13){b3World_EnableSleeping(world,true);b3Body_SetAwake(b,false);}
  if(kind==14)b3Body_Disable(b);
  if(kind==15){b3Body_ApplyForceToCenter(a,(b3Vec3){1,2,3},true);b3Body_ApplyTorque(a,(b3Vec3){2,1,-1},true);}
  if(kind>=1&&kind<=10)b3World_Step(world,1.f/60,substeps);
  b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);
  if(scene==64){
   bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){4,1,0};bd.name="created-in-journal";bd.safetyFactor=2.5f;bd.allowFastRotation=true;bd.linearVelocity=(b3Vec3){.1f,.2f,.3f};
   b3BodyId late=b3CreateBody(world,&bd);b3Capsule cap={{-.25f,0,0},{.25f,0,0},.4f};b3CreateCapsuleShape(late,&sd,&cap);
   b3Body_AllowFastRotation(late,false);b3Body_SetSafetyFactor(late,.375f);
   b3World_SetRestitutionIterations(world,4);b3World_EnableRestitutionPropagation(world,true);b3World_SetIsotropicInertiaTolerance(world,.125f);
  }
  for(int frame=0;frame<24;frame++){
   if(scene==64){b3Capsule mover={{.5f,1,0},{.5f,1,0},.625f};int hits=0;b3World_CollideMover(world,b3Pos_zero,&mover,b3DefaultQueryFilter(),keepPlanes,&hits);if(frame==0&&hits==0){fprintf(stderr,"expected mover callback\n");return 4;}}
   b3World_Step(world,1.f/60,substeps);
  }
  b3World_StopRecording(world);int size=b3Recording_GetSize(rec);const uint8_t*data=b3Recording_GetData(rec);
  if(!b3ValidateReplay(data,size,1)){fprintf(stderr,"native replay failed scene %d\n",scene);return 2;}
  w32(scene);w32((uint32_t)size);fwrite(data,1,(size_t)size,stdout);b3DestroyRecording(rec);b3DestroyWorld(world);
 }
 return ferror(stdout)?1:0;
}
