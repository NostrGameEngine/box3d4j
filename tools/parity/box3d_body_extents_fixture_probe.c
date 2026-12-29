// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void blob(const void* data,int size){w32((uint32_t)size);fwrite(data,1,(size_t)size,stdout);}
static void extents(b3BodyId id){wf(b3Body_GetMinExtent(id));wv(b3Body_GetMaxExtent(id));wv(b3Body_GetMaxExtentOrigin(id));}
int main(void){
 w32(108);
 for(int sample=0;sample<108;sample++){
  b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);
  b3BodyDef bd=b3DefaultBodyDef();bd.type=sample%3;bool lock=sample%7==0;
  bd.motionLocks.angularX=bd.motionLocks.angularY=bd.motionLocks.angularZ=lock;
  b3BodyId body=b3CreateBody(world,&bd);int kind=(sample/3)%6,count=kind==0?0:1+(sample/18)%3;
  w32((uint32_t)sample);w32((uint32_t)bd.type);w32(lock?1:0);w32((uint32_t)count);
  b3MeshData* meshes[3]={0};b3CompoundData* compounds[3]={0};
  for(int j=0;j<count;j++){
   b3ShapeDef sd=b3DefaultShapeDef();sd.density=(sample+j)%5==0?0.f:1.f+.125f*(float)j;
   b3Vec3 center={-1.f-.125f*(float)sample,.25f*(float)j,-.5f*(float)(j+1)};
   w32((uint32_t)kind);wf(sd.density);
   if(kind==1){b3Sphere s={center,.25f+.125f*(float)j};wv(s.center);wf(s.radius);b3CreateSphereShape(body,&sd,&s);}
   else if(kind==2){b3Capsule c={center,b3Add(center,(b3Vec3){.25f,1.f,-.5f}),.375f};wv(c.center1);wv(c.center2);wf(c.radius);b3CreateCapsuleShape(body,&sd,&c);}
   else if(kind==3){b3Vec3 half={.25f,.5f,.75f};wv(half);wv(center);b3BoxHull box=b3MakeOffsetBoxHull(half.x,half.y,half.z,center);b3CreateHullShape(body,&sd,&box.base);}
   else if(kind==4){b3MeshData* mesh=b3CreateBoxMesh(center,(b3Vec3){.25f,.5f,.75f},true);b3Vec3 scale={-1.f,2.f,.5f};wv(scale);blob(mesh,mesh->byteCount);b3CreateMeshShape(body,&sd,mesh,scale);meshes[j]=mesh;}
   else{b3CompoundSphereDef spheres[2]={{{center,.25f},b3DefaultSurfaceMaterial()},{{b3Add(center,(b3Vec3){1.f,-2.f,3.f}),.5f},b3DefaultSurfaceMaterial()}};b3CompoundDef cd={.spheres=spheres,.sphereCount=2};b3CompoundData* compound=b3CreateCompound(&cd);blob(compound,compound->byteCount);b3CreateBakedCompoundShape(body,&sd,compound);compounds[j]=compound;}
  }
  extents(body);
  b3MassData mass={.mass=2.f,.center={.125f*(float)(sample%7-3),-.25f,.5f},.inertia={{1,0,0},{0,2,0},{0,0,3}}};wv(mass.center);
  b3Body_SetMassData(body,mass);extents(body);b3Body_ApplyMassFromShapes(body);extents(body);
  b3DestroyWorld(world);for(int j=0;j<count;j++){if(meshes[j])b3DestroyMesh(meshes[j]);if(compounds[j])b3DestroyCompound(compounds[j]);}
 }
 return ferror(stdout)?1:0;
}
