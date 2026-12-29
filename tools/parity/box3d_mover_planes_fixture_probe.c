// Generate against stable f36d061, excluding mover_02, with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "shape.h"
#include "compound.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wq(b3Quat q){wv(q.v);wf(q.s);}
static void cap(b3Capsule c){wv(c.center1);wv(c.center2);wf(c.radius);}
static void blob(const void*p,int size){w32(size);fwrite(p,1,(size_t)size,stdout);}
static void planes(const b3PlaneResult*p,int n){w32(n);for(int i=0;i<n;i++){wv(p[i].plane.normal);wf(p[i].plane.offset);wv(p[i].point);w32(p[i].triangleIndex);w32(p[i].childIndex);w32(p[i].materialIndex);}}
typedef struct {int calls;int shape;int count;b3PlaneResult p[64];} Capture;
static bool capture(b3ShapeId id,const b3PlaneResult*p,int n,void*ctx){Capture*c=ctx;c->calls++;c->shape=id.index1;c->count=n;memcpy(c->p,p,(size_t)n*sizeof(*p));return true;}
static uint32_t state=42;
static float randomFloat(float a,float b){state=state*1664525u+1013904223u;float t=(float)(state&65535u)/65535.f;return (1.f-t)*a+t*b;}
int main(void){
 b3SurfaceMaterial materials[3];for(int i=0;i<3;i++){materials[i]=b3DefaultSurfaceMaterial();materials[i].userMaterialId=101u+(uint64_t)i*101u;}
 b3Vec3 vertices[]={{-2,0,-2},{2,0,-2},{-2,0,2},{2,0,2}};int indices[]={0,2,1,1,2,3};uint8_t mi[]={1,2};
 b3MeshDef md={.vertices=vertices,.vertexCount=4,.indices=indices,.triangleCount=2,.materialIndices=mi};b3MeshData*mesh=b3CreateMesh(&md,NULL,0);
 b3BoxHull hull=b3MakeTransformedBoxHull(1,.5f,.75f,(b3Transform){{.25f,0,-.5f},b3MakeQuatFromAxisAngle(b3Vec3_axisY,.125f)});
 float heights[]={0,.125f,-.25f,.25f,0,-.125f,-.25f,.125f,0};uint8_t hm[]={1,2,255,1};
 b3HeightFieldDef hd={.heights=heights,.materialIndices=hm,.countX=3,.countZ=3,.scale={2,1,2},.globalMinimumHeight=-.5f,.globalMaximumHeight=.5f};
 b3HeightFieldData*hf[2];hf[0]=b3CreateHeightField(&hd);hd.clockwiseWinding=true;hf[1]=b3CreateHeightField(&hd);
 b3CompoundCapsuleDef cdCaps[260];for(int i=0;i<260;i++){cdCaps[i]=(b3CompoundCapsuleDef){0};cdCaps[i].capsule=(b3Capsule){{100.f+i,0,10},{100.f+i,.5f,10},.25f};cdCaps[i].material=b3DefaultSurfaceMaterial();cdCaps[i].material.userMaterialId=1000u+(uint64_t)i;}
 b3CompoundHullDef ch={.hull=&hull.base,.transform={{-.5f,.125f,.25f},b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.25f)},.material=materials[0]};
 b3CompoundMeshDef cm={.meshData=mesh,.transform={{.125f,0,-.25f},b3MakeQuatFromAxisAngle(b3Vec3_axisX,.25f)},.scale={1,1,1},.materials=materials,.materialCount=3};
 b3CompoundSphereDef cs={.sphere={{.5f,.125f,.25f},.5f},.material=materials[1]};
 b3CompoundDef cd={.capsules=cdCaps,.capsuleCount=260,.hulls=&ch,.hullCount=1,.meshes=&cm,.meshCount=1,.spheres=&cs,.sphereCount=1};b3CompoundData*compound=b3CreateCompound(&cd);
 w32(5);blob(&hull,hull.base.byteCount);blob(mesh,mesh->byteCount);blob(hf[0],hf[0]->byteCount);blob(hf[1],hf[1]->byteCount);blob(compound,compound->byteCount);
 b3Sphere sphere={{.25f,.1f,-.5f},.75f};b3Capsule capsule={{-.75f,0,0},{.75f,0,0},.5f};w32(9);
 for(int kind=0;kind<9;kind++){
  b3Vec3 scale={kind==4?-1.f:1.f,kind==5?-1.f:1.f,1};b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;b3WorldId world=b3CreateWorld(&wd);
  b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){1.25f,-.5f,.75f};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.125f*(float)kind);b3BodyId body=b3CreateBody(world,&bd);
  b3Pos origin={8,-4,2};b3WorldTransform transform={bd.position,bd.rotation};b3Transform relative=b3ToRelativeTransform(transform,origin);
  b3ShapeDef sd=b3DefaultShapeDef();sd.materials=materials;sd.materialCount=kind%3+1;
  if(kind==0)b3CreateSphereShape(body,&sd,&sphere);else if(kind==1)b3CreateCapsuleShape(body,&sd,&capsule);else if(kind==2)b3CreateHullShape(body,&sd,&hull.base);
  else if(kind<=5)b3CreateMeshShape(body,&sd,mesh,scale);else if(kind<=7)b3CreateHeightFieldShape(body,&sd,hf[kind-6]);
  else{sd.materials=NULL;sd.materialCount=0;b3CreateBakedCompoundShape(body,&sd,compound);}
  w32(kind);wv(scale);wv((b3Vec3){bd.position.x,bd.position.y,bd.position.z});wq(bd.rotation);wv((b3Vec3){origin.x,origin.y,origin.z});w32(256);
  state=42u+(uint32_t)kind;
  for(int sample=0;sample<256;sample++){
   b3Capsule mover={{randomFloat(-3,3),randomFloat(-1,1),randomFloat(-3,3)},{0},0};mover.center2=b3Add(mover.center1,(b3Vec3){.125f,randomFloat(.25f,1.f),-.25f});mover.radius=sample%4==0?.25f:sample%4==1?.5f:sample%4==2?1.f:2.f;
   if(sample%32==0)mover.center2=mover.center1;
   if(sample==0){mover.center1=(b3Vec3){0,-.125f,0};mover.center2=mover.center1;mover.radius=.5f;}
   if(kind==6||kind==7){mover.center1=b3Add(mover.center1,(b3Vec3){2,0,2});mover.center2=b3Add(mover.center2,(b3Vec3){2,0,2});}
   int capacity=sample%4==0?1:sample%4==1?2:sample%4==2?4:64;w32(sample);w32(capacity);cap(mover);
   b3PlaneResult p[64];int n=0;
   if(kind==0)n=b3CollideMoverAndSphere(p,&sphere,&mover);else if(kind==1)n=b3CollideMoverAndCapsule(p,&capsule,&mover);else if(kind==2)n=b3CollideMoverAndHull(p,&hull.base,&mover);
   else if(kind<=5){b3Mesh m={mesh,scale};n=b3CollideMoverAndMesh(p,capacity,&m,&mover);}else if(kind<=7)n=b3CollideMoverAndHeightField(p,capacity,hf[kind-6],&mover);else n=b3CollideMoverAndCompound(p,capacity,compound,&mover);
   planes(p,n);
   b3Capsule query={b3TransformPoint(relative,mover.center1),b3TransformPoint(relative,mover.center2),mover.radius};cap(query);Capture c={0};b3QueryFilter filter=b3DefaultQueryFilter();b3World_CollideMover(world,origin,&query,filter,capture,&c);w32(c.calls);if(c.calls){w32(c.shape);planes(c.p,c.count);}
   b3BodyPlaneResult bp[64];int bodyCount=b3Body_CollideMover(body,bp,64,origin,&query,filter,transform);w32(bodyCount);for(int i=0;i<bodyCount;i++){w32(bp[i].shapeId.index1);planes(&bp[i].result,1);}
  }
  b3DestroyWorld(world);
 }
 b3DestroyCompound(compound);b3DestroyHeightField(hf[0]);b3DestroyHeightField(hf[1]);b3DestroyMesh(mesh);return ferror(stdout)?1:0;
}
