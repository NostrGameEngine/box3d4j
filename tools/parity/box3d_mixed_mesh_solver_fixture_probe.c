// Generate against 804557e, scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "contact.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdio.h>
static uint32_t seed=0x123edfab;
static uint32_t rng(void){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static float randomFloat(float extent){return extent*(float)((int)(rng()%2049)-1024)/1024.0f;}
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wx(b3WorldTransform x)
{
    // Keep the entire input position. Rounding here changes the first contact on rotated terrain.
    fwrite(&x.p, sizeof(x.p), 1, stdout);
    wv(x.q.v);
    wf(x.q.s);
}
static void blob(const void* p,int count){w32((uint32_t)count);fwrite(p,1,(size_t)count,stdout);}
static void dump(b3WorldId id,int kind){
 b3World* w=b3GetWorldFromId(id);int count=0;for(int i=0;i<w->contacts.count;i++)if(w->contacts.data[i].contactId!=-1)count++;
 w32((uint32_t)count);
 for(int i=0;i<w->contacts.count;i++){
  b3Contact* c=w->contacts.data+i;if(c->contactId==-1)continue;
  w32((uint32_t)c->shapeIdA);w32((uint32_t)c->shapeIdB);w32((uint32_t)c->childIndex);
  wf(c->friction);wf(c->restitution);wf(c->rollingResistance);wv(c->tangentVelocity);
  if((c->flags&b3_simMeshContact)==0){w32(0);}else{
  b3MeshContact* mesh=&c->meshContact;w32((uint32_t)mesh->triangleCache.count);
  for(int j=0;j<mesh->triangleCache.count;j++){
   b3TriangleCache* t=mesh->triangleCache.data+j;w32((uint32_t)t->triangleIndex);
   if(kind==2){b3SATCache* s=&t->cache.satCache;wf(s->separation);w32((uint32_t)s->type);w32((uint32_t)s->indexA);w32((uint32_t)s->indexB);w32((uint32_t)s->hit);}
   else if(kind==1){b3SimplexCache* s=&t->cache.simplexCache;wf(s->metric);w32((uint32_t)s->count);for(int k=0;k<s->count;k++)w32(s->indexA[k]);for(int k=0;k<s->count;k++)w32(s->indexB[k]);}
  }
  }
  w32((uint32_t)c->manifoldCount);
  for(int j=0;j<c->manifoldCount;j++){
   b3Manifold* m=c->manifolds+j;wv(m->normal);wf(m->twistImpulse);wv(m->frictionImpulse);wv(m->rollingImpulse);w32((uint32_t)m->pointCount);
   for(int k=0;k<m->pointCount;k++){b3ManifoldPoint* p=m->points+k;wv(p->anchorA);wv(p->anchorB);wf(p->separation);wf(p->normalImpulse);wf(p->totalNormalImpulse);wf(p->normalVelocity);wf(p->baseSeparation);w32(p->featureId);w32((uint32_t)p->triangleIndex);w32(p->persisted?1:0);}
  }
 }
}
static void logMessage(const char* message){fprintf(stderr,"%s\n",message);}
int main(void){
 b3SetLogFcn(logMessage);w32(12);
 for(int sample=0;sample<12;sample++){
  int terrain=sample%3,kind=(sample/3)%3;bool dense=true;
  b3WorldDef wd=b3DefaultWorldDef();wd.enableSleep=false;wd.enableContinuous=false;wd.gravity=(b3Vec3){0,-10,0};
  b3WorldId world=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();
  bd.position=(b3Pos){randomFloat(2),randomFloat(1),randomFloat(2)};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisY,.125f*(sample%3));
  w32((uint32_t)sample);w32((uint32_t)terrain);wx((b3WorldTransform){bd.position,bd.rotation});
  b3BodyId ground=b3CreateBody(world,&bd);
  b3SurfaceMaterial materials[3];for(int i=0;i<3;i++){materials[i]=b3DefaultSurfaceMaterial();materials[i].friction=.125f*(i+1);materials[i].restitution=.25f*(i%3);materials[i].rollingResistance=.0625f*i;materials[i].tangentVelocity=(b3Vec3){.125f*i,0,-.25f*i};materials[i].userMaterialId=10+i;}
  b3ShapeDef sd=b3DefaultShapeDef();sd.materials=materials;sd.materialCount=3;sd.enableSpeculativeContact=(sample&2)==0;sd.filter.categoryBits=2;sd.filter.maskBits=4;
  b3MeshData* mesh=NULL;b3HeightFieldData* height=NULL;b3CompoundData* compound=NULL;
  b3Vec3 scale={sample&1?-1.0f:1.0f,1.0f,1.0f};
  if(terrain==1){height=sample&1?b3CreateGrid(dense?33:7,dense?33:8,(b3Vec3){.25f,1,.25f},false):b3CreateWave(dense?33:7,dense?33:8,(b3Vec3){.25f,.125f,.25f},.25f,.5f,0);blob(height,height->byteCount);b3CreateHeightFieldShape(ground,&sd,height);}
  else{
   mesh=sample&4?b3CreateGridMesh(dense?33:7,dense?33:8,.25f,3,true):b3CreateWaveMesh(dense?33:7,dense?33:8,.25f,.125f,.25f,.5f);
   if(terrain==0){blob(mesh,mesh->byteCount);wv(scale);b3CreateMeshShape(ground,&sd,mesh,scale);}
   else{b3CompoundMeshDef md={.meshData=mesh,.transform={{.125f,0,-.25f},b3Quat_identity},.scale=scale,.materials=materials,.materialCount=mesh->materialCount};b3CompoundDef cd={.meshes=&md,.meshCount=1};compound=b3CreateCompound(&cd);blob(compound,compound->byteCount);b3CreateBakedCompoundShape(ground,&sd,compound);}
  }
  b3ShapeDef floorDef=b3DefaultShapeDef();floorDef.baseMaterial=materials[0];floorDef.filter.categoryBits=1;floorDef.filter.maskBits=4;
  b3BoxHull floor=b3MakeOffsetBoxHull(4,.125f,4,(b3Vec3){0,-.125f,0});b3CreateHullShape(ground,&floorDef,&floor.base);
  w32((uint32_t)sd.enableSpeculativeContact);w32((uint32_t)kind);
  float radius=.375f;wf(radius);w32(16);b3BodyId bodies[16];
  for(int i=0;i<16;i++){
   bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.enableSleep=false;
   b3Vec3 local={1.5f*((float)(i%4)-1.5f),.375f+.0625f*(i%3),1.5f*((float)(i/4)-1.5f)};
   bd.position=b3TransformWorldPoint((b3WorldTransform){b3Body_GetPosition(ground),b3Body_GetRotation(ground)},local);
   bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.0625f*((sample+i)%7));
   bd.linearVelocity=(b3Vec3){.125f*(i%3),-1,.0625f*(i%5)};
   bd.angularVelocity=(b3Vec3){.125f*(i%5),.25f*(i%3),.0625f*(i%7)};
   wx((b3WorldTransform){bd.position,bd.rotation});wv(bd.linearVelocity);wv(bd.angularVelocity);
   bodies[i]=b3CreateBody(world,&bd);b3ShapeDef convex=b3DefaultShapeDef();convex.materials=materials+2;convex.materialCount=1;convex.enableSpeculativeContact=sd.enableSpeculativeContact;convex.filter.categoryBits=4;convex.filter.maskBits=i<3?1:2;
   if(kind==0){b3Sphere shape={{.0625f,0,-.125f},radius};b3CreateSphereShape(bodies[i],&convex,&shape);}
   else if(kind==1){b3Capsule shape={{-.25f,0,0},{.375f,.125f,.25f},radius};b3CreateCapsuleShape(bodies[i],&convex,&shape);}
   else{b3BoxHull shape=b3MakeOffsetBoxHull(radius,.25f,radius,(b3Vec3){.0625f,0,-.125f});b3CreateHullShape(bodies[i],&convex,&shape.base);}
  }
  int substeps=(sample&8)?1:4;w32((uint32_t)substeps);
  for(int frame=0;frame<16;frame++){
   b3World_Step(world,1.f/60.f,substeps);
   for(int i=0;i<16;i++){
    b3Pos p=b3Body_GetPosition(bodies[i]);wv((b3Vec3){p.x,p.y,p.z});b3Quat q=b3Body_GetRotation(bodies[i]);wv(q.v);wf(q.s);wv(b3Body_GetLinearVelocity(bodies[i]));wv(b3Body_GetAngularVelocity(bodies[i]));
    b3Matrix3 inertia=b3Body_GetWorldInverseRotationalInertia(bodies[i]);wv(inertia.cx);wv(inertia.cy);wv(inertia.cz);
   }
   dump(world,kind);
  }
  b3DestroyWorld(world);if(mesh)b3DestroyMesh(mesh);if(height)b3DestroyHeightField(height);if(compound)b3DestroyCompound(compound);
 }
 return ferror(stdout)?1:0;
}
