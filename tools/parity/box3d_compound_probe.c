// SPDX-License-Identifier: MIT

#include "box3d/collision.h"
#include "compound.h"
#include "core.h"
#include "tree_probe.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value) { uint32_t bits; memcpy(&bits,&value,4); return bits; }

static void Vec(const char* label, b3Vec3 v)
{
    printf("%s %08x %08x %08x\n", label, Bits(v.x), Bits(v.y), Bits(v.z));
}

static void PrintTree(const b3CompoundData* compound) { printf("tree %d %d\n", compound->nodeCount, compound->treeHeight); PrintPairedNodes(b3GetCompoundTreeView(compound).nodes, compound->nodeCount, NULL); }

static void PrintCast(const char* label,b3CastOutput o){printf("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d %d\n",label,o.hit,Bits(o.fraction),Bits(o.point.x),Bits(o.point.y),Bits(o.point.z),Bits(o.normal.x),Bits(o.normal.y),Bits(o.normal.z),o.iterations,o.triangleIndex,o.childIndex,o.materialIndex);}
typedef struct QueryContext{int count;}QueryContext;
static bool Query(const b3CompoundData* compound,int childIndex,void* raw){(void)compound;QueryContext* c=raw;printf("query %d %d\n",c->count++,childIndex);return true;}

static void PrintInteractions(const b3CompoundData* compound)
{
    b3RayCastInput horizontal={{-6,0,0},{12,0,0},1};PrintCast("horizontal",b3RayCastCompound(compound,&horizontal));
    b3RayCastInput vertical={{0.25f,3,0.25f},{0,-7,0},1};PrintCast("vertical",b3RayCastCompound(compound,&vertical));
    b3Vec3 p={-6,0,0};b3ShapeCastInput cast={{&p,1,0.2f},{12,0,0},1,false};PrintCast("shape",b3ShapeCastCompound(compound,&cast));
    b3Vec3 overlapPoint={3,0,0};b3ShapeProxy proxy={&overlapPoint,1,0.1f};
    printf("overlap %d ",b3OverlapCompound(compound,b3Transform_identity,&proxy));overlapPoint.y=5;printf("%d\n",b3OverlapCompound(compound,b3Transform_identity,&proxy));
    QueryContext query={0};b3QueryCompound(compound,(b3AABB){{-10,-10,-10},{10,10,10}},Query,&query);printf("query-count %d\n",query.count);
    b3PlaneResult planes[8];b3Capsule mover={{2.8f,0.8f,0},{3.2f,0.8f,0},0.4f};int count=b3CollideMoverAndCompound(planes,8,compound,&mover);printf("mover %d\n",count);
    for(int i=0;i<count;++i)printf("plane %d %08x %08x %08x %08x %08x %08x %08x\n",i,Bits(planes[i].plane.normal.x),Bits(planes[i].plane.normal.y),Bits(planes[i].plane.normal.z),Bits(planes[i].plane.offset),Bits(planes[i].point.x),Bits(planes[i].point.y),Bits(planes[i].point.z));
    b3Sweep sweep=b3MakeCompoundChildSweep((b3Transform){{1,2,3},b3Quat_identity},(b3Transform){{4,5,6},b3Quat_identity});Vec("sweep",sweep.c1);
}

static uint64_t HashBytes(const uint8_t* bytes,int count){uint64_t hash=1469598103934665603ull;for(int i=0;i<count;++i){hash^=bytes[i];hash*=1099511628211ull;}return hash;}

int main(void)
{
    printf("sizes %zu %zu %zu %zu %zu %zu %zu\n", sizeof(b3CompoundData), sizeof(b3SurfaceMaterial),
           sizeof(b3CompoundCapsule), sizeof(b3CompoundHull), sizeof(b3CompoundMesh), sizeof(b3CompoundSphere),
           sizeof(b3TreeNode));
    b3SurfaceMaterial m0=b3DefaultSurfaceMaterial(); m0.userMaterialId=101; m0.customColor=0x112233;
    b3SurfaceMaterial m1=b3DefaultSurfaceMaterial(); m1.friction=0.4f; m1.restitution=0.2f;
    m1.rollingResistance=0.1f; m1.tangentVelocity=(b3Vec3){1,2,3}; m1.userMaterialId=202; m1.customColor=0x445566;
    b3CompoundCapsuleDef capsules[2] = {
        {{{-3,0,0},{-2,0,0},0.4f},m0}, {{{-1,0,0},{0,0,0},0.5f},m1}
    };
    b3BoxHull boxHull=b3MakeBoxHull(0.5f,0.75f,1.0f);
    b3HullData* box=&boxHull.base;
    b3CompoundHullDef hulls[2] = {
        {box,{{1,0,0},b3Quat_identity},m0}, {box,{{2,1,0},b3Quat_identity},m1}
    };
    b3MeshData* grid=b3CreateGridMesh(2,2,1.0f,2,true);
    b3SurfaceMaterial meshMaterials[2]={m0,m1};
    b3CompoundMeshDef meshes[2] = {
        {grid,{{0,-1,0},b3Quat_identity},{1,1,1},meshMaterials,2},
        {grid,{{0,-2,1},b3Quat_identity},{-1,2,0.5f},meshMaterials,2}
    };
    b3CompoundSphereDef spheres[2] = {
        {{{3,0,0},0.6f},m1}, {{{4,1,0},0.7f},m0}
    };
    b3CompoundDef def={capsules,2,hulls,2,meshes,2,spheres,2};
    b3CompoundData* compound=b3CreateCompound(&def);
    printf("compound %016llx %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
           (unsigned long long)compound->version,compound->byteCount,compound->nodeOffset,
           compound->materialOffset,compound->materialCount,compound->capsuleOffset,compound->capsuleCount,
           compound->hullOffset,compound->hullCount,compound->sharedHullCount,compound->meshOffset,
           compound->meshCount,compound->sharedMeshCount,compound->sphereOffset,compound->sphereCount);
    PrintTree(compound);
    const b3SurfaceMaterial* materials=b3GetCompoundMaterials(compound);
    for(int i=0;i<compound->materialCount;++i) printf("material %d %08x %08x %08x %08x %08x %08x %016llx %08x\n",i,
        Bits(materials[i].friction),Bits(materials[i].restitution),Bits(materials[i].rollingResistance),
        Bits(materials[i].tangentVelocity.x),Bits(materials[i].tangentVelocity.y),Bits(materials[i].tangentVelocity.z),
        (unsigned long long)materials[i].userMaterialId,materials[i].customColor);
    for(int i=0;i<compound->capsuleCount;++i){b3CompoundCapsule x=b3GetCompoundCapsule(compound,i);printf("capsule %d %d %08x\n",i,x.materialIndex,Bits(x.capsule.radius));Vec("c1",x.capsule.center1);Vec("c2",x.capsule.center2);}
    for(int i=0;i<compound->hullCount;++i){b3CompoundHull x=b3GetCompoundHull(compound,i);printf("hull %d %d %016llx\n",i,x.materialIndex,(unsigned long long)x.hull->hash);Vec("hp",x.transform.p);}
    for(int i=0;i<compound->meshCount;++i){b3CompoundMesh x=b3GetCompoundMesh(compound,i);printf("mesh %d %016llx %d",i,(unsigned long long)x.meshData->hash,x.materialCount);for(int m=0;m<x.materialCount;++m)printf(" %d",x.materialIndices[m]);printf("\n");Vec("mp",x.transform.p);Vec("ms",x.scale);}
    for(int i=0;i<compound->sphereCount;++i){b3CompoundSphere x=b3GetCompoundSphere(compound,i);printf("sphere %d %d %08x\n",i,x.materialIndex,Bits(x.sphere.radius));Vec("sp",x.sphere.center);}
    int childCount=compound->capsuleCount+compound->hullCount+compound->meshCount+compound->sphereCount;
    for(int i=0;i<childCount;++i){b3ChildShape x=b3GetCompoundChild(compound,i);printf("child %d %d %d",i,x.type,x.materialCount);for(int m=0;m<x.materialCount;++m)printf(" %d",x.materialIndices[m]);printf("\n");}
    b3AABB bounds=b3ComputeCompoundAABB(compound,(b3Transform){{1,2,3},b3Quat_identity});
    printf("bounds %08x %08x %08x %08x %08x %08x\n",Bits(bounds.lowerBound.x),Bits(bounds.lowerBound.y),Bits(bounds.lowerBound.z),Bits(bounds.upperBound.x),Bits(bounds.upperBound.y),Bits(bounds.upperBound.z));
    PrintInteractions(compound);
    int byteCount=compound->byteCount;const uint8_t* bytes=(const uint8_t*)compound;printf("blob %d %016llx\n",byteCount,(unsigned long long)HashBytes(bytes,byteCount));
    b3CompoundData* copy=b3Alloc(byteCount);memcpy(copy,bytes,byteCount);const b3CompoundData* loaded=b3ValidateCompound((const uint8_t*)copy,byteCount);printf("loaded %d\n",loaded!=NULL);PrintTree(loaded);PrintInteractions(loaded);
    b3DestroyCompound(copy); b3DestroyCompound(compound); b3DestroyMesh(grid);
    return 0;
}
