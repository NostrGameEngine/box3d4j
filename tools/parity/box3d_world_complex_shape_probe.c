// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t B(float v){uint32_t x;memcpy(&x,&v,4);return x;}
static void A(const char*name,b3AABB a){printf("%s %08x %08x %08x %08x %08x %08x\n",name,B(a.lowerBound.x),B(a.lowerBound.y),B(a.lowerBound.z),B(a.upperBound.x),B(a.upperBound.y),B(a.upperBound.z));}
static void R(const char*name,b3RayResult r){printf("%s %d %d %08x %08x %08x %08x %08x %08x %08x %llu %d %d\n",name,r.hit,r.shapeId.index1,B(r.fraction),B(r.point.x),B(r.point.y),B(r.point.z),B(r.normal.x),B(r.normal.y),B(r.normal.z),(unsigned long long)r.userMaterialId,r.triangleIndex,r.childIndex);}

int main(void){
    b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){0,0,0};b3WorldId world=b3CreateWorld(&wd);
    b3SurfaceMaterial materials[2]={b3DefaultSurfaceMaterial(),b3DefaultSurfaceMaterial()};materials[0].userMaterialId=101;materials[1].userMaterialId=202;
    b3ShapeDef sd=b3DefaultShapeDef();sd.materials=materials;sd.materialCount=2;
    b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){-10,0,0};b3BodyId body=b3CreateBody(world,&bd);
    b3MeshData* mesh=b3CreateGridMesh(2,2,2.0f,2,true);b3ShapeId meshShape=b3CreateMeshShape(body,&sd,mesh,(b3Vec3){1.5f,1,0.5f});

    bd.position=(b3Pos){0,0,0};body=b3CreateBody(world,&bd);sd=b3DefaultShapeDef();sd.baseMaterial.userMaterialId=303;
    b3HeightFieldData* height=b3CreateGrid(3,3,(b3Vec3){2,1,2},false);b3ShapeId heightShape=b3CreateHeightFieldShape(body,&sd,height);

    b3SurfaceMaterial cm=b3DefaultSurfaceMaterial();cm.userMaterialId=404;b3CompoundSphereDef sphere={{{0,0,0},1},cm};b3CompoundDef cd={0};cd.spheres=&sphere;cd.sphereCount=1;b3CompoundData* compound=b3CreateCompound(&cd);
    bd.position=(b3Pos){10,0,0};body=b3CreateBody(world,&bd);sd=b3DefaultShapeDef();b3ShapeId compoundShape=b3CreateBakedCompoundShape(body,&sd,compound);

    printf("ids %d %d %d types %d %d %d mats %d %llu %llu mesh %d %08x %08x %08x height %d\n",meshShape.index1,heightShape.index1,compoundShape.index1,b3Shape_GetType(meshShape),b3Shape_GetType(heightShape),b3Shape_GetType(compoundShape),b3Shape_GetMeshMaterialCount(meshShape),(unsigned long long)b3Shape_GetMeshSurfaceMaterial(meshShape,0).userMaterialId,(unsigned long long)b3Shape_GetMeshSurfaceMaterial(meshShape,1).userMaterialId,b3Shape_GetMesh(meshShape).data==mesh,B(b3Shape_GetMesh(meshShape).scale.x),B(b3Shape_GetMesh(meshShape).scale.y),B(b3Shape_GetMesh(meshShape).scale.z),b3Shape_GetHeightField(heightShape)==height);
    A("mesh-aabb",b3Shape_GetAABB(meshShape));A("height-aabb",b3Shape_GetAABB(heightShape));A("compound-aabb",b3Shape_GetAABB(compoundShape));
    b3QueryFilter q=b3DefaultQueryFilter();R("mesh-ray",b3World_CastRayClosest(world,(b3Pos){-10,5,0},(b3Vec3){0,-10,0},q));R("height-ray",b3World_CastRayClosest(world,(b3Pos){0,5,0},(b3Vec3){0,-10,0},q));R("compound-ray",b3World_CastRayClosest(world,(b3Pos){5,0,0},(b3Vec3){10,0,0},q));
    b3DestroyWorld(world);b3DestroyMesh(mesh);b3DestroyHeightField(height);b3DestroyCompound(compound);return 0;
}
