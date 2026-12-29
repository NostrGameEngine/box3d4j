// SPDX-License-Identifier: MIT

#include "box3d/collision.h"
#include "shape.h"
#include "hull.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintVec(const char* label, b3Vec3 v)
{
    printf("%s %08x %08x %08x\n", label, Bits(v.x), Bits(v.y), Bits(v.z));
}

static void PrintCast(const char* label, b3CastOutput out)
{
    printf("%s %d %08x %08x %08x %08x %08x %08x %08x\n", label, out.hit,
           Bits(out.fraction), Bits(out.point.x), Bits(out.point.y), Bits(out.point.z),
           Bits(out.normal.x), Bits(out.normal.y), Bits(out.normal.z));
}

static void PrintHull(const char* label, const b3HullData* hull)
{
    printf("%sMeta %016llx %d %016llx %d %d %d %d %d %d %d %d\n", label,
           (unsigned long long)hull->version, hull->byteCount, (unsigned long long)hull->hash,
           hull->vertexCount, hull->edgeCount, hull->faceCount, hull->vertexOffset,
           hull->pointOffset, hull->edgeOffset, hull->faceOffset, hull->planeOffset);
    printf("%sProps %08x %08x %08x\n", label, Bits(hull->surfaceArea), Bits(hull->volume), Bits(hull->innerRadius));
    PrintVec("lower", hull->aabb.lowerBound);
    PrintVec("upper", hull->aabb.upperBound);
    PrintVec("center", hull->center);
    PrintVec("inertiaX", hull->centralInertia.cx);
    PrintVec("inertiaY", hull->centralInertia.cy);
    PrintVec("inertiaZ", hull->centralInertia.cz);

    const b3HullVertex* vertices = b3GetHullVertices(hull);
    const b3Vec3* points = b3GetHullPoints(hull);
    const b3HullHalfEdge* edges = b3GetHullEdges(hull);
    const b3HullFace* faces = b3GetHullFaces(hull);
    const b3Plane* planes = b3GetHullPlanes(hull);
    for (int i = 0; i < hull->vertexCount; ++i)
    {
        printf("v %d %d %08x %08x %08x\n", i, vertices[i].edge, Bits(points[i].x), Bits(points[i].y), Bits(points[i].z));
    }
    for (int i = 0; i < hull->edgeCount; ++i)
    {
        printf("e %d %d %d %d %d\n", i, edges[i].next, edges[i].twin, edges[i].origin, edges[i].face);
    }
    for (int i = 0; i < hull->faceCount; ++i)
    {
        printf("f %d %d %08x %08x %08x %08x\n", i, faces[i].edge,
               Bits(planes[i].normal.x), Bits(planes[i].normal.y), Bits(planes[i].normal.z), Bits(planes[i].offset));
    }
}

int main(void)
{
    b3BoxHull box = b3MakeBoxHull(1.0f, 2.0f, 3.0f);
    PrintHull("box", &box.base);
    printf("support %d %d %d\n", b3FindHullSupportVertex(&box.base, b3Vec3_one),
           b3FindHullSupportFace(&box.base, b3Vec3_axisX),
           b3FindHullSupportFace(&box.base, b3Neg(b3Vec3_axisY)));

    b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.37f);
    b3Transform transform = {{4.0f, -2.0f, 1.0f}, q};
    b3BoxHull transformed = b3MakeTransformedBoxHull(1.0f, 2.0f, 3.0f, transform);
    PrintHull("xf", &transformed.base);

    b3MassData mass = b3ComputeHullMass(&transformed.base, 2.5f);
    printf("mass %08x %08x %08x %08x\n", Bits(mass.mass), Bits(mass.center.x),
           Bits(mass.inertia.cx.x), Bits(mass.inertia.cz.z));
    b3RayCastInput ray = {{-10.0f, -2.0f, 1.0f}, {20.0f, 0.0f, 0.0f}, 1.0f};
    b3RayCastInput inside = {{4.0f, -2.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, 1.0f};
    PrintCast("ray", b3RayCastHull(&transformed.base, &ray));
    PrintCast("inside", b3RayCastHull(&transformed.base, &inside));

    b3Vec3 halfWidths = {1.0f, 2.0f, 3.0f};
    b3Transform scaleTransform = {{1.0f, 2.0f, 3.0f}, b3Quat_identity};
    b3ScaleBox(&halfWidths, &scaleTransform, (b3Vec3){-2.0f, 3.0f, 0.5f}, 0.02f);
    PrintVec("scaledH", halfWidths);
    PrintVec("scaledP", scaleTransform.p);
    printf("scaledQ %08x %08x %08x %08x\n", Bits(scaleTransform.q.v.x), Bits(scaleTransform.q.v.y),
           Bits(scaleTransform.q.v.z), Bits(scaleTransform.q.s));

    b3Vec3 cubePoints[8] = {
        {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, 1.0f}, {-1.0f, -1.0f, 1.0f}, {1.0f, -1.0f, 1.0f},
        {1.0f, 1.0f, -1.0f}, {-1.0f, 1.0f, -1.0f}, {-1.0f, -1.0f, -1.0f}, {1.0f, -1.0f, -1.0f}
    };
    b3HullData* genericCube = b3CreateHull(cubePoints, 8, 8);
    PrintHull("quickCube", genericCube);
    b3HullData* cubeClone = b3CloneHull(genericCube);
    printf("clone %d %016llx\n", b3CompareHullData(genericCube, cubeClone),
           (unsigned long long)b3HashHullData(cubeClone));
    b3HullData* reflected = b3CloneAndTransformHull(genericCube, transform, (b3Vec3){-2.0f, 0.5f, 1.5f});
    PrintHull("reflected", reflected);
    b3ShapeExtent extent = b3ComputeHullExtent(genericCube, (b3Vec3){0.25f, -0.5f, 0.75f});
    printf("extent %08x %08x %08x %08x\n", Bits(extent.minExtent), Bits(extent.maxExtent.x),
           Bits(extent.maxExtent.y), Bits(extent.maxExtent.z));
    printf("projected %08x %08x\n", Bits(b3ComputeHullProjectedArea(genericCube, b3Vec3_axisX)),
           Bits(b3ComputeHullProjectedArea(genericCube, (b3Vec3){1.0f, 2.0f, 3.0f})));
    b3Capsule mover = {{1.5f, 0.0f, 0.0f}, {1.5f, 0.5f, 0.0f}, 0.75f};
    b3PlaneResult planeResult = {0};
    int planeCount = b3CollideMoverAndHull(&planeResult, genericCube, &mover);
    printf("mover %d %08x %08x %08x %08x %08x %08x %08x\n", planeCount,
           Bits(planeResult.plane.normal.x), Bits(planeResult.plane.normal.y), Bits(planeResult.plane.normal.z),
           Bits(planeResult.plane.offset), Bits(planeResult.point.x), Bits(planeResult.point.y), Bits(planeResult.point.z));
    b3DestroyHull(cubeClone);
    b3DestroyHull(reflected);
    b3DestroyHull(genericCube);

    b3Vec3 tetraPoints[4] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f},
                             {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    b3HullData* tetra = b3CreateHull(tetraPoints, 4, 4);
    PrintHull("tetra", tetra);
    b3DestroyHull(tetra);

    b3HullData* cylinder = b3CreateCylinder(2.0f, 1.25f, -0.5f, 6);
    PrintHull("cylinder", cylinder);
    b3DestroyHull(cylinder);
    b3HullData* cone = b3CreateCone(2.0f, 1.25f, 0.5f, 6);
    PrintHull("cone", cone);
    b3DestroyHull(cone);
    b3HullData* rock = b3CreateRock(2.0f);
    PrintHull("rock", rock);
    b3DestroyHull(rock);
    return 0;
}
