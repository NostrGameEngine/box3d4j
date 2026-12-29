// SPDX-License-Identifier: MIT

#include "box3d/collision.h"
#include "manifold.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static b3LocalManifold MakeManifold(b3LocalManifoldPoint points[8])
{
    b3LocalManifold manifold = {0};
    manifold.points = points;
    return manifold;
}

static void PrintManifold(const char* label, const b3LocalManifold* manifold)
{
    printf("%s %d %08x %08x %08x\n", label, manifold->pointCount,
           Bits(manifold->normal.x), Bits(manifold->normal.y), Bits(manifold->normal.z));
    for (int i = 0; i < manifold->pointCount; ++i)
    {
        const b3LocalManifoldPoint* p = manifold->points + i;
        printf("p %d %08x %08x %08x %08x %d %d %d %d %08x\n", i,
               Bits(p->point.x), Bits(p->point.y), Bits(p->point.z), Bits(p->separation),
               p->pair.owner1, p->pair.index1, p->pair.owner2, p->pair.index2, b3MakeFeatureId(p->pair));
    }
}

int main(void)
{
    b3LocalManifoldPoint points[8] = {0};
    b3LocalManifold manifold = MakeManifold(points);
    b3Sphere sphereA = {{0.0f, 0.0f, 0.0f}, 1.0f};
    b3Sphere sphereB = {{1.5f, 0.25f, 0.0f}, 0.75f};
    b3CollideSpheres(&manifold, 8, &sphereA, &sphereB, b3Transform_identity);
    PrintManifold("sphere", &manifold);

    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    sphereB.center = b3Vec3_zero;
    b3CollideSpheres(&manifold, 8, &sphereA, &sphereB, b3Transform_identity);
    PrintManifold("sphereCoincident", &manifold);

    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    sphereB.center = (b3Vec3){4.0f, 0.0f, 0.0f};
    b3CollideSpheres(&manifold, 8, &sphereA, &sphereB, b3Transform_identity);
    PrintManifold("sphereMiss", &manifold);

    b3Capsule capsuleA = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 0.5f};
    sphereB = (b3Sphere){{0.0f, 0.75f, 0.0f}, 0.5f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideCapsuleAndSphere(&manifold, 8, &capsuleA, &sphereB, b3Transform_identity);
    PrintManifold("capsuleSphere", &manifold);

    b3BoxHull box = b3MakeCubeHull(1.0f);
    sphereB = (b3Sphere){{1.4f, 0.2f, -0.1f}, 0.5f};
    b3SimplexCache cache = {0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndSphere(&manifold, 8, &box.base, &sphereB, b3Transform_identity, &cache);
    PrintManifold("hullSphereShallow", &manifold);
    printf("cache %08x %d %d %d\n", Bits(cache.metric), cache.count, cache.indexA[0], cache.indexB[0]);

    sphereB.center = (b3Vec3){0.8f, 0.2f, -0.1f};
    cache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndSphere(&manifold, 8, &box.base, &sphereB, b3Transform_identity, &cache);
    PrintManifold("hullSphereDeep", &manifold);

    sphereB.center = (b3Vec3){2.0f, 0.0f, 0.0f};
    cache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndSphere(&manifold, 8, &box.base, &sphereB, b3Transform_identity, &cache);
    PrintManifold("hullSphereMiss", &manifold);
    printf("missCache %08x %d\n", Bits(cache.metric), cache.count);

    b3Capsule capsuleB = {{-1.0f, 0.8f, 0.0f}, {1.0f, 0.8f, 0.0f}, 0.5f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideCapsules(&manifold, 8, &capsuleA, &capsuleB, b3Transform_identity);
    PrintManifold("capsulesParallel", &manifold);

    capsuleB.center1 = (b3Vec3){0.0f, 0.8f, -1.0f};
    capsuleB.center2 = (b3Vec3){0.0f, 0.8f, 1.0f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideCapsules(&manifold, 8, &capsuleA, &capsuleB, b3Transform_identity);
    PrintManifold("capsulesSkew", &manifold);

    capsuleB.center1.y = 3.0f;
    capsuleB.center2.y = 3.0f;
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideCapsules(&manifold, 8, &capsuleA, &capsuleB, b3Transform_identity);
    PrintManifold("capsulesMiss", &manifold);

    b3Capsule faceCapsule = {{1.4f, -0.5f, 0.0f}, {1.4f, 0.5f, 0.0f}, 0.5f};
    b3SimplexCache capsuleCache = {0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndCapsule(&manifold, 8, &box.base, &faceCapsule, b3Transform_identity, &capsuleCache);
    PrintManifold("hullCapsuleShallow", &manifold);
    printf("capsuleCache %08x %d %d %d\n", Bits(capsuleCache.metric), capsuleCache.count,
           capsuleCache.indexA[0], capsuleCache.indexB[0]);
    faceCapsule.center1.x = 0.8f;
    faceCapsule.center2.x = 0.8f;
    capsuleCache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndCapsule(&manifold, 8, &box.base, &faceCapsule, b3Transform_identity, &capsuleCache);
    PrintManifold("hullCapsuleDeep", &manifold);
    faceCapsule.center1.x = 3.0f;
    faceCapsule.center2.x = 3.0f;
    capsuleCache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHullAndCapsule(&manifold, 8, &box.base, &faceCapsule, b3Transform_identity, &capsuleCache);
    PrintManifold("hullCapsuleMiss", &manifold);

    b3BoxHull boxB = b3MakeBoxHull(0.75f, 0.8f, 0.6f);
    b3Transform faceTransform = {{1.5f, 0.0f, 0.0f}, b3Quat_identity};
    b3SATCache sat = {0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, faceTransform, &sat);
    PrintManifold("hullsFace", &manifold);
    printf("sat %08x %d %d %d %d\n", Bits(sat.separation), sat.type, sat.indexA, sat.indexB, sat.hit);
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, faceTransform, &sat);
    PrintManifold("hullsFaceCached", &manifold);
    printf("satCached %08x %d %d %d %d\n", Bits(sat.separation), sat.type, sat.indexA, sat.indexB, sat.hit);

    b3Transform edgeTransform = {{1.45f, 0.0f, 1.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.6f)};
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, edgeTransform, &sat);
    PrintManifold("hullsRotated", &manifold);
    printf("satRotated %08x %d %d %d %d\n", Bits(sat.separation), sat.type, sat.indexA, sat.indexB, sat.hit);

    b3Transform missTransform = {{4.0f, 0.0f, 0.0f}, b3Quat_identity};
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, missTransform, &sat);
    PrintManifold("hullsMiss", &manifold);
    printf("satMiss %08x %d %d %d %d\n", Bits(sat.separation), sat.type, sat.indexA, sat.indexB, sat.hit);

    sat = (b3SATCache){.type = b3_manualFaceAxisA};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, faceTransform, &sat);
    PrintManifold("hullsManualA", &manifold);
    sat = (b3SATCache){.type = b3_manualFaceAxisB};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, faceTransform, &sat);
    PrintManifold("hullsManualB", &manifold);
    sat = (b3SATCache){.type = b3_manualEdgePairAxis};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideHulls(&manifold, 8, &box.base, &boxB.base, edgeTransform, &sat);
    PrintManifold("hullsManualEdge", &manifold);

    b3Vec3 triangle[3] = {{-2.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 2.0f}, {2.0f, 0.0f, -2.0f}};
    b3Sphere triangleSphere = {{0.0f, 0.4f, 0.0f}, 0.5f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndSphere(&manifold, 8, triangle, &triangleSphere);
    PrintManifold("sphereTriangleFace", &manifold);
    printf("triMeta %d %08x\n", manifold.feature, Bits(manifold.squaredDistance));
    triangleSphere.center = (b3Vec3){2.1f, 0.2f, -1.9f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndSphere(&manifold, 8, triangle, &triangleSphere);
    PrintManifold("sphereTriangleEdge", &manifold);
    printf("triMeta %d %08x\n", manifold.feature, Bits(manifold.squaredDistance));
    triangleSphere.center = (b3Vec3){0.0f, -0.2f, 0.0f};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndSphere(&manifold, 8, triangle, &triangleSphere);
    PrintManifold("sphereTriangleBack", &manifold);

    b3Capsule triangleCapsule = {{-0.5f, 0.4f, 0.0f}, {0.5f, 0.4f, 0.0f}, 0.5f};
    b3SimplexCache triangleCache = {0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndCapsule(&manifold, 8, triangle, &triangleCapsule, &triangleCache);
    PrintManifold("capsuleTriangleFace", &manifold);
    printf("triCapsuleMeta %d %08x %d %d %d\n", manifold.feature, Bits(triangleCache.metric),
           triangleCache.count, triangleCache.indexA[0], triangleCache.indexB[0]);
    triangleCapsule.center1 = (b3Vec3){2.1f, 0.2f, -1.0f};
    triangleCapsule.center2 = (b3Vec3){2.1f, 0.2f, 1.0f};
    triangleCache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndCapsule(&manifold, 8, triangle, &triangleCapsule, &triangleCache);
    PrintManifold("capsuleTriangleEdge", &manifold);
    printf("triCapsuleMeta %d %08x %d %d %d\n", manifold.feature, Bits(triangleCache.metric),
           triangleCache.count, triangleCache.indexA[0], triangleCache.indexB[0]);
    triangleCapsule.center1 = (b3Vec3){-0.5f, 2.0f, 0.0f};
    triangleCapsule.center2 = (b3Vec3){0.5f, 2.0f, 0.0f};
    triangleCache = (b3SimplexCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndCapsule(&manifold, 8, triangle, &triangleCapsule, &triangleCache);
    PrintManifold("capsuleTriangleMiss", &manifold);

    b3Vec3 hv1 = {-3.0f, -0.8f, -3.0f};
    b3Vec3 hv2 = {0.0f, -0.8f, 3.0f};
    b3Vec3 hv3 = {3.0f, -0.8f, -3.0f};
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, hv1, hv2, hv3, 0, &box.base, &sat, true);
    PrintManifold("hullTriangleFace", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, hv1, hv2, hv3, 0, &box.base, &sat, true);
    PrintManifold("hullTriangleCached", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);

    b3Vec3 sv1 = {-3.0f, -1.02f, -3.0f};
    b3Vec3 sv2 = {0.0f, -1.02f, 3.0f};
    b3Vec3 sv3 = {3.0f, -1.02f, -3.0f};
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, sv1, sv2, sv3, 0, &box.base, &sat, true);
    PrintManifold("hullTriangleSpeculative", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, sv1, sv2, sv3, 0, &box.base, &sat, false);
    PrintManifold("hullTriangleSpeculativeDisabled", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);

    sat = (b3SATCache){.type = b3_manualFaceAxisA};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, &box.base, &sat, true);
    PrintManifold("hullTriangleManualA", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    sat = (b3SATCache){.type = b3_manualFaceAxisB};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, &box.base, &sat, true);
    PrintManifold("hullTriangleManualB", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    sat = (b3SATCache){.type = b3_manualEdgePairAxis};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, hv1, hv2, hv3, b3_allFlatEdges, &box.base, &sat, true);
    PrintManifold("hullTriangleManualEdge", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);

    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, (b3Vec3){-3.0f, -1.2f, -3.0f}, (b3Vec3){0.0f, -1.2f, 3.0f}, (b3Vec3){3.0f, -1.2f, -3.0f}, 0, &box.base, &sat, true);
    PrintManifold("hullTriangleMiss", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    sat = (b3SATCache){0};
    memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
    b3CollideTriangleAndHull(&manifold, 8, (b3Vec3){-3.0f, 0.8f, -3.0f}, (b3Vec3){0.0f, 0.8f, 3.0f}, (b3Vec3){3.0f, 0.8f, -3.0f}, 0, &box.base, &sat, true);
    PrintManifold("hullTriangleBack", &manifold);
    printf("hullTriMeta %d %08x %d %d %d %d\n", manifold.feature, Bits(sat.separation),
           sat.type, sat.indexA, sat.indexB, sat.hit);
    return 0;
}
