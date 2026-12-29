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

static b3LocalManifold MakeManifold(b3LocalManifoldPoint* points)
{
	b3LocalManifold manifold = {0};
	manifold.points = points;
	return manifold;
}

static void Print(const char* name, const b3LocalManifold* m,
	const b3SimplexCache* simplex, const b3SATCache* sat)
{
	b3SimplexCache zeroSimplex = {0};
	b3SATCache zeroSat = {0};
	if (simplex == NULL) simplex = &zeroSimplex;
	if (sat == NULL) sat = &zeroSat;
	printf("%s %d %08x %08x %08x %08x %08x %08x %d %08x %d %d %d %d %d %08x %d %d %d %d %d",
		name, m->pointCount, Bits(m->normal.x), Bits(m->normal.y), Bits(m->normal.z),
		Bits(m->triangleNormal.x), Bits(m->triangleNormal.y), Bits(m->triangleNormal.z),
		m->feature, Bits(m->squaredDistance), m->triangleIndex, m->i1, m->i2, m->i3,
		m->triangleFlags, Bits(sat->separation), sat->type, sat->indexA, sat->indexB,
		sat->hit, simplex->count);
	printf(" %08x", Bits(simplex->metric));
	for (int i = 0; i < 4; ++i) printf(" %d %d", simplex->indexA[i], simplex->indexB[i]);
	for (int i = 0; i < m->pointCount; ++i)
	{
		const b3LocalManifoldPoint* p = m->points + i;
		printf(" %08x %08x %08x %08x %d %d %d %d %08x %d",
			Bits(p->point.x), Bits(p->point.y), Bits(p->point.z), Bits(p->separation),
			p->pair.owner1, p->pair.index1, p->pair.owner2, p->pair.index2,
			b3MakeFeatureId(p->pair), p->triangleIndex);
	}
	printf("\n");
}

static b3WorldTransform WorldTransform(b3Pos p, b3Quat q)
{
	b3WorldTransform transform = {p, q};
	return transform;
}

int main(void)
{
	b3LocalManifoldPoint points[64] = {0};
	b3LocalManifold manifold = MakeManifold(points);
	b3WorldTransform transformA = WorldTransform((b3Pos){3.5f, 0.5f, 0.0f},
		b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI));
	b3WorldTransform transformB = WorldTransform((b3Pos){0.0f, 1.5f, 3.5f}, b3Quat_identity);
	b3Transform bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3Sphere sphere = {{0.5f, 0.0f, -0.25f}, 2.0f};
	b3CollideSpheres(&manifold, 64, &sphere, &sphere, bToA);
	Print("sphere-sphere", &manifold, NULL, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3Capsule capsule = {{-2.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, 1.0f};
	sphere = (b3Sphere){b3Vec3_zero, 2.0f};
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){-4.0f, 0.0f, 0.0f}, b3Quat_identity);
	bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3CollideCapsuleAndSphere(&manifold, 64, &capsule, &sphere, bToA);
	Print("capsule-sphere", &manifold, NULL, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3BoxHull hullSphereBox = b3MakeBoxHull(2.0f, 0.5f, 0.5f);
	sphere = (b3Sphere){b3Vec3_zero, 1.0f};
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){1.5f, 0.0f, 0.0f}, b3Quat_identity);
	bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3SimplexCache hullSphereCache = {0};
	b3CollideHullAndSphere(&manifold, 64, &hullSphereBox.base, &sphere, bToA, &hullSphereCache);
	Print("hull-sphere", &manifold, &hullSphereCache, NULL);
	b3CollideHullAndSphere(&manifold, 64, &hullSphereBox.base, &sphere, bToA, &hullSphereCache);
	Print("hull-sphere-cached", &manifold, &hullSphereCache, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3Vec3 triangleSphere[3] = {{0.0f, 0.0f, 0.0f}, {4.0f, 0.0f, 4.0f}, {4.0f, 0.0f, 0.0f}};
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){2.0f, 0.5f, 1.0f}, b3Quat_identity);
	b3Transform triangleToShape = b3InvMulWorldTransforms(transformB, transformA);
	b3Vec3 localTriangle[3] = {b3TransformPoint(triangleToShape, triangleSphere[0]),
		b3TransformPoint(triangleToShape, triangleSphere[1]),
		b3TransformPoint(triangleToShape, triangleSphere[2])};
	sphere = (b3Sphere){b3Vec3_zero, 0.25f};
	b3CollideTriangleAndSphere(&manifold, 8, localTriangle, &sphere);
	Print("triangle-sphere", &manifold, NULL, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	capsule = (b3Capsule){{-2.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, 1.0f};
	transformA = WorldTransform((b3Pos){1.0f, 1.0f, 0.0f}, b3Quat_identity);
	transformB = WorldTransform((b3Pos){-4.0f, 1.0f, 0.0f}, b3Quat_identity);
	bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3CollideCapsules(&manifold, 64, &capsule, &capsule, bToA);
	Print("capsule-capsule", &manifold, NULL, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	capsule = (b3Capsule){{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 0.5f};
	b3BoxHull capsuleHullBox = b3MakeBoxHull(1.0f, 0.5f, 0.5f);
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){1.58523774f, 0.729615569f, 0.451690674f},
		(b3Quat){{-0.00256555085f, -0.0201825816f, 0.126076236f}, 0.991811991f});
	bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3SimplexCache capsuleHullCache = {0};
	b3CollideHullAndCapsule(&manifold, 64, &capsuleHullBox.base, &capsule, bToA, &capsuleHullCache);
	Print("capsule-hull", &manifold, &capsuleHullCache, NULL);
	b3CollideHullAndCapsule(&manifold, 64, &capsuleHullBox.base, &capsule, bToA, &capsuleHullCache);
	Print("capsule-hull-cached", &manifold, &capsuleHullCache, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3Vec3 triangleCapsule[3] = {{-4.0f, 0.0f, -4.0f}, {-4.0f, 0.0f, 0.0f}, b3Vec3_zero};
	capsule = (b3Capsule){{0.0f, -0.2f, 0.0f}, {0.0f, 0.2f, 0.0f}, 0.05f};
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){-0.5f, 0.123778239f, -0.5f},
		(b3Quat){{-0.157559350f, 0.294042289f, 0.821513653f}, -0.462417006f});
	triangleToShape = b3InvMulWorldTransforms(transformB, transformA);
	for (int i = 0; i < 3; ++i) localTriangle[i] = b3TransformPoint(triangleToShape, triangleCapsule[i]);
	b3SimplexCache triangleCapsuleCache = {0};
	b3CollideTriangleAndCapsule(&manifold, 8, localTriangle, &capsule, &triangleCapsuleCache);
	Print("triangle-capsule", &manifold, &triangleCapsuleCache, NULL);
	b3CollideTriangleAndCapsule(&manifold, 8, localTriangle, &capsule, &triangleCapsuleCache);
	Print("triangle-capsule-cached", &manifold, &triangleCapsuleCache, NULL);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3Transform embedded = {{1.0f, 0.5f, 0.0f}, b3Quat_identity};
	b3BoxHull hullA = b3MakeTransformedBoxHull(0.5f, 1.0f, 1.0f, embedded);
	b3BoxHull hullB = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	transformA = b3WorldTransform_identity;
	transformB = b3WorldTransform_identity;
	bToA = b3InvMulWorldTransforms(transformA, transformB);
	b3SATCache hullHullCache = {0};
	b3CollideHulls(&manifold, 64, &hullA.base, &hullB.base, bToA, &hullHullCache);
	Print("hull-hull", &manifold, NULL, &hullHullCache);
	b3CollideHulls(&manifold, 64, &hullA.base, &hullB.base, bToA, &hullHullCache);
	Print("hull-hull-cached", &manifold, NULL, &hullHullCache);
	hullHullCache.type = b3_manualFaceAxisA;
	b3CollideHulls(&manifold, 64, &hullA.base, &hullB.base, bToA, &hullHullCache);
	Print("hull-hull-face-a", &manifold, NULL, &hullHullCache);
	hullHullCache.type = b3_manualFaceAxisB;
	b3CollideHulls(&manifold, 64, &hullA.base, &hullB.base, bToA, &hullHullCache);
	Print("hull-hull-face-b", &manifold, NULL, &hullHullCache);
	hullHullCache.type = b3_manualEdgePairAxis;
	b3CollideHulls(&manifold, 64, &hullA.base, &hullB.base, bToA, &hullHullCache);
	Print("hull-hull-edge", &manifold, NULL, &hullHullCache);

	memset(points, 0, sizeof(points)); manifold = MakeManifold(points);
	b3Vec3 triangleHull[3] = {{1.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, b3Vec3_zero};
	b3BoxHull triangleBox = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	transformA = b3WorldTransform_identity;
	transformB = WorldTransform((b3Pos){0.0f, 0.45f, 0.1f}, b3Quat_identity);
	triangleToShape = b3InvMulWorldTransforms(transformB, transformA);
	for (int i = 0; i < 3; ++i) localTriangle[i] = b3TransformPoint(triangleToShape, triangleHull[i]);
	b3SATCache triangleHullCache = {0};
	b3CollideTriangleAndHull(&manifold, 8, localTriangle[0], localTriangle[1], localTriangle[2], 0, &triangleBox.base, &triangleHullCache, true);
	Print("triangle-hull", &manifold, NULL, &triangleHullCache);
	b3CollideTriangleAndHull(&manifold, 8, localTriangle[0], localTriangle[1], localTriangle[2], 0, &triangleBox.base, &triangleHullCache, true);
	Print("triangle-hull-cached", &manifold, NULL, &triangleHullCache);
	triangleHullCache.type = b3_manualFaceAxisA;
	b3CollideTriangleAndHull(&manifold, 8, localTriangle[0], localTriangle[1], localTriangle[2], 0, &triangleBox.base, &triangleHullCache, true);
	Print("triangle-hull-face-a", &manifold, NULL, &triangleHullCache);
	triangleHullCache.type = b3_manualFaceAxisB;
	b3CollideTriangleAndHull(&manifold, 8, localTriangle[0], localTriangle[1], localTriangle[2], 0, &triangleBox.base, &triangleHullCache, true);
	Print("triangle-hull-face-b", &manifold, NULL, &triangleHullCache);
	triangleHullCache.type = b3_manualEdgePairAxis;
	b3CollideTriangleAndHull(&manifold, 8, localTriangle[0], localTriangle[1], localTriangle[2], 0, &triangleBox.base, &triangleHullCache, true);
	Print("triangle-hull-edge", &manifold, NULL, &triangleHullCache);
	return 0;
}
