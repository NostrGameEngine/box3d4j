#include <box3d/box3d.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t bits(float value)
{
	uint32_t result;
	memcpy(&result, &value, sizeof(result));
	return result;
}

static void vec(b3Vec3 value)
{
	printf(" %08x %08x %08x", bits(value.x), bits(value.y), bits(value.z));
}

static void aabb(b3AABB value)
{
	vec(value.lowerBound);
	vec(value.upperBound);
}

static void cast(const char* label, b3BodyCastResult result)
{
	printf("%s %d %u %d %08x %d %llu %d", label, result.shapeId.index1, result.shapeId.generation,
		result.hit ? 1 : 0, bits(result.fraction), result.triangleIndex,
		(unsigned long long)result.userMaterialId, result.iterations);
	vec(b3ToVec3(result.point));
	vec(result.normal);
	printf("\n");
}

int main(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId world = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){3.0f, -2.0f, 1.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f);
	b3BodyId body = b3CreateBody(world, &bodyDef);

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.userMaterialId = 11;
	b3Sphere sphere = {{-1.0f, 0.0f, 0.0f}, 0.5f};
	b3ShapeId sphereId = b3CreateSphereShape(body, &shapeDef, &sphere);
	shapeDef.baseMaterial.userMaterialId = 22;
	b3Capsule capsule = {{1.0f, -0.5f, 0.0f}, {1.0f, 0.5f, 0.0f}, 0.25f};
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	shapeDef.baseMaterial.userMaterialId = 33;
	b3BoxHull box = b3MakeBoxHull(0.4f, 0.3f, 0.2f);
	b3CreateHullShape(body, &shapeDef, &box.base);

	b3Vec3 closest;
	float distance = b3Body_GetClosestPoint(body, &closest, (b3Vec3){6.0f, -2.0f, 1.0f});
	printf("body-closest %08x", bits(distance));
	vec(closest);
	printf("\n");

	b3Pos rayOrigin = {-2.0f, -2.0f, 1.0f};
	b3Vec3 rayTranslation = {10.0f, 0.0f, 0.0f};
	b3QueryFilter filter = b3DefaultQueryFilter();
	b3WorldTransform transform = b3Body_GetTransform(body);
	cast("body-ray", b3Body_CastRay(body, rayOrigin, rayTranslation, filter, 1.0f, transform));

	b3Vec3 proxyPoint = {0.0f, 0.0f, 0.0f};
	b3ShapeProxy proxy = {&proxyPoint, 1, 0.2f};
	cast("body-shape", b3Body_CastShape(body, rayOrigin, &proxy, rayTranslation, filter, 1.0f, true, transform));
	printf("body-overlap %d\n", b3Body_OverlapShape(body, bodyDef.position, &proxy, filter, transform) ? 1 : 0);

	b3Capsule mover = {{-1.0f, 0.0f, -0.25f}, {-1.0f, 0.0f, 0.25f}, 0.4f};
	b3BodyPlaneResult planes[8] = {0};
	int planeCount = b3Body_CollideMover(body, planes, 8, bodyDef.position, &mover, filter, transform);
	printf("body-planes %d", planeCount);
	for (int i = 0; i < planeCount; ++i) {
		printf(" %d %u", planes[i].shapeId.index1, planes[i].shapeId.generation);
		vec(planes[i].result.plane.normal);
		printf(" %08x", bits(planes[i].result.plane.offset));
		vec(planes[i].result.point);
	}
	printf("\n");

	b3WorldCastOutput shapeRay = b3Shape_RayCast(sphereId, rayOrigin, rayTranslation);
	printf("shape-ray %d %08x %d %d %d %d", shapeRay.hit ? 1 : 0, bits(shapeRay.fraction),
		shapeRay.iterations, shapeRay.triangleIndex, shapeRay.childIndex, shapeRay.materialIndex);
	vec(b3ToVec3(shapeRay.point));
	vec(shapeRay.normal);
	printf("\n");
	printf("shape-closest");
	vec(b3Shape_GetClosestPoint(sphereId, (b3Vec3){6.0f, -2.0f, 1.0f}));
	printf("\n");

	b3Shape_SetHull(sphereId, &box.base);
	printf("set-hull %d", b3Shape_GetType(sphereId));
	aabb(b3Shape_GetAABB(sphereId));
	printf("\n");
	b3MeshData* mesh = b3CreateGridMesh(2, 2, 1.0f, 1, true);
	b3Shape_SetMesh(sphereId, mesh, (b3Vec3){2.0f, 1.0f, 0.5f});
	b3Mesh meshView = b3Shape_GetMesh(sphereId);
	printf("set-mesh %d %d", b3Shape_GetType(sphereId), meshView.data->triangleCount);
	vec(meshView.scale);
	aabb(b3Shape_GetAABB(sphereId));
	printf("\n");

	b3DestroyWorld(world);
	b3DestroyMesh(mesh);
	return 0;
}
