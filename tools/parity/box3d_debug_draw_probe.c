#include <box3d/box3d.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void* CreateShape(const b3DebugShape* shape, void* context)
{
	(void)shape;
	(void)context;
	return (void*)(uintptr_t)1;
}

static void DestroyShape(void* shape, void* context)
{
	(void)shape;
	(void)context;
}

static void DrawShape(void* shape, b3WorldTransform transform, b3HexColor color, void* context)
{
	(void)shape;
	(void)transform;
	(void)color;
	(void)context;
}

static void Segment(b3Pos p1, b3Pos p2, b3HexColor color, void* context)
{
	(void)context;
	printf("s %08x %08x %08x %08x %08x %08x %06x\n", Bits((float)p1.x), Bits((float)p1.y), Bits((float)p1.z),
		Bits((float)p2.x), Bits((float)p2.y), Bits((float)p2.z), color & 0xFFFFFF);
}

static void Point(b3Pos p, float size, b3HexColor color, void* context)
{
	(void)context;
	printf("p %08x %08x %08x %08x %06x\n", Bits((float)p.x), Bits((float)p.y), Bits((float)p.z), Bits(size),
		color & 0xFFFFFF);
}

static b3BodyId Body(b3WorldId worldId, float x)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){ x, 0.0f, 0.0f };
	b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = { .center = { 0.0f, 0.0f, 0.0f }, .radius = 0.25f };
	b3CreateSphereShape(bodyId, &shapeDef, &sphere);
	return bodyId;
}

int main(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	worldDef.createDebugShape = CreateShape;
	worldDef.destroyDebugShape = DestroyShape;
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyId a = Body(worldId, 0.0f);
	b3BodyId b = Body(worldId, 2.0f);

	b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
	jointDef.base.bodyIdA = a;
	jointDef.base.bodyIdB = b;
	jointDef.length = 1.0f;
	jointDef.hertz = 2.0f;
	jointDef.minLength = 0.5f;
	jointDef.maxLength = 1.5f;
	jointDef.enableSpring = true;
	jointDef.enableLimit = true;
	b3CreateDistanceJoint(worldId, &jointDef);

	b3DebugDraw draw = b3DefaultDebugDraw();
	draw.DrawShapeFcn = DrawShape;
	draw.DrawSegmentFcn = Segment;
	draw.DrawPointFcn = Point;
	draw.drawShapes = true;
	draw.drawJoints = true;
	b3World_Draw(worldId, &draw, UINT64_MAX);

	b3DestroyWorld(worldId);
	return 0;
}
