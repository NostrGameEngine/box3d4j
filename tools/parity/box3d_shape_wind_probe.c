#include <box3d/box3d.h>
#include <box3d/collision.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t bits(float value)
{
	uint32_t result;
	memcpy(&result, &value, sizeof(result));
	return result;
}

int main(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	worldDef.enableSleep = false;
	b3WorldId world = b3CreateWorld(&worldDef);

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){0.25f, -0.5f, 0.75f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.45f);
	bodyDef.linearVelocity = (b3Vec3){1.0f, -2.0f, 0.5f};
	bodyDef.angularVelocity = (b3Vec3){0.3f, -0.4f, 0.2f};
	b3BodyId body = b3CreateBody(world, &bodyDef);

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3BoxHull box = b3MakeBoxHull(0.4f, 0.6f, 0.8f);
	b3ShapeId shape = b3CreateHullShape(body, &shapeDef, &box.base);
	b3Shape_ApplyWind(shape, (b3Vec3){1.5f, -3.0f, 2.5f}, 0.7f, 0.3f, 11.0f, true);
	b3World_Step(world, 1.0f / 60.0f, 2);

	b3Pos position = b3Body_GetPosition(body);
	b3Quat rotation = b3Body_GetRotation(body);
	b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
	b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
	printf("pose %08x %08x %08x rotation %08x %08x %08x %08x linear %08x %08x %08x angular %08x %08x %08x\n",
		bits(position.x), bits(position.y), bits(position.z), bits(rotation.v.x), bits(rotation.v.y),
		bits(rotation.v.z), bits(rotation.s), bits(linearVelocity.x), bits(linearVelocity.y),
		bits(linearVelocity.z), bits(angularVelocity.x), bits(angularVelocity.y), bits(angularVelocity.z));

	b3DestroyWorld(world);
	return 0;
}
