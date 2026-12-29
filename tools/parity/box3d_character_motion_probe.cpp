// SPDX-License-Identifier: MIT
// The JUnit oracle generates box3d_character_controller.inc directly from the
// pinned upstream sample_character.cpp, so the native side executes the exact
// controller implementation rather than a hand-maintained copy.
#include <box3d/box3d.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

struct Sample
{
	b3WorldId m_worldId;
};

static b3HexColor MakeColor(b3HexColor color)
{
	return color;
}

static void DrawLine(b3Pos, b3Pos, b3HexColor)
{
}

static void DrawPoint(b3Pos, float, b3HexColor)
{
}

#include "box3d_character_controller.inc"

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void PrintState(const char* name, const RigidbodyCharacter& character)
{
	b3Pos p = b3Body_GetPosition(character.m_bodyId);
	b3Vec3 v = b3Body_GetLinearVelocity(character.m_bodyId);
	b3MassData mass = b3Body_GetMassData(character.m_bodyId);
	printf("%s %08x %08x %08x %08x %08x %08x %d %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		name, FloatBits(p.x), FloatBits(p.y), FloatBits(p.z),
		FloatBits(v.x), FloatBits(v.y), FloatBits(v.z), character.m_onGround ? 1 : 0,
		FloatBits(character.m_groundNormal.x), FloatBits(character.m_groundNormal.y),
		FloatBits(character.m_groundNormal.z), FloatBits(character.m_jumpCooldown),
		FloatBits(b3Shape_GetFriction(character.m_feetBoxId)),
		FloatBits(b3Body_GetGravityScale(character.m_bodyId)),
		FloatBits(b3Body_GetLinearDamping(character.m_bodyId)),
		FloatBits(mass.center.x), FloatBits(mass.center.y), FloatBits(mass.center.z));
}

static void Step(RigidbodyCharacter* character, b3WorldId world, const char* name,
	b3Vec2 throttle)
{
	constexpr float timeStep = 1.0f / 60.0f;
	character->PreStep(timeStep, {0.0f, 0.0f, -1.0f}, b3Vec3_axisX, throttle);
	b3World_Step(world, timeStep, 4);
	character->PostStep(timeStep);
	PrintState(name, *character);
}

int main()
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {0.0f, -0.5f, 0.0f};
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.6f;
	b3BoxHull box = b3MakeBoxHull(20.0f, 0.5f, 20.0f);
	b3CreateHullShape(ground, &shapeDef, &box.base);

	Sample sample = {world};
	RigidbodyCharacter character = {};
	character.Initialize(&sample, {0.0f, RigidbodyCharacter::m_totalHeight * 0.5f + 0.01f, 0.0f});
	PrintState("initial", character);

	for (int i = 0; i < 6; ++i)
	{
		char name[32];
		snprintf(name, sizeof(name), "idle-%d", i + 1);
		Step(&character, world, name, {0.0f, 0.0f});
	}
	for (int i = 0; i < 6; ++i)
	{
		char name[32];
		snprintf(name, sizeof(name), "walk-%d", i + 1);
		Step(&character, world, name, {1.0f, 0.0f});
	}
	character.m_sprint = true;
	for (int i = 0; i < 4; ++i)
	{
		char name[32];
		snprintf(name, sizeof(name), "sprint-%d", i + 1);
		Step(&character, world, name, {1.0f, 0.0f});
	}
	character.Jump();
	PrintState("jump", character);
	for (int i = 0; i < 6; ++i)
	{
		char name[32];
		snprintf(name, sizeof(name), "air-%d", i + 1);
		Step(&character, world, name, {1.0f, 0.0f});
	}

	b3DestroyWorld(world);
	return 0;
}
