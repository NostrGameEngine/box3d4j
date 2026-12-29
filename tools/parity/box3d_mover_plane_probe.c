// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <float.h>
#include <stdint.h>
#include <stdio.h>

static uint32_t bits(float value)
{
	union { float f; uint32_t u; } pun = { .f = value };
	return pun.u;
}

static void print_case(const char* name, b3Vec3 target, b3Vec3 vector, b3CollisionPlane* planes, int count)
{
	b3PlaneSolverResult result = b3SolvePlanes(target, planes, count);
	b3Vec3 clipped = b3ClipVector(vector, planes, count);
	printf("%s %d %08x %08x %08x %08x %08x %08x", name, result.iterationCount,
		bits(result.delta.x), bits(result.delta.y), bits(result.delta.z),
		bits(clipped.x), bits(clipped.y), bits(clipped.z));
	for (int i = 0; i < count; ++i)
	{
		printf(" %08x", bits(planes[i].push));
	}
	putchar('\n');
}

int main(void)
{
	print_case("empty", (b3Vec3){1.25f, -2.5f, 3.75f}, (b3Vec3){-1.0f, 2.0f, -3.0f}, NULL, 0);

	b3CollisionPlane corner[] = {
		{ .plane = {{1.0f, 0.0f, 0.0f}, 0.0f}, .pushLimit = FLT_MAX, .push = 9.0f, .clipVelocity = true },
		{ .plane = {{0.0f, 1.0f, 0.0f}, 0.0f}, .pushLimit = FLT_MAX, .push = 9.0f, .clipVelocity = true },
	};
	print_case("corner", (b3Vec3){-1.0f, -2.0f, 0.25f}, (b3Vec3){-3.0f, -4.0f, 2.0f}, corner, 2);

	b3CollisionPlane soft[] = {
		{ .plane = {{1.0f, 0.0f, 0.0f}, 0.5f}, .pushLimit = 0.2f, .push = 7.0f, .clipVelocity = false },
		{ .plane = {{0.0f, 0.0f, 1.0f}, -0.25f}, .pushLimit = FLT_MAX, .push = 7.0f, .clipVelocity = true },
	};
	print_case("soft", (b3Vec3){0.0f, 1.0f, -1.0f}, (b3Vec3){-4.0f, 2.0f, -6.0f}, soft, 2);

	b3CollisionPlane slope[] = {
		{ .plane = {{0.6f, 0.8f, 0.0f}, 0.3f}, .pushLimit = FLT_MAX, .push = -1.0f, .clipVelocity = true },
		{ .plane = {{0.0f, 0.0f, -1.0f}, -0.1f}, .pushLimit = 0.75f, .push = -1.0f, .clipVelocity = true },
		{ .plane = {{-1.0f, 0.0f, 0.0f}, -0.2f}, .pushLimit = FLT_MAX, .push = -1.0f, .clipVelocity = false },
	};
	print_case("slope", (b3Vec3){-0.7f, -0.4f, 1.5f}, (b3Vec3){-2.0f, -3.0f, 4.0f}, slope, 3);
	return 0;
}
