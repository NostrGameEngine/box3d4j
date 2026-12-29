// SPDX-License-Identifier: MIT
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../vendor/box3d/test/test_large_world.c"

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

int main(void)
{
	StackResult stack = RunStack(0.0f);
	printf("stack %d", stack.sleepStep);
	for (int i = 0; i < STACK_COUNT; ++i)
	{
		b3Vec3 p = stack.relativePositions[i];
		printf(" %08x %08x %08x", FloatBits(p.x), FloatBits(p.y), FloatBits(p.z));
	}
	printf("\n");

	float bulletX = RunBullet(0.0f);
	printf("bullet %08x\n", FloatBits(bulletX));

	QueryResult query = RunQueries(0.0f);
	printf("query %d %08x %d %08x %d %d %08x %d %08x\n",
		query.castHit ? 1 : 0,
		FloatBits(query.castRelX),
		query.overlapHit ? 1 : 0,
		FloatBits(query.moverFraction),
		query.planeCount,
		query.rayHit ? 1 : 0,
		FloatBits(query.rayRelX),
		query.shapeRayHit ? 1 : 0,
		FloatBits(query.shapeRayRelX));
	return 0;
}
