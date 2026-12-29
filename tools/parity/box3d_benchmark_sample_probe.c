// SPDX-License-Identifier: MIT
#include "utils.h"
#include "human.h"

#include <stdint.h>
#include <stdio.h>

uint32_t g_randomSeed = RAND_SEED;

static void Print(const char* name, int bodies, int shapes, int joints)
{
	printf("%s %d %d %d\n", name, bodies, shapes, joints);
}

int main(void)
{
	Print("benchmark-large-pyramid", 1 + (100 * 101) / 2, 1 + (100 * 101) / 2, 0);
	Print("benchmark-joint-grid", 100 * 100, 100 * 100,
		2 * 100 * (100 - 1));
	Print("benchmark-rain-initial", 10 * 10, 2 * 10 * 10, 0);
	Print("benchmark-rain-step1", 10 * 10 + 10 * 3 * bone_count,
		2 * 10 * 10 + 10 * 3 * (bone_count + 2), 10 * 3 * (bone_count - 1 + 3));
	Print("benchmark-falling-trees", 1 + 50, 1 + 50 * 22, 0);
	Print("benchmark-washer", 2 + 20 * 20 * 20,
		1 + 36 + 4 + 20 * 20 * 20, 0);
	Print("benchmark-sensor", 81 + 40 * 40, 81 + 40 * 40, 0);
	Print("benchmark-chains", 1 + 25 * 25 * 4,
		1 + 25 * 25 * 4, 25 * 25 * 3);

	g_randomSeed = RAND_SEED;
	int destructionBodies = 0;
	for (int i = 0; i < 20 * 20 * 20; ++i)
	{
		if (RandomIntRange(1, 2) != 1)
		{
			destructionBodies += 1;
		}
	}
	Print("benchmark-destruction", 1 + destructionBodies,
		1 + destructionBodies, 0);
	Print("benchmark-junkyard", 2 + 24 * 21 * 21,
		5 + 24 * 21 * 21 + 1, 0);
	Print("benchmark-convex-pile", 1 + 8 * 8 * 80,
		1 + 8 * 8 * 80, 0);
	Print("benchmark-large-world", 1000 * 1000, 1000 * 1000, 0);
	return 0;
}
