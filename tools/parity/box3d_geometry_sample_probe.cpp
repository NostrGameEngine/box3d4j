// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>

#include "utils.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

uint32_t g_randomSeed = RAND_SEED;

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void PrintHull(const char* name, const b3HullData* hull)
{
	if (hull == nullptr)
	{
		printf("%s null\n", name);
		return;
	}
	printf("%s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		name, (unsigned long long)hull->hash, hull->byteCount, hull->vertexCount, hull->edgeCount,
		hull->faceCount, FloatBits(hull->surfaceArea), FloatBits(hull->volume),
		FloatBits(hull->innerRadius), FloatBits(hull->center.x),
		FloatBits(hull->center.y), FloatBits(hull->center.z),
		FloatBits(hull->aabb.lowerBound.x), FloatBits(hull->aabb.lowerBound.y),
		FloatBits(hull->aabb.lowerBound.z), FloatBits(hull->aabb.upperBound.x),
		FloatBits(hull->aabb.upperBound.y), FloatBits(hull->aabb.upperBound.z));
}

static void PrintMass(const char* name, b3MassData mass)
{
	printf("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		name, FloatBits(mass.mass), FloatBits(mass.center.x), FloatBits(mass.center.y),
		FloatBits(mass.center.z), FloatBits(mass.inertia.cx.x), FloatBits(mass.inertia.cx.y),
		FloatBits(mass.inertia.cx.z), FloatBits(mass.inertia.cy.x), FloatBits(mass.inertia.cy.y),
		FloatBits(mass.inertia.cy.z), FloatBits(mass.inertia.cz.x), FloatBits(mass.inertia.cz.y),
		FloatBits(mass.inertia.cz.z));
}

static void Destroy(b3HullData* hull)
{
	if (hull != nullptr) b3DestroyHull(hull);
}

static void BoxHullCases()
{
	b3Vec3 h = {1.0f, 0.5f, 0.25f};
	b3Transform transform = b3Transform_identity;
	b3Vec3 postScale = b3Vec3_one;
	b3Vec3 scale = b3SafeScale(postScale);
	b3Vec3 points[8];
	points[0] = b3Mul(scale, b3TransformPoint(transform, {h.x, h.y, h.z}));
	points[1] = b3Mul(scale, b3TransformPoint(transform, {h.x, h.y, -h.z}));
	points[2] = b3Mul(scale, b3TransformPoint(transform, {h.x, -h.y, h.z}));
	points[3] = b3Mul(scale, b3TransformPoint(transform, {h.x, -h.y, -h.z}));
	points[4] = b3Mul(scale, b3TransformPoint(transform, {-h.x, h.y, h.z}));
	points[5] = b3Mul(scale, b3TransformPoint(transform, {-h.x, h.y, -h.z}));
	points[6] = b3Mul(scale, b3TransformPoint(transform, {-h.x, -h.y, h.z}));
	points[7] = b3Mul(scale, b3TransformPoint(transform, {-h.x, -h.y, -h.z}));
	b3HullData* generic = b3CreateHull(points, 8, 8);
	b3BoxHull box = b3MakeScaledBoxHull(h, transform, postScale);
	PrintHull("box-generic", generic);
	PrintHull("box-optimized", &box.base);
	Destroy(generic);

	transform.p = {0.3f, -0.7f, 1.1f};
	b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 25.0f * B3_DEG_TO_RAD);
	b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -40.0f * B3_DEG_TO_RAD);
	b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 70.0f * B3_DEG_TO_RAD);
	transform.q = b3MulQuat(qz, b3MulQuat(qy, qx));
	postScale = {-1.5f, 0.75f, 2.0f};
	scale = b3SafeScale(postScale);
	points[0] = b3Mul(scale, b3TransformPoint(transform, {h.x, h.y, h.z}));
	points[1] = b3Mul(scale, b3TransformPoint(transform, {h.x, h.y, -h.z}));
	points[2] = b3Mul(scale, b3TransformPoint(transform, {h.x, -h.y, h.z}));
	points[3] = b3Mul(scale, b3TransformPoint(transform, {h.x, -h.y, -h.z}));
	points[4] = b3Mul(scale, b3TransformPoint(transform, {-h.x, h.y, h.z}));
	points[5] = b3Mul(scale, b3TransformPoint(transform, {-h.x, h.y, -h.z}));
	points[6] = b3Mul(scale, b3TransformPoint(transform, {-h.x, -h.y, h.z}));
	points[7] = b3Mul(scale, b3TransformPoint(transform, {-h.x, -h.y, -h.z}));
	generic = b3CreateHull(points, 8, 8);
	box = b3MakeScaledBoxHull(h, transform, postScale);
	PrintHull("box-reflected-generic", generic);
	PrintHull("box-reflected-optimized", &box.base);
	Destroy(generic);
}

static void FixedHullCase()
{
	b3Vec3 points[] = {
		{-3.9866004f,75.4595108f,28.3783073f},{-13.1079493f,73.080368f,28.296587f},
		{-18.6611958f,72.0040894f,16.9292431f},{4.82537603f,79.2908554f,22.2369995f},
		{-12.7315464f,79.2187576f,2.94275379f},{-21.806488f,78.7758865f,0.985544085f},
		{-27.7619209f,73.3481522f,11.9647141f},{-22.3994541f,72.2203826f,21.4116211f},
		{-25.3797474f,76.7417755f,27.9124985f},{-22.7552319f,77.0559006f,29.4733639f},
		{-6.81736374f,78.3484726f,36.8649979f},{3.62397718f,85.5270843f,29.2077713f},
		{7.90363788f,84.121231f,18.2612896f},{-12.3809223f,84.5280533f,-0.43230924f},
		{5.83599472f,95.2908325f,4.4423275f},{-22.5541401f,89.9094467f,-4.87791252f},
		{-43.9060402f,78.5287094f,1.32877088f},{-42.6015129f,76.7829742f,7.67437983f},
		{-25.735527f,78.1218796f,27.908411f},{-23.5183544f,77.6326675f,29.1178799f},
		{2.0977366f,100.430191f,34.3929482f},{1.09743047f,103.952553f,35.5656395f},
		{8.50175952f,96.0529861f,8.73674774f},{2.52570295f,103.303696f,32.2314339f},
		{-20.099781f,89.4923248f,-4.15468454f},{2.8092947f,123.516098f,-1.12693477f},
		{-43.9318161f,79.1106186f,1.39006138f},{-23.358511f,90.9599686f,-4.25683546f},
		{2.10804915f,123.603645f,-1.38435471f},{-44.1329117f,78.7192383f,1.54941654f},
		{-42.4365158f,77.725357f,8.14835929f},{-43.204792f,77.5811691f,7.14319515f},
		{-44.17416f,78.7810363f,2.50146222f},{-32.8975143f,99.1221771f,7.55588436f},
		{-0.624746263f,110.070351f,32.7381058f},{0.00431228895f,109.14341f,33.6411133f},
		{-0.58865279f,122.980537f,16.6554794f},{2.18539238f,124.324593f,-0.620266676f},
		{-1.02177501f,123.881721f,16.8230057f},{1.9842999f,124.571777f,-0.321986318f},
		{1.86570692f,124.365791f,-0.599836588f},{-43.591507f,78.1373291f,6.1135149f},
		{-43.8235397f,79.2239074f,3.48619604f},{-43.591507f,78.50811f,5.54555655f},
		{1.21086729f,124.49453f,1.07543683f},{-1.86223853f,124.195847f,15.6257992f},
		{-1.46520972f,124.355492f,16.9864483f},{1.654302f,124.612976f,0.621887207f},
	};
	for (b3Vec3& point : points) point = b3MulSV(0.01f, point);
	b3HullData* hull = b3CreateHull(points, int(sizeof(points) / sizeof(points[0])), 16);
	PrintHull("fixed-hull", hull);
	Destroy(hull);
}

static void HullReductionCases()
{
	b3Vec3 sphere[128];
	g_randomSeed = 42;
	for (b3Vec3& point : sphere) point = RandomUnitVector();
	for (int count : {4, 16, 128})
	{
		b3HullData* hull = b3CreateHull(sphere, 128, count);
		char name[32];
		snprintf(name, sizeof(name), "reduction-sphere-%d", count);
		PrintHull(name, hull);
		Destroy(hull);
	}

	b3Vec3 boxPoints[128];
	g_randomSeed = 42;
	b3Vec3 lower = {-2.0f, -2.0f, -2.0f};
	b3Vec3 upper = {2.0f, 2.0f, 2.0f};
	b3Vec3 boxLower = {-1.0f, -1.0f, -1.0f};
	b3Vec3 boxUpper = {1.0f, 1.0f, 1.0f};
	b3Vec3 noiseLower = {-0.001f, -0.001f, -0.001f};
	b3Vec3 noiseUpper = {0.001f, 0.001f, 0.001f};
	for (b3Vec3& point : boxPoints)
	{
		point = b3Add(b3Clamp(RandomVec3(lower, upper), boxLower, boxUpper),
			RandomVec3(noiseLower, noiseUpper));
	}
	b3HullData* hull = b3CreateHull(boxPoints, 128, 16);
	PrintHull("reduction-box-16", hull);
	Destroy(hull);
}

static void TransformCases()
{
	b3HullData* original = b3CreateCylinder(1.0f, 0.5f, 0.0f, 9);
	b3HullData* identity = b3CloneAndTransformHull(original, b3Transform_identity, b3Vec3_one);
	PrintHull("transform-original", original);
	PrintHull("transform-identity", identity);
	Destroy(identity);
	b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 25.0f * B3_PI / 180.0f);
	b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -40.0f * B3_PI / 180.0f);
	b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 70.0f * B3_PI / 180.0f);
	b3Transform transform = {{0.2f, -0.3f, 0.4f}, b3MulQuat(qz, b3MulQuat(qy, qx))};
	b3HullData* reflected = b3CloneAndTransformHull(original, transform, {-1.5f, 0.75f, 2.0f});
	PrintHull("transform-reflected", reflected);
	Destroy(reflected);
	Destroy(original);
}

static b3HullData* CreateCapsuleHull(int sides)
{
	int count = 2 * sides * sides;
	b3Vec3 points[72];
	float delta = B3_PI / (sides - 1.0f);
	float angle1 = -0.5f * B3_PI;
	int index = 0;
	for (int i = 0; i < sides; ++i)
	{
		float sin1 = sinf(angle1), cos1 = cosf(angle1);
		float angle2 = -0.5f * B3_PI;
		for (int j = 0; j < sides; ++j)
		{
			points[index++] = {1.0f + cos1, sin1 * cosf(angle2), sin1 * sinf(angle2)};
			angle2 += delta;
		}
		angle1 += delta;
	}
	angle1 = 0.5f * B3_PI;
	for (int i = 0; i < sides; ++i)
	{
		float sin1 = sinf(angle1), cos1 = cosf(angle1);
		float angle2 = -0.5f * B3_PI;
		for (int j = 0; j < sides; ++j)
		{
			points[index++] = {-1.0f + cos1, sin1 * cosf(angle2), sin1 * sinf(angle2)};
			angle2 += delta;
		}
		angle1 += delta;
	}
	return b3CreateHull(points, count, count);
}

static void CapsuleMassCases()
{
	b3HullData* hull = nullptr;
	for (int sides = 3; sides <= 6; ++sides)
	{
		hull = CreateCapsuleHull(sides);
		char name[32];
		snprintf(name, sizeof(name), "capsule-hull-%d", sides);
		PrintHull(name, hull);
		if (sides != 6) Destroy(hull);
	}
	b3Capsule capsule = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 1.0f};
	b3BoxHull box = b3MakeBoxHull(2.0f, 1.0f, 1.0f);
	PrintMass("mass-hull", b3ComputeHullMass(hull, 1.0f));
	PrintMass("mass-capsule", b3ComputeCapsuleMass(&capsule, 1.0f));
	PrintMass("mass-box", b3ComputeHullMass(&box.base, 1.0f));
	Destroy(hull);
}

int main()
{
	BoxHullCases();
	FixedHullCase();
	HullReductionCases();
	TransformCases();
	CapsuleMassCases();
	return 0;
}
