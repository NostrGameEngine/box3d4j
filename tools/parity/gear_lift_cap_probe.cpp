// SPDX-License-Identifier: MIT
#include "../../vendor/box3d/samples/earcut.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <vector>

int main()
{
	static const std::array<double, 2> points[32] = {
		{-11.3000, -0.2167}, {9.3375, -0.2167}, {9.3375, 7.1917}, {8.8083, 7.1917}, {8.8083, 0.3125},
		{0.3417, 0.3125}, {0.3417, 0.8417}, {-0.1875, 0.8417}, {-0.1875, 1.3708}, {-0.7167, 1.3708},
		{-0.7167, 1.9000}, {-1.2458, 1.9000}, {-1.2458, 2.4292}, {-1.7750, 2.4292}, {-1.7750, 2.9583},
		{-2.3042, 2.9583}, {-2.3042, 3.4875}, {-2.8333, 3.4875}, {-2.8333, 4.0167}, {-3.3625, 4.0167},
		{-3.3625, 4.5458}, {-3.8917, 4.5458}, {-3.8917, 5.0750}, {-4.4208, 5.0750}, {-4.4208, 5.6042},
		{-4.9500, 5.6042}, {-4.9500, 6.1333}, {-5.4792, 6.1333}, {-5.4792, 6.6625}, {-6.0083, 6.6625},
		{-6.0083, 7.1917}, {-11.3000, 7.1917},
	};
	std::vector<std::array<double, 2>> ring(points, points + 32);
	std::vector<std::vector<std::array<double, 2>>> polygon = {ring};
	std::vector<uint32_t> cap = mapbox::earcut<uint32_t>(polygon);
	for (size_t i = 0; i < cap.size(); ++i)
	{
		std::printf("%u%s", cap[i], i + 1 == cap.size() ? "\n" : ", ");
	}
}
