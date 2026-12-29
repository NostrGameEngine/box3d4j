package org.box3d4j;

import static org.box3d4j.B3.B3_LINEAR_SLOP;

/**
 * Andrew's monotone chain and area-based reduction from upstream hull.c.
 */
final class B3Hull2D {
    private B3Hull2D() {
    }

    static int hull(b3Point2D[] points, int count, b3Point2D[] hull) {
        if (count <= 0) {
            return 0;
        }
        if (points == null || count > points.length || hull == null
                || 2L * count > hull.length || points == hull) {
            throw new IllegalArgumentException(
                    "hull requires separate output space for twice the input count");
        }
        if (count == 1) {
            hull[0] = points[0].copy();
            return 1;
        }
        sort(points, count);
        count = weld(points, count);
        if (count <= 2) {
            for (int i = 0; i < count; i++) {
                hull[i] = points[i].copy();
            }
            return count;
        }
        int size = 0;
        for (int i = 0; i < count; i++) {
            while (size >= 2) {
                if (cross(hull[size - 2].p, hull[size - 1].p, points[i].p) > 0.0f) {
                    break;
                }
                size--;
            }
            hull[size++] = points[i].copy();
        }
        int lowerCount = size + 1;
        for (int i = count - 2; i >= 0; i--) {
            while (size >= lowerCount) {
                if (cross(hull[size - 2].p, hull[size - 1].p, points[i].p) > 0.0f) {
                    break;
                }
                size--;
            }
            hull[size++] = points[i].copy();
        }
        return size - 1;
    }

    static int simplify(b3Point2D[] hull, int count, int target) {
        if (target < 3 || count < 0 || (count > 0 && (hull == null || count > hull.length))) {
            throw new IllegalArgumentException(
                    "simplification requires valid points and a target of at least three");
        }
        if (count <= 3) {
            return count;
        }
        float linearSlop = B3_LINEAR_SLOP();
        float areaTolerance = 0.25f * linearSlop * linearSlop;
        for (;;) {
            float minimumArea = Float.MAX_VALUE;
            int minimumIndex = 0;
            for (int i = 0; i < count; i++) {
                int previous = (i + count - 1) % count;
                int next = (i + 1) % count;
                float area = cross(hull[previous].p, hull[i].p, hull[next].p);
                if (area + areaTolerance < minimumArea) {
                    minimumArea = area;
                    minimumIndex = i;
                }
            }
            if (count <= 3 || (minimumArea > areaTolerance && count <= target)) {
                break;
            }
            count--;
            if (minimumIndex < count) {
                System.arraycopy(hull, minimumIndex + 1, hull, minimumIndex, count - minimumIndex);
            }
        }
        return count;
    }

    private static float cross(b3Vec2 a, b3Vec2 b, b3Vec2 c) {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    }

    private static void sort(b3Point2D[] points, int count) {
        for (int i = 1; i < count; i++) {
            b3Point2D base = points[i];
            int j = i - 1;
            while (j >= 0 && (points[j].p.x > base.p.x
                    || (points[j].p.x == base.p.x && points[j].p.y > base.p.y))) {
                points[j + 1] = points[j];
                j--;
            }
            points[j + 1] = base;
        }
    }

    private static int weld(b3Point2D[] points, int count) {
        if (count <= 1) {
            return count;
        }
        float linearSlop = 0.25f * B3_LINEAR_SLOP();
        float toleranceSquared = linearSlop * linearSlop;
        int size = 1;
        int baseIndex = 0;
        for (int i = 1; i < count; i++) {
            float x = points[i].p.x - points[baseIndex].p.x;
            float y = points[i].p.y - points[baseIndex].p.y;
            float distanceSquared = x * x + y * y;
            if (distanceSquared < toleranceSquared) {
                if (points[i].originalIndex < points[baseIndex].originalIndex) {
                    points[baseIndex] = points[i];
                }
            } else {
                points[size] = points[i];
                baseIndex = size++;
            }
        }
        return size;
    }
}
