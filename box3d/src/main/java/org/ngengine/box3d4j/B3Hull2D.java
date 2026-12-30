package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3_hull2DExactMerge;
import static org.ngengine.box3d4j.B3.b3_hull2DIndexOrder;
import static org.ngengine.box3d4j.B3.b3_hull2DKeepCollinear;

import java.util.Arrays;
import java.util.Comparator;

/**
 * Andrew's monotone chain and area-based reduction from upstream hull.c.
 */
final class B3Hull2D {
    private static final Comparator<b3Point2D> INDEX_ORDER =
            Comparator.comparingInt((b3Point2D point) -> point.originalIndex);

    private B3Hull2D() {
    }

    static int hull(b3Point2D[] points, int count, b3Point2D[] hull, int flags) {
        if (count <= 0) {
            return 0;
        }
        if (points == null || count > points.length || hull == null
                || 2L * count > hull.length || points == hull) {
            throw new IllegalArgumentException(
                    "hull requires separate output space for twice the input count");
        }
        sort(points, count);
        int unique = (flags & b3_hull2DExactMerge) != 0 ? mergeExact(points, count) : weld(points, count);
        int size = buildChain(points, unique, hull, (flags & b3_hull2DKeepCollinear) != 0);
        if ((flags & b3_hull2DIndexOrder) != 0) {
            Arrays.sort(hull, 0, size, INDEX_ORDER);
        }
        // Copy only the final hull. Temporary chain vertices can share the input references.
        for (int i = 0; i < size; ++i) {
            hull[i] = hull[i].copy();
        }
        return size;
    }

    private static int buildChain(b3Point2D[] points, int count, b3Point2D[] hull, boolean keepCollinear) {
        if (count <= 2) {
            System.arraycopy(points, 0, hull, 0, count);
            return count;
        }
        int size = 0;
        for (int i = 0; i < count; ++i) {
            size = append(hull, size, 2, points[i], keepCollinear);
        }
        int lowerCount = size + 1;
        int lowerIndex = size - 2;
        for (int i = count - 2; i >= 0; --i) {
            // A collinear vertex on the lower chain must not be emitted a second time.
            if (lowerIndex >= 0 && samePosition(hull[lowerIndex], points[i])) {
                --lowerIndex;
                if (i > 0) {
                    continue;
                }
            }
            size = append(hull, size, lowerCount, points[i], keepCollinear);
        }
        return size - 1;
    }

    private static int append(b3Point2D[] hull, int size, int minimum, b3Point2D point,
            boolean keepCollinear) {
        while (size >= minimum) {
            float area = cross(hull[size - 2].p, hull[size - 1].p, point.p);
            if (area > 0.0f || (keepCollinear && area == 0.0f)) {
                break;
            }
            --size;
        }
        hull[size] = point;
        return size + 1;
    }

    private static boolean samePosition(b3Point2D a, b3Point2D b) {
        return a.p.x == b.p.x && a.p.y == b.p.y;
    }

    private static int mergeExact(b3Point2D[] points, int count) {
        float tolerance = B3_LINEAR_SLOP();
        int size = 0;
        for (int i = 0; i < count; ++i) {
            b3Point2D point = points[i];
            if (size > 0 && samePosition(points[size - 1], point)) {
                if (point.separation < points[size - 1].separation - tolerance) {
                    points[size - 1] = point;
                }
            } else {
                points[size++] = point;
            }
        }
        return size;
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
                    || (points[j].p.x == base.p.x && points[j].p.y > base.p.y)
                    || (samePosition(points[j], base) && points[j].originalIndex > base.originalIndex))) {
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
