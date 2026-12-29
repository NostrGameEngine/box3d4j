package org.box3d4j;

import static org.box3d4j.B3.B3_HASH_INIT;
import static org.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.box3d4j.B3.B3_HEIGHT_FIELD_VERSION;
import static org.box3d4j.B3.B3_LINEAR_SLOP;
import static org.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.box3d4j.B3.B3_PI;
import static org.box3d4j.B3.b3AABB_Center;
import static org.box3d4j.B3.b3AABB_Extents;
import static org.box3d4j.B3.b3AABB_Overlaps;
import static org.box3d4j.B3.b3Abs;
import static org.box3d4j.B3.b3Add;
import static org.box3d4j.B3.b3ClampFloat;
import static org.box3d4j.B3.b3ComputeCosSin;
import static org.box3d4j.B3.b3Cross;
import static org.box3d4j.B3.b3Dot;
import static org.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3Hash;
import static org.box3d4j.B3.b3Hash64NonZero;
import static org.box3d4j.B3.b3InvertTransform;
import static org.box3d4j.B3.b3IsValidRay;
import static org.box3d4j.B3.b3Lerp;
import static org.box3d4j.B3.b3MakeAABB;
import static org.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.box3d4j.B3.b3MakePlaneFromPoints;
import static org.box3d4j.B3.b3Max;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3MaxInt;
import static org.box3d4j.B3.b3Min;
import static org.box3d4j.B3.b3MinFloat;
import static org.box3d4j.B3.b3MinInt;
import static org.box3d4j.B3.b3Mul;
import static org.box3d4j.B3.b3MulAdd;
import static org.box3d4j.B3.b3MulMV;
import static org.box3d4j.B3.b3MulSV;
import static org.box3d4j.B3.b3Neg;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3PlaneSeparation;
import static org.box3d4j.B3.b3RayCastAABB;
import static org.box3d4j.B3.b3ShapeCast;
import static org.box3d4j.B3.b3ShapeDistance;
import static org.box3d4j.B3.b3Sub;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3_concaveEdge1;
import static org.box3d4j.B3.b3_concaveEdge3;
import static org.box3d4j.B3.b3_inverseConcaveEdge1;
import static org.box3d4j.B3.b3_inverseConcaveEdge3;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.Scanner;

/**
 * Direct translation of height-field quantization, adjacency, and triangle decoding.
 */
final class B3HeightFieldPort {
    private B3HeightFieldPort() {
    }

    private static final class CellTriangles {
        final b3Vec3[][] vertices = { new b3Vec3[3], new b3Vec3[3] };
        final b3Plane[] planes = new b3Plane[2];
    }

    static b3HeightFieldData createHeightField(b3HeightFieldDef def) {
        if (def == null || def.heights == null || def.scale == null || def.countX < 2 || def.countZ < 2
                || (long) def.countX * def.countZ > def.heights.length
                || def.globalMinimumHeight > def.globalMaximumHeight
                || def.scale.x <= 0.0f || def.scale.y <= 0.0f || def.scale.z <= 0.0f) {
            throw new IllegalArgumentException("invalid height field definition");
        }
        int columnCount = def.countX;
        int rowCount = def.countZ;
        int heightCount = columnCount * rowCount;
        int cellCount = (columnCount - 1) * (rowCount - 1);
        int triangleCount = 2 * cellCount;
        if (def.materialIndices != null && def.materialIndices.length < cellCount) {
            throw new IllegalArgumentException("height field material array is too small");
        }

        b3HeightFieldData hf = new b3HeightFieldData();
        hf.version = B3_HEIGHT_FIELD_VERSION;
        hf.scale = def.scale.copy();
        hf.columnCount = columnCount;
        hf.rowCount = rowCount;
        hf.clockwise = def.clockwiseWinding;
        hf.heightsOffset = align8(96);
        hf.materialOffset = hf.heightsOffset + align8(2 * heightCount);
        hf.flagsOffset = hf.materialOffset + align8(cellCount);
        hf.byteCount = hf.flagsOffset + align8(triangleCount);
        hf.compressedHeights = new char[heightCount];
        hf.materialIndices = new byte[cellCount];
        hf.flags = new byte[triangleCount];
        hf.minHeight = def.globalMinimumHeight;
        hf.maxHeight = def.globalMaximumHeight;
        float height = b3MaxFloat(hf.maxHeight - hf.minHeight, B3_LINEAR_SLOP());
        hf.heightScale = height / 65535.0f;
        float lowerHeightBound = hf.maxHeight;
        float upperHeightBound = hf.minHeight;
        float inverseHeightScale = 1.0f / hf.heightScale;
        for (int i = 0; i < heightCount; ++i) {
            float clampedHeight = b3ClampFloat(def.heights[i], hf.minHeight, hf.maxHeight);
            float scaledHeight = (clampedHeight - hf.minHeight) * inverseHeightScale;
            hf.compressedHeights[i] = (char) (int) b3MinFloat(scaledHeight, 65535.0f);
            lowerHeightBound = b3MinFloat(lowerHeightBound, clampedHeight);
            upperHeightBound = b3MaxFloat(upperHeightBound, clampedHeight);
        }
        if (def.materialIndices != null) {
            System.arraycopy(def.materialIndices, 0, hf.materialIndices, 0, cellCount);
        }
        hf.aabb = new b3AABB(new b3Vec3(0.0f, hf.scale.y * lowerHeightBound, 0.0f),
                new b3Vec3(hf.scale.x * (columnCount - 1), hf.scale.y * upperHeightBound,
                        hf.scale.z * (rowCount - 1)));

        float[] heights = new float[heightCount];
        for (int i = 0; i < heightCount; ++i) {
            heights[i] = hf.minHeight + hf.heightScale * hf.compressedHeights[i];
        }
        buildFlags(hf, heights);
        hf.hash = computeHash(hf);
        return hf;
    }

    static b3HeightFieldData createGrid(int rowCount, int columnCount, b3Vec3 scale, boolean makeHoles) {
        float[] heights = new float[rowCount * columnCount];
        byte[] materials = materials(rowCount, columnCount, makeHoles);
        b3HeightFieldDef def = definition(rowCount, columnCount, scale, heights, materials);
        return createHeightField(def);
    }

    static b3HeightFieldData createWave(int rowCount, int columnCount, b3Vec3 scale,
            float rowFrequency, float columnFrequency, boolean makeHoles) {
        float[] heights = new float[rowCount * columnCount];
        float omegaZ = 2.0f * B3_PI * rowFrequency;
        float omegaX = 2.0f * B3_PI * columnFrequency;
        for (int row = 0; row < rowCount; ++row) {
            float rowHeight = b3ComputeCosSin(omegaZ * row).sine;
            for (int column = 0; column < columnCount; ++column) {
                float columnHeight = b3ComputeCosSin(omegaX * column).sine;
                heights[row * columnCount + column] = rowHeight * columnHeight;
            }
        }
        return createHeightField(definition(rowCount, columnCount, scale, heights,
                materials(rowCount, columnCount, makeHoles)));
    }

    static b3Triangle getTriangle(b3HeightFieldData hf, int triangleIndex) {
        int triangleCount = 2 * (hf.columnCount - 1) * (hf.rowCount - 1);
        if (triangleIndex < 0 || triangleIndex >= triangleCount) {
            throw new IllegalArgumentException("invalid height field triangle index");
        }
        int quadIndex = triangleIndex >> 1;
        int row = quadIndex / (hf.columnCount - 1);
        int column = quadIndex - row * (hf.columnCount - 1);
        if ((hf.materialIndices[quadIndex] & 0xFF) == B3_HEIGHT_FIELD_HOLE) {
            throw new IllegalArgumentException("height field triangle belongs to a hole");
        }
        int index11 = row * hf.columnCount + column;
        int index12 = index11 + 1;
        int index21 = (row + 1) * hf.columnCount + column;
        int index22 = index21 + 1;
        b3Vec3[] corners = corners(hf, row, column);
        b3Triangle triangle = new b3Triangle();
        triangle.flags = hf.flags[triangleIndex] & 0xFF;
        if ((triangleIndex & 1) == 0) {
            triangle.vertices[0] = corners[0];
            triangle.vertices[1] = corners[2];
            triangle.vertices[2] = corners[1];
            triangle.i1 = index11;
            triangle.i2 = index21;
            triangle.i3 = index12;
        } else {
            triangle.vertices[0] = corners[3];
            triangle.vertices[1] = corners[1];
            triangle.vertices[2] = corners[2];
            triangle.i1 = index22;
            triangle.i2 = index12;
            triangle.i3 = index21;
        }
        if (hf.clockwise) {
            b3Vec3 vertex = triangle.vertices[1];
            triangle.vertices[1] = triangle.vertices[2];
            triangle.vertices[2] = vertex;
            int index = triangle.i2;
            triangle.i2 = triangle.i3;
            triangle.i3 = index;
            int edge1Bits = triangle.flags & (b3_concaveEdge1 | b3_inverseConcaveEdge1);
            int edge3Bits = triangle.flags & (b3_concaveEdge3 | b3_inverseConcaveEdge3);
            triangle.flags &= ~(b3_concaveEdge1 | b3_concaveEdge3
                    | b3_inverseConcaveEdge1 | b3_inverseConcaveEdge3);
            triangle.flags |= edge1Bits << 2;
            triangle.flags |= edge3Bits >> 2;
        }
        return triangle;
    }

    static int getMaterial(b3HeightFieldData hf, int triangleIndex) {
        int triangleCount = 2 * (hf.columnCount - 1) * (hf.rowCount - 1);
        if (triangleIndex < 0 || triangleIndex >= triangleCount) {
            throw new IllegalArgumentException("invalid height field triangle index");
        }
        return hf.materialIndices[triangleIndex >> 1] & 0xFF;
    }

    static boolean overlapHeightField(b3HeightFieldData shape, b3Transform shapeTransform,
            b3ShapeProxy proxy) {
        if (shape == null || shapeTransform == null || proxy == null || proxy.points == null
                || proxy.count <= 0) {
            throw new IllegalArgumentException("complete height field overlap input is required");
        }
        int count = b3MinInt(proxy.count, B3_MAX_SHAPE_CAST_POINTS);
        b3Vec3[] localPoints = new b3Vec3[count];
        b3Transform inverse = b3InvertTransform(shapeTransform);
        b3Matrix3 rotation = b3MakeMatrixFromQuat(inverse.q);
        for (int i = 0; i < count; ++i) {
            localPoints[i] = b3Add(b3MulMV(rotation, proxy.points[i]), inverse.p);
        }
        b3ShapeProxy localProxy = new b3ShapeProxy(localPoints, count, proxy.radius);
        b3AABB bounds = b3MakeAABB(localPoints, count, proxy.radius);
        int minRow = (int) Math.floor(bounds.lowerBound.z / shape.scale.z);
        int maxRow = (int) Math.floor(bounds.upperBound.z / shape.scale.z);
        int minColumn = (int) Math.floor(bounds.lowerBound.x / shape.scale.x);
        int maxColumn = (int) Math.floor(bounds.upperBound.x / shape.scale.x);
        b3Vec3 boundsCenter = b3AABB_Center(bounds);
        b3Vec3 boundsExtent = b3Sub(bounds.upperBound, boundsCenter);
        b3DistanceInput input = new b3DistanceInput();
        input.proxyB = localProxy;
        input.transform = b3Transform_identity.copy();
        input.useRadii = true;
        for (int row = minRow; row <= maxRow; ++row) {
            if (row < 0 || shape.rowCount - 1 <= row) {
                continue;
            }
            for (int column = minColumn; column <= maxColumn; ++column) {
                if (column < 0 || shape.columnCount - 1 <= column || isHole(shape, row, column)) {
                    continue;
                }
                b3Vec3[] c = corners(shape, row, column);
                if (B3MeshPort.testBoundsTriangleOverlap(boundsCenter, boundsExtent, c[0], c[2], c[1])) {
                    input.proxyA = new b3ShapeProxy(new b3Vec3[] { c[0], c[2], c[1] }, 3, 0.0f);
                    if (b3ShapeDistance(input, new b3SimplexCache(), null, 0).distance < 0.1f
                            * B3_LINEAR_SLOP()) {
                        return true;
                    }
                }
                if (B3MeshPort.testBoundsTriangleOverlap(boundsCenter, boundsExtent, c[2], c[3], c[1])) {
                    input.proxyA = new b3ShapeProxy(new b3Vec3[] { c[3], c[1], c[2] }, 3, 0.0f);
                    if (b3ShapeDistance(input, new b3SimplexCache(), null, 0).distance < 0.1f
                            * B3_LINEAR_SLOP()) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    static void queryHeightField(b3HeightFieldData hf, b3AABB bounds, b3MeshQueryFcn fcn, Object context) {
        if (hf == null || bounds == null || fcn == null) {
            throw new IllegalArgumentException("complete height field query input is required");
        }
        int minRow = (int) Math.floor(bounds.lowerBound.z / hf.scale.z);
        int maxRow = (int) Math.floor(bounds.upperBound.z / hf.scale.z);
        int minColumn = (int) Math.floor(bounds.lowerBound.x / hf.scale.x);
        int maxColumn = (int) Math.floor(bounds.upperBound.x / hf.scale.x);
        for (int row = minRow; row <= maxRow; ++row) {
            if (row < 0 || hf.rowCount - 1 <= row) {
                continue;
            }
            for (int column = minColumn; column <= maxColumn; ++column) {
                if (column < 0 || hf.columnCount - 1 <= column || isHole(hf, row, column)) {
                    continue;
                }
                b3Vec3[] c = corners(hf, row, column);
                b3AABB cellBounds = new b3AABB(b3Min(b3Min(c[0], c[1]), b3Min(c[2], c[3])),
                        b3Max(b3Max(c[0], c[1]), b3Max(c[2], c[3])));
                if (b3AABB_Overlaps(bounds, cellBounds)) {
                    int triangleIndex = 2 * (row * (hf.columnCount - 1) + column);
                    if (hf.clockwise) {
                        fcn.invoke(c[0], c[1], c[2], triangleIndex, context);
                        fcn.invoke(c[3], c[2], c[1], triangleIndex + 1, context);
                    } else {
                        fcn.invoke(c[0], c[2], c[1], triangleIndex, context);
                        fcn.invoke(c[3], c[1], c[2], triangleIndex + 1, context);
                    }
                }
            }
        }
    }

    static int collideMoverAndHeightField(b3PlaneResult[] planes, int capacity,
            b3HeightFieldData shape, b3Capsule mover) {
        if (capacity <= 0) {
            return 0;
        }
        if (shape == null || mover == null || planes == null || capacity > planes.length) {
            throw new IllegalArgumentException("invalid height field mover collision output");
        }
        b3Vec3 center = b3Lerp(mover.center1, mover.center2, .5f);
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceInput input = new b3DistanceInput();
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { mover.center1, mover.center2 }, 2, 0.0f);
        input.transform = b3Transform_identity.copy();
        input.useRadii = false;
        b3Vec3 radius = new b3Vec3(mover.radius, mover.radius, mover.radius);
        b3Vec3 boundsMin = b3Sub(b3Min(mover.center1, mover.center2), radius);
        b3Vec3 boundsMax = b3Add(b3Max(mover.center1, mover.center2), radius);
        b3Vec3 boundsCenter = b3MulSV(0.5f, b3Add(boundsMin, boundsMax));
        b3Vec3 boundsExtent = b3Sub(boundsMax, boundsCenter);
        int minRow = (int) Math.floor(boundsMin.z / shape.scale.z);
        int maxRow = (int) Math.floor(boundsMax.z / shape.scale.z);
        int minColumn = (int) Math.floor(boundsMin.x / shape.scale.x);
        int maxColumn = (int) Math.floor(boundsMax.x / shape.scale.x);
        int planeCount = 0;
        for (int row = minRow; row <= maxRow; ++row) {
            if (row < 0 || shape.rowCount - 1 <= row) {
                continue;
            }
            for (int column = minColumn; column <= maxColumn; ++column) {
                if (column < 0 || shape.columnCount - 1 <= column || isHole(shape, row, column)) {
                    continue;
                }
                b3Vec3[] c = corners(shape, row, column);
                if (shape.clockwise) {
                    b3Vec3 swap = c[1];
                    c[1] = c[2];
                    c[2] = swap;
                }
                int triangleIndex = 2 * (row * (shape.columnCount - 1) + column);
                int materialIndex = shape.materialIndices[triangleIndex / 2] & 255;
                if (B3MeshPort.testBoundsTriangleOverlap(boundsCenter, boundsExtent, c[0], c[2], c[1])
                        && B3MeshPort.signedVolume(c[0], c[2], c[1], center) >= 0) {
                    input.proxyA = new b3ShapeProxy(new b3Vec3[] { c[0], c[2], c[1] }, 3, 0.0f);
                    cache.count = 0;
                    b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
                    if (output.distance != 0.0f && output.distance <= mover.radius) {
                        planes[planeCount++] = moverPlaneResult(output, mover.radius, triangleIndex,
                                materialIndex);
                        if (planeCount == capacity) {
                            return planeCount;
                        }
                    }
                }
                if (B3MeshPort.testBoundsTriangleOverlap(boundsCenter, boundsExtent, c[2], c[3], c[1])
                        && B3MeshPort.signedVolume(c[3], c[1], c[2], center) >= 0) {
                    input.proxyA = new b3ShapeProxy(new b3Vec3[] { c[3], c[1], c[2] }, 3, 0.0f);
                    cache.count = 0;
                    b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
                    if (output.distance != 0.0f && output.distance <= mover.radius) {
                        planes[planeCount++] = moverPlaneResult(output, mover.radius, triangleIndex + 1,
                                materialIndex);
                        if (planeCount == capacity) {
                            return planeCount;
                        }
                    }
                }
            }
        }
        return planeCount;
    }

    static b3CastOutput rayCastHeightField(b3HeightFieldData heightField, b3RayCastInput input) {
        if (input == null || !b3IsValidRay(input)) {
            throw new IllegalArgumentException("invalid height field ray cast input");
        }
        b3ShapeCastInput shapeInput = new b3ShapeCastInput();
        shapeInput.proxy = new b3ShapeProxy(new b3Vec3[] { input.origin }, 1, 0.0f);
        shapeInput.translation = input.translation;
        shapeInput.maxFraction = input.maxFraction;
        return shapeCastHeightField(heightField, shapeInput);
    }

    static b3CastOutput shapeCastHeightField(b3HeightFieldData hf, b3ShapeCastInput input) {
        if (hf == null || input == null || input.proxy == null || input.translation == null) {
            throw new IllegalArgumentException("complete height field shape cast input is required");
        }
        b3AABB shapeBounds = b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
        b3Vec3 shapeTranslation = input.translation;
        b3Vec3 shapeStart = b3AABB_Center(shapeBounds);
        b3Vec3 shapeDelta = b3MulSV(input.maxFraction, shapeTranslation);
        b3Vec3 shapeEnd = b3Add(shapeStart, shapeDelta);
        b3CastOutput result = new b3CastOutput();
        b3Vec3 shapeExtents = b3AABB_Extents(shapeBounds);
        float marginValue = 0.05f * b3GetLengthUnitsPerMeter();
        b3Vec3 margin = new b3Vec3(marginValue, marginValue, marginValue);
        b3AABB combinedBounds = new b3AABB(
                b3Sub(b3Sub(hf.aabb.lowerBound, shapeExtents), margin),
                b3Add(b3Add(hf.aabb.upperBound, shapeExtents), margin));
        float[] minFraction = new float[1];
        float[] maxFraction = new float[1];
        if (!b3RayCastAABB(combinedBounds, shapeStart, shapeEnd, minFraction, maxFraction)) {
            return result;
        }

        b3Vec3 clampedStart = b3MulAdd(shapeStart, minFraction[0], shapeDelta);
        b3Vec3 clampedDelta = b3MulSV(maxFraction[0] - minFraction[0], shapeDelta);
        b3Vec3 clampedEnd = b3Add(clampedStart, clampedDelta);
        b3Vec3 centerStart = clampedStart.copy();
        b3Vec3 centerEnd = clampedEnd.copy();
        float signX;
        float signZ;
        if (shapeTranslation.x >= 0.0f) {
            clampedStart.x += shapeExtents.x;
            signX = 1.0f;
        } else {
            clampedStart.x -= shapeExtents.x;
            signX = -1.0f;
        }
        if (shapeTranslation.z >= 0.0f) {
            clampedStart.z += shapeExtents.z;
            signZ = 1.0f;
        } else {
            clampedStart.z -= shapeExtents.z;
            signZ = -1.0f;
        }
        clampedEnd = b3Add(clampedStart, clampedDelta);
        int columnStart = (int) Math.floor(clampedStart.x / hf.scale.x);
        int columnEnd = (int) Math.floor(clampedEnd.x / hf.scale.x);
        int rowStart = (int) Math.floor(clampedStart.z / hf.scale.z);
        int rowEnd = (int) Math.floor(clampedEnd.z / hf.scale.z);
        b3Vec3 absoluteDelta = b3Abs(clampedDelta);
        float deltaAlphaX;
        float nextFractionX;
        int deltaColumn;
        if (columnStart < columnEnd) {
            deltaAlphaX = hf.scale.x / absoluteDelta.x;
            nextFractionX = (hf.scale.x * (columnStart + 1) - clampedStart.x) / absoluteDelta.x;
            deltaColumn = 1;
        } else if (columnEnd < columnStart) {
            deltaAlphaX = hf.scale.x / absoluteDelta.x;
            nextFractionX = (clampedStart.x - hf.scale.x * columnStart) / absoluteDelta.x;
            deltaColumn = -1;
        } else {
            deltaAlphaX = 0.0f;
            nextFractionX = Float.MAX_VALUE;
            deltaColumn = 0;
        }
        float deltaAlphaZ;
        float nextFractionZ;
        int deltaRow;
        if (rowStart < rowEnd) {
            deltaAlphaZ = hf.scale.z / absoluteDelta.z;
            nextFractionZ = (hf.scale.z * (rowStart + 1) - clampedStart.z) / absoluteDelta.z;
            deltaRow = 1;
        } else if (rowEnd < rowStart) {
            deltaAlphaZ = hf.scale.z / absoluteDelta.z;
            nextFractionZ = (clampedStart.z - hf.scale.z * rowStart) / absoluteDelta.z;
            deltaRow = -1;
        } else {
            deltaAlphaZ = 0.0f;
            nextFractionZ = Float.MAX_VALUE;
            deltaRow = 0;
        }
        int boxColumnHead = columnStart;
        int boxRowHead = rowStart;
        int boxColumnTail = (int) Math.floor(
                (clampedStart.x - 2.0f * signX * shapeExtents.x) / hf.scale.x);
        int boxRowTail = (int) Math.floor(
                (clampedStart.z - 2.0f * signZ * shapeExtents.z) / hf.scale.z);
        float bestFraction = input.maxFraction;
        float gridFractionScale = input.maxFraction * (maxFraction[0] - minFraction[0]);
        float gridFractionOffset = input.maxFraction * minFraction[0];
        b3ShapeCastPairInput pairInput = new b3ShapeCastPairInput();
        pairInput.proxyB = input.proxy;
        pairInput.transform = b3Transform_identity.copy();
        pairInput.translationB = input.translation;
        pairInput.canEncroach = input.canEncroach;
        b3AABB castBounds = new b3AABB(
                b3Sub(b3Min(centerStart, centerEnd), shapeExtents),
                b3Add(b3Max(centerStart, centerEnd), shapeExtents));
        boolean rayCast = input.proxy.count == 1 && input.proxy.radius == 0.0f;

        while (true) {
            int column1 = b3MinInt(boxColumnTail, boxColumnHead);
            int column2 = b3MaxInt(boxColumnTail, boxColumnHead);
            int row1 = b3MinInt(boxRowTail, boxRowHead);
            int row2 = b3MaxInt(boxRowTail, boxRowHead);
            for (int row = row1; row <= row2; ++row) {
                if (row < 0 || hf.rowCount - 1 <= row) {
                    continue;
                }
                for (int column = column1; column <= column2; ++column) {
                    if (column < 0 || hf.columnCount - 1 <= column || isHole(hf, row, column)) {
                        continue;
                    }
                    int cellIndex = row * (hf.columnCount - 1) + column;
                    int material = hf.materialIndices[cellIndex] & 0xFF;
                    b3Vec3[] c = corners(hf, row, column);
                    b3AABB bounds = new b3AABB(b3Min(b3Min(c[0], c[1]), b3Min(c[2], c[3])),
                            b3Max(b3Max(c[0], c[1]), b3Max(c[2], c[3])));
                    if (!b3AABB_Overlaps(castBounds, bounds)) {
                        continue;
                    }
                    int triangle1 = 2 * cellIndex;
                    int triangle2 = triangle1 + 1;
                    if (rayCast) {
                        b3Vec3 v2 = hf.clockwise ? c[1] : c[2];
                        b3Vec3 v3 = hf.clockwise ? c[2] : c[1];
                        float alpha = B3MeshPort.intersectRayTriangle(shapeStart, shapeTranslation, c[0], v2,
                                v3);
                        if (alpha < bestFraction) {
                            b3Vec3 edge1 = b3Sub(c[2], c[0]);
                            b3Vec3 edge2 = b3Sub(c[1], c[0]);
                            b3Vec3 normal = hf.clockwise ? b3Cross(edge2, edge1) : b3Cross(edge1, edge2);
                            result.point = b3MulAdd(shapeStart, alpha, shapeTranslation);
                            result.normal = b3Normalize(normal);
                            result.fraction = alpha;
                            result.triangleIndex = triangle1;
                            result.materialIndex = material;
                            result.hit = true;
                            bestFraction = alpha;
                        }
                        v2 = hf.clockwise ? c[2] : c[1];
                        v3 = hf.clockwise ? c[1] : c[2];
                        alpha = B3MeshPort.intersectRayTriangle(shapeStart, shapeTranslation, c[3], v2, v3);
                        if (alpha < bestFraction) {
                            b3Vec3 edge1 = b3Sub(c[3], c[2]);
                            b3Vec3 edge2 = b3Sub(c[1], c[2]);
                            b3Vec3 normal = hf.clockwise ? b3Cross(edge2, edge1) : b3Cross(edge1, edge2);
                            result.point = b3MulAdd(shapeStart, alpha, shapeTranslation);
                            result.normal = b3Normalize(normal);
                            result.fraction = alpha;
                            result.triangleIndex = triangle2;
                            result.materialIndex = material;
                            result.hit = true;
                            bestFraction = alpha;
                        }
                    } else {
                        b3Vec3 point12 = hf.clockwise ? c[2] : c[1];
                        b3Vec3 point21 = hf.clockwise ? c[1] : c[2];
                        if (B3MeshPort.signedVolume(c[0], point21, point12, shapeStart) >= 0) {
                            pairInput.proxyA = new b3ShapeProxy(new b3Vec3[] {
                                    new b3Vec3(), b3Sub(point21, c[0]), b3Sub(point12, c[0]) }, 3, 0);
                            pairInput.maxFraction = bestFraction;
                            pairInput.transform.p = b3Neg(c[0]);
                            b3CastOutput output = b3ShapeCast(pairInput);
                            if (output.hit) {
                                bestFraction = output.fraction;
                                result = output;
                                result.point = b3Add(result.point, c[0]);
                                result.triangleIndex = triangle1;
                                result.materialIndex = material;
                            }
                        }
                        if (B3MeshPort.signedVolume(point21, c[3], point12, shapeStart) >= 0) {
                            pairInput.proxyA = new b3ShapeProxy(new b3Vec3[] {
                                    new b3Vec3(), b3Sub(c[3], point21), b3Sub(point12, point21) }, 3, 0);
                            pairInput.maxFraction = bestFraction;
                            pairInput.transform.p = b3Neg(point21);
                            b3CastOutput output = b3ShapeCast(pairInput);
                            if (output.hit) {
                                bestFraction = output.fraction;
                                result = output;
                                result.point = b3Add(result.point, point21);
                                result.triangleIndex = triangle2;
                                result.materialIndex = material;
                            }
                        }
                    }
                }
            }
            float inputFractionX = nextFractionX == Float.MAX_VALUE ? Float.MAX_VALUE
                    : gridFractionOffset + nextFractionX * gridFractionScale;
            float inputFractionZ = nextFractionZ == Float.MAX_VALUE ? Float.MAX_VALUE
                    : gridFractionOffset + nextFractionZ * gridFractionScale;
            if (inputFractionX > bestFraction && inputFractionZ > bestFraction) {
                break;
            }
            if (nextFractionX <= nextFractionZ) {
                if (boxColumnHead == columnEnd) {
                    break;
                }
                boxColumnHead += deltaColumn;
                boxColumnTail = boxColumnHead;
                if (shapeExtents.z == 0.0f) {
                    boxRowTail = boxRowHead;
                } else {
                    float rowIntercept = clampedStart.z + nextFractionX * clampedDelta.z;
                    boxRowTail = (int) Math.floor(
                            (rowIntercept - 2.0f * signZ * shapeExtents.z) / hf.scale.z);
                }
                nextFractionX += deltaAlphaX;
            } else {
                if (boxRowHead == rowEnd) {
                    break;
                }
                boxRowHead += deltaRow;
                boxRowTail = boxRowHead;
                if (shapeExtents.x == 0.0f) {
                    boxColumnTail = boxColumnHead;
                } else {
                    float columnIntercept = clampedStart.x + nextFractionZ * clampedDelta.x;
                    boxColumnTail = (int) Math.floor(
                            (columnIntercept - 2.0f * signX * shapeExtents.x) / hf.scale.x);
                }
                nextFractionZ += deltaAlphaZ;
            }
        }
        return result;
    }

    static void dumpHeightData(b3HeightFieldDef data, String fileName) {
        if (data == null || fileName == null || data.heights == null || data.materialIndices == null) {
            return;
        }
        int heightCount = data.countX * data.countZ;
        int materialCount = (data.countX - 1) * (data.countZ - 1);
        if (heightCount < 0 || materialCount < 0 || heightCount > data.heights.length
                || materialCount > data.materialIndices.length) {
            return;
        }
        StringBuilder text = new StringBuilder();
        text.append(data.countX).append(' ').append(data.countZ).append('\n');
        text.append(formatFloat(data.scale.x)).append(' ').append(formatFloat(data.scale.y)).append(' ')
                .append(formatFloat(data.scale.z)).append('\n');
        text.append(formatFloat(data.globalMinimumHeight)).append(' ')
                .append(formatFloat(data.globalMaximumHeight)).append('\n');
        text.append(data.clockwiseWinding ? 1 : 0).append('\n');
        for (int i = 0; i < heightCount; ++i) {
            text.append(formatFloat(data.heights[i])).append('\n');
        }
        for (int i = 0; i < materialCount; ++i) {
            text.append(data.materialIndices[i] & 0xFF).append('\n');
        }
        try {
            Files.writeString(Path.of(fileName), text.toString());
        } catch (IOException ignored) {
            // The native API silently returns when the output file cannot be opened.
        }
    }

    static b3HeightFieldData loadHeightField(String fileName) {
        if (fileName == null) {
            return null;
        }
        try (Scanner scanner = new Scanner(Path.of(fileName))) {
            scanner.useLocale(Locale.ROOT);
            b3HeightFieldDef data = new b3HeightFieldDef();
            if (!scanner.hasNextInt()) {
                return null;
            }
            data.countX = scanner.nextInt();
            if (!scanner.hasNextInt()) {
                return null;
            }
            data.countZ = scanner.nextInt();
            if (!scanner.hasNextFloat()) {
                return null;
            }
            data.scale.x = scanner.nextFloat();
            if (!scanner.hasNextFloat()) {
                return null;
            }
            data.scale.y = scanner.nextFloat();
            if (!scanner.hasNextFloat()) {
                return null;
            }
            data.scale.z = scanner.nextFloat();
            if (!scanner.hasNextFloat()) {
                return null;
            }
            data.globalMinimumHeight = scanner.nextFloat();
            if (!scanner.hasNextFloat()) {
                return null;
            }
            data.globalMaximumHeight = scanner.nextFloat();
            if (!scanner.hasNextInt()) {
                return null;
            }
            data.clockwiseWinding = scanner.nextInt() != 0;
            long heightCountLong = (long) data.countX * data.countZ;
            long materialCountLong = (long) (data.countX - 1) * (data.countZ - 1);
            if (heightCountLong < 0 || heightCountLong > Integer.MAX_VALUE
                    || materialCountLong < 0 || materialCountLong > Integer.MAX_VALUE) {
                return null;
            }
            data.heights = new float[(int) heightCountLong];
            for (int i = 0; i < data.heights.length; ++i) {
                if (!scanner.hasNextFloat()) {
                    return null;
                }
                data.heights[i] = scanner.nextFloat();
            }
            data.materialIndices = new byte[(int) materialCountLong];
            for (int i = 0; i < data.materialIndices.length; ++i) {
                if (!scanner.hasNextInt()) {
                    return null;
                }
                data.materialIndices[i] = (byte) scanner.nextInt();
            }
            return createHeightField(data);
        } catch (IOException | RuntimeException ignored) {
            return null;
        }
    }

    private static String formatFloat(float value) {
        return String.format(Locale.ROOT, "%.9f", value);
    }

    private static b3PlaneResult moverPlaneResult(b3DistanceOutput output, float radius, int triangle,
            int material) {
        b3PlaneResult result = planeResult(output, radius);
        result.triangleIndex = triangle;
        result.materialIndex = material;
        return result;
    }

    private static b3PlaneResult planeResult(b3DistanceOutput output, float radius) {
        b3PlaneResult result = new b3PlaneResult();
        result.plane = new b3Plane(output.normal, radius - output.distance);
        result.point = output.pointA.copy();
        return result;
    }

    private static void buildFlags(b3HeightFieldData hf, float[] heights) {
        int rows = hf.rowCount;
        int columns = hf.columnCount;
        for (int row = 0; row < rows - 1; ++row) {
            for (int column = 0; column < columns - 1; ++column) {
                int cell = row * (columns - 1) + column;
                if ((hf.materialIndices[cell] & 0xFF) == B3_HEIGHT_FIELD_HOLE) {
                    continue;
                }
                CellTriangles current = cellTriangles(hf, heights, row, column);
                int flags0 = 0;
                int flags1 = 0;
                int diagonal = classify(current.planes[0], current.planes[1], current.vertices[1][0], 1);
                flags0 |= diagonal;
                flags1 |= diagonal;
                if (row > 0 && !isHole(hf, row - 1, column)) {
                    CellTriangles top = cellTriangles(hf, heights, row - 1, column);
                    flags0 |= classify(current.planes[0], top.planes[1], top.vertices[1][1], 2);
                }
                if (row + 1 < rows - 1 && !isHole(hf, row + 1, column)) {
                    CellTriangles bottom = cellTriangles(hf, heights, row + 1, column);
                    flags1 |= classify(current.planes[1], bottom.planes[0], bottom.vertices[0][1], 2);
                }
                if (column > 0 && !isHole(hf, row, column - 1)) {
                    CellTriangles left = cellTriangles(hf, heights, row, column - 1);
                    flags0 |= classify(current.planes[0], left.planes[1], left.vertices[1][2], 0);
                }
                if (column + 1 < columns - 1 && !isHole(hf, row, column + 1)) {
                    CellTriangles right = cellTriangles(hf, heights, row, column + 1);
                    flags1 |= classify(current.planes[1], right.planes[0], right.vertices[0][2], 0);
                }
                hf.flags[2 * cell] = (byte) flags0;
                hf.flags[2 * cell + 1] = (byte) flags1;
            }
        }
    }

    private static int classify(b3Plane plane, b3Plane adjacentPlane, b3Vec3 oppositeVertex, int edge) {
        float separation = b3PlaneSeparation(plane, oppositeVertex);
        float cosine = b3Dot(plane.normal, adjacentPlane.normal);
        int flags = 0;
        if (separation > 0.0f || cosine > 0.9962f) {
            flags |= b3_concaveEdge1 << edge;
        }
        if (separation < 0.0f || cosine > 0.9962f) {
            flags |= b3_inverseConcaveEdge1 << edge;
        }
        return flags;
    }

    private static CellTriangles cellTriangles(b3HeightFieldData hf, float[] heights, int row, int column) {
        int index11 = row * hf.columnCount + column;
        int index12 = index11 + 1;
        int index21 = (row + 1) * hf.columnCount + column;
        int index22 = index21 + 1;
        b3Vec3 v11 = b3Mul(hf.scale, new b3Vec3(column, heights[index11], row));
        b3Vec3 v12 = b3Mul(hf.scale, new b3Vec3(column + 1, heights[index12], row));
        b3Vec3 v21 = b3Mul(hf.scale, new b3Vec3(column, heights[index21], row + 1));
        b3Vec3 v22 = b3Mul(hf.scale, new b3Vec3(column + 1, heights[index22], row + 1));
        CellTriangles result = new CellTriangles();
        result.vertices[0][0] = v11;
        result.vertices[0][1] = v21;
        result.vertices[0][2] = v12;
        result.vertices[1][0] = v22;
        result.vertices[1][1] = v12;
        result.vertices[1][2] = v21;
        result.planes[0] = b3MakePlaneFromPoints(v11, v21, v12);
        result.planes[1] = b3MakePlaneFromPoints(v22, v12, v21);
        return result;
    }

    private static b3Vec3[] corners(b3HeightFieldData hf, int row, int column) {
        int index11 = row * hf.columnCount + column;
        int index12 = index11 + 1;
        int index21 = (row + 1) * hf.columnCount + column;
        int index22 = index21 + 1;
        return new b3Vec3[] {
                point(hf, column, row, index11), point(hf, column + 1, row, index12),
                point(hf, column, row + 1, index21), point(hf, column + 1, row + 1, index22)
        };
    }

    private static b3Vec3 point(b3HeightFieldData hf, int column, int row, int index) {
        float height = hf.minHeight + hf.heightScale * hf.compressedHeights[index];
        return b3Mul(hf.scale, new b3Vec3(column, height, row));
    }

    private static boolean isHole(b3HeightFieldData hf, int row, int column) {
        int cell = row * (hf.columnCount - 1) + column;
        return (hf.materialIndices[cell] & 0xFF) == B3_HEIGHT_FIELD_HOLE;
    }

    private static b3HeightFieldDef definition(int rows, int columns, b3Vec3 scale,
            float[] heights, byte[] materials) {
        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = heights;
        def.materialIndices = materials;
        def.scale = scale.copy();
        def.countX = columns;
        def.countZ = rows;
        def.globalMinimumHeight = -256.0f;
        def.globalMaximumHeight = 256.0f;
        return def;
    }

    private static byte[] materials(int rows, int columns, boolean makeHoles) {
        byte[] materials = new byte[(rows - 1) * (columns - 1)];
        if (makeHoles) {
            for (int i = 1; i < materials.length; ++i) {
                if (i % 16 == 0) {
                    materials[i] = (byte) B3_HEIGHT_FIELD_HOLE;
                }
            }
        }
        return materials;
    }

    private static long computeHash(b3HeightFieldData hf) {
        byte[] data = serialize(hf, true);
        if (hf.version == B3HeightFieldFormat.VERSION || hf.version == B3HeightFieldFormat.CURRENT) {
            return b3Hash64NonZero(data, data.length);
        }
        int hash = b3Hash(B3_HASH_INIT, data, data.length);
        return Integer.toUnsignedLong(hash != 0 ? hash : 1);
    }

    static byte[] serialize(b3HeightFieldData hf, boolean clearHash) {
        if (hf.version == B3HeightFieldFormat.VERSION || hf.version == B3HeightFieldFormat.CURRENT) {
            return B3HeightFieldFormat.write(hf, clearHash);
        }
        ByteBuffer bytes = ByteBuffer.allocate(hf.byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, hf.version);
        bytes.putInt(8, hf.byteCount);
        bytes.putInt(12, clearHash ? 0 : (int) hf.hash);
        putVec(bytes, 16, hf.aabb.lowerBound);
        putVec(bytes, 28, hf.aabb.upperBound);
        bytes.putFloat(40, hf.minHeight);
        bytes.putFloat(44, hf.maxHeight);
        bytes.putFloat(48, hf.heightScale);
        putVec(bytes, 52, hf.scale);
        bytes.putInt(64, hf.columnCount);
        bytes.putInt(68, hf.rowCount);
        bytes.putInt(72, hf.heightsOffset);
        bytes.putInt(76, hf.materialOffset);
        bytes.putInt(80, hf.flagsOffset);
        bytes.put(84, (byte) (hf.clockwise ? 1 : 0));
        for (int i = 0; i < hf.compressedHeights.length; ++i) {
            bytes.putChar(hf.heightsOffset + 2 * i, hf.compressedHeights[i]);
        }
        for (int i = 0; i < hf.materialIndices.length; ++i) {
            bytes.put(hf.materialOffset + i, hf.materialIndices[i]);
        }
        for (int i = 0; i < hf.flags.length; ++i) {
            bytes.put(hf.flagsOffset + i, hf.flags[i]);
        }
        return bytes.array();
    }

    static b3HeightFieldData convertFromBytes(byte[] raw) {
        if (raw == null) {
            return null;
        }
        try {
            return B3HeightFieldFormat.read(raw);
        } catch (IllegalArgumentException | IndexOutOfBoundsException malformed) {
            return null;
        }
    }

    private static b3Vec3 getVec(ByteBuffer bytes, int offset) {
        return new b3Vec3(bytes.getFloat(offset), bytes.getFloat(offset + 4), bytes.getFloat(offset + 8));
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static int align8(int value) {
        return (value + 7) & ~7;
    }
}
