package org.box3d4j;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.InvalidPathException;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.IntFunction;

/**
 * C-style Box3D functions and constants.
 */
public final class B3 {
    public static final float B3_PI = 3.14159265359f;
    public static final float B3_DEG_TO_RAD = 0.01745329251f;
    public static final float B3_RAD_TO_DEG = 57.2957795131f;
    public static final float B3_MIN_SCALE = 0.01f;
    public static final int B3_HASH_INIT = 5381;
    public static final int B3_MAX_WORKERS = 32;
    public static final int B3_MAX_TASKS = 256;
    public static final int B3_GRAPH_COLOR_COUNT = 24;
    /**
     * Legacy upstream allocation/stress-test hint. The Java registry grows beyond this value.
     *
     * @deprecated This is not the Java registry's supported world-ID limit; use {@link #B3_MAX_WORLD_IDS}.
     */
    @Deprecated
    public static final int B3_MAX_WORLDS = 128;
    /**
     * Nonzero unsigned 16-bit world indices represent at most this many simultaneous slots.
     */
    public static final int B3_MAX_WORLD_IDS = 0xFFFF;
    public static final int B3_BODY_NAME_LENGTH = 18;
    public static final int B3_SECRET_COOKIE = 1152023;
    public static final int B3_MAX_MANIFOLD_POINTS = 4;
    public static final int B3_MAX_SHAPE_CAST_POINTS = 128;
    public static final int B3_MAX_HULL_VERTICES = 128;
    public static final int B3_MAX_HULL_FACES = 128;
    public static final int B3_MAX_HULL_EDGES = 128;
    public static final int B3_MAX_RESTITUTION_ITERATIONS = 63;
    public static final int B3_GYROSCOPIC_ITERATIONS = 1;
    public static final int B3_MAX_MESH_CONTACT_TRIANGLES = 512;
    public static final float B3_PARALLEL_EDGE_TOL = 0.005f;
    public static final int B3_HULL_LIMIT = B3_MAX_HULL_VERTICES;
    public static final int B3_NULL_INDEX = -1;
    public static final int B3_HEIGHT_FIELD_HOLE = 0xFF;
    public static final long B3_HEIGHT_FIELD_VERSION = 0x8e41e5fb084848f8L;
    public static final long B3_DYNAMIC_TREE_VERSION = 0x1d6f4c2a73b80e91L;
    public static final long B3_DEFAULT_CATEGORY_BITS = -1L;
    public static final long B3_DEFAULT_MASK_BITS = -1L;
    public static final int b3_allocatedNode = 0x0001;
    public static final int b3_enlargedNode = 0x0002;
    public static final int b3_leafNode = 0x0004;
    public static final long B3_HULL_VERSION = 0x6b1e39d4a87c25f3L;
    public static final long B3_MESH_VERSION = 0xaaab9a00f1a8aaf7L;
    public static final int B3_MAX_COMPOUND_MESH_MATERIALS = 256;
    public static final long B3_COMPOUND_VERSION = 0x9e4b17d3a25c68f1L ^ B3_MESH_VERSION ^ B3_HULL_VERSION;
    public static final int b3_capsuleShape = 0;
    public static final int b3_compoundShape = 1;
    public static final int b3_heightShape = 2;
    public static final int b3_hullShape = 3;
    public static final int b3_meshShape = 4;
    public static final int b3_sphereShape = 5;
    public static final int b3_shapeTypeCount = 6;
    public static final int b3_recQueryOverlapAABB = 0;
    public static final int b3_recQueryOverlapShape = 1;
    public static final int b3_recQueryCastRay = 2;
    public static final int b3_recQueryCastShape = 3;
    public static final int b3_recQueryCastRayClosest = 4;
    public static final int b3_recQueryCastMover = 5;
    public static final int b3_recQueryCollideMover = 6;
    public static final int b3_staticBody = 0;
    public static final int b3_kinematicBody = 1;
    public static final int b3_dynamicBody = 2;
    public static final int b3_bodyTypeCount = 3;
    public static final int b3_taskPairs = 0;
    public static final int b3_taskCollide = 1;
    public static final int b3_taskTreeRebuild = 2;
    public static final int b3_taskIslandSplit = 3;
    public static final int b3_taskSolver = 4;
    public static final int b3_taskFinalize = 5;
    public static final int b3_taskContinuous = 6;
    public static final int b3_taskSensors = 7;
    public static final int b3_taskTypeCount = 8;
    private static final String[] TASK_NAMES = {
            "pairs", "collide", "tree", "split", "solve", "finalize", "continuous", "sensors"
    };

    public static final int b3_parallelJoint = 0;
    public static final int b3_distanceJoint = 1;
    public static final int b3_filterJoint = 2;
    public static final int b3_motorJoint = 3;
    public static final int b3_prismaticJoint = 4;
    public static final int b3_revoluteJoint = 5;
    public static final int b3_sphericalJoint = 6;
    public static final int b3_weldJoint = 7;
    public static final int b3_wheelJoint = 8;
    public static final int b3_moverJoint = 9;
    public static final int b3_pogoJoint = 10;
    public static final int b3_motionLockJoint = 11;
    public static final int b3_tireJoint = 12;
    public static final int B3_SHAPE_POWER = 22;
    public static final int B3_CHILD_POWER = 64 - 2 * B3_SHAPE_POWER;
    public static final int B3_MAX_SHAPES = 1 << B3_SHAPE_POWER;
    public static final int B3_MAX_CHILD_SHAPES = 1 << B3_CHILD_POWER;
    public static final int b3_toiStateUnknown = 0;
    public static final int b3_toiStateFailed = 1;
    public static final int b3_toiStateOverlapped = 2;
    public static final int b3_toiStateHit = 3;
    public static final int b3_toiStateSeparated = 4;
    public static final int b3_featureShapeA = 0;
    public static final int b3_featureShapeB = 1;
    public static final int b3_invalidAxis = 0;
    public static final int b3_backsideAxis = 1;
    public static final int b3_faceAxisA = 2;
    public static final int b3_faceAxisB = 3;
    public static final int b3_edgePairAxis = 4;
    public static final int b3_closestPointsAxis = 5;
    public static final int b3_manualFaceAxisA = 6;
    public static final int b3_manualFaceAxisB = 7;
    public static final int b3_manualEdgePairAxis = 8;
    public static final int b3_featureNone = 0;
    public static final int b3_featureTriangleFace = 1;
    public static final int b3_featureHullFace = 2;
    public static final int b3_featureEdge1 = 3;
    public static final int b3_featureEdge2 = 4;
    public static final int b3_featureEdge3 = 5;
    public static final int b3_featureVertex1 = 6;
    public static final int b3_featureVertex2 = 7;
    public static final int b3_featureVertex3 = 8;
    public static final byte B3_BOUNDARY_EDGE_ANGLE = -128;
    public static final int B3_MAX_MANIFOLDS = 8;
    public static final int b3_meshContactHullFace = 1;
    public static final int b3_meshContactSnapped = 2;
    public static final int b3_meshContactDeep = 4;
    public static final int b3_flatVertex = 0x01;
    public static final int b3_concaveVertex = 0x02;
    public static final int b3_concaveEdge1 = 0x01;
    public static final int b3_concaveEdge2 = 0x02;
    public static final int b3_concaveEdge3 = 0x04;
    public static final int b3_inverseConcaveEdge1 = 0x10;
    public static final int b3_inverseConcaveEdge2 = 0x20;
    public static final int b3_inverseConcaveEdge3 = 0x40;
    public static final int b3_allConcaveEdges = 0x07;
    public static final int b3_flatEdge1 = 0x11;
    public static final int b3_flatEdge2 = 0x22;
    public static final int b3_flatEdge3 = 0x44;
    public static final int b3_allFlatEdges = 0x77;
    public static final int b3_hull2DKeepCollinear = 0x01;
    public static final int b3_hull2DExactMerge = 0x02;
    public static final int b3_hull2DIndexOrder = 0x04;
    public static final int b3_debugMaterialDefault = 0;
    public static final int b3_debugMaterialMatte = 1;
    public static final int b3_debugMaterialSoft = 2;
    public static final int b3_debugMaterialDead = 3;
    public static final int b3_debugMaterialGlossy = 4;
    public static final int b3_debugMaterialMetallic = 5;
    public static final int b3_colorAliceBlue = 0xF0F8FF;
    public static final int b3_colorAntiqueWhite = 0xFAEBD7;
    public static final int b3_colorAqua = 0x00FFFF;
    public static final int b3_colorAquamarine = 0x7FFFD4;
    public static final int b3_colorAzure = 0xF0FFFF;
    public static final int b3_colorBeige = 0xF5F5DC;
    public static final int b3_colorBisque = 0xFFE4C4;
    public static final int b3_colorBlack = 0x000000;
    public static final int b3_colorBlanchedAlmond = 0xFFEBCD;
    public static final int b3_colorBlue = 0x0000FF;
    public static final int b3_colorBlueViolet = 0x8A2BE2;
    public static final int b3_colorBrown = 0xA52A2A;
    public static final int b3_colorBurlywood = 0xDEB887;
    public static final int b3_colorCadetBlue = 0x5F9EA0;
    public static final int b3_colorChartreuse = 0x7FFF00;
    public static final int b3_colorChocolate = 0xD2691E;
    public static final int b3_colorCoral = 0xFF7F50;
    public static final int b3_colorCornflowerBlue = 0x6495ED;
    public static final int b3_colorCornsilk = 0xFFF8DC;
    public static final int b3_colorCrimson = 0xDC143C;
    public static final int b3_colorCyan = 0x00FFFF;
    public static final int b3_colorDarkCyan = 0x008B8B;
    public static final int b3_colorDarkBlue = 0x00008B;
    public static final int b3_colorDarkGoldenRod = 0xB8860B;
    public static final int b3_colorDarkGray = 0xA9A9A9;
    public static final int b3_colorDarkGreen = 0x006400;
    public static final int b3_colorDarkKhaki = 0xBDB76B;
    public static final int b3_colorDarkMagenta = 0x8B008B;
    public static final int b3_colorDarkOliveGreen = 0x556B2F;
    public static final int b3_colorDarkOrange = 0xFF8C00;
    public static final int b3_colorDarkOrchid = 0x9932CC;
    public static final int b3_colorDarkRed = 0x8B0000;
    public static final int b3_colorDarkSalmon = 0xE9967A;
    public static final int b3_colorDarkSeaGreen = 0x8FBC8F;
    public static final int b3_colorDarkSlateBlue = 0x483D8B;
    public static final int b3_colorDarkSlateGray = 0x2F4F4F;
    public static final int b3_colorDarkTurquoise = 0x00CED1;
    public static final int b3_colorDarkViolet = 0x9400D3;
    public static final int b3_colorDeepPink = 0xFF1493;
    public static final int b3_colorDeepSkyBlue = 0x00BFFF;
    public static final int b3_colorDimGray = 0x696969;
    public static final int b3_colorFireBrick = 0xB22222;
    public static final int b3_colorFloralWhite = 0xFFFAF0;
    public static final int b3_colorForestGreen = 0x228B22;
    public static final int b3_colorFuchsia = 0xFF00FF;
    public static final int b3_colorGainsboro = 0xDCDCDC;
    public static final int b3_colorGhostWhite = 0xF8F8FF;
    public static final int b3_colorGold = 0xFFD700;
    public static final int b3_colorGoldenRod = 0xDAA520;
    public static final int b3_colorGray = 0x808080;
    public static final int b3_colorGreen = 0x008000;
    public static final int b3_colorGreenYellow = 0xADFF2F;
    public static final int b3_colorHoneyDew = 0xF0FFF0;
    public static final int b3_colorHotPink = 0xFF69B4;
    public static final int b3_colorIndianRed = 0xCD5C5C;
    public static final int b3_colorIndigo = 0x4B0082;
    public static final int b3_colorIvory = 0xFFFFF0;
    public static final int b3_colorKhaki = 0xF0E68C;
    public static final int b3_colorLavender = 0xE6E6FA;
    public static final int b3_colorLavenderBlush = 0xFFF0F5;
    public static final int b3_colorLawnGreen = 0x7CFC00;
    public static final int b3_colorLemonChiffon = 0xFFFACD;
    public static final int b3_colorLightGreen = 0x90EE90;
    public static final int b3_colorLightBlue = 0xADD8E6;
    public static final int b3_colorLightCoral = 0xF08080;
    public static final int b3_colorLightCyan = 0xE0FFFF;
    public static final int b3_colorLightGoldenRodYellow = 0xFAFAD2;
    public static final int b3_colorLightGray = 0xD3D3D3;
    public static final int b3_colorLightPink = 0xFFB6C1;
    public static final int b3_colorLightSalmon = 0xFFA07A;
    public static final int b3_colorLightSeaGreen = 0x20B2AA;
    public static final int b3_colorLightSkyBlue = 0x87CEFA;
    public static final int b3_colorLightSlateGray = 0x778899;
    public static final int b3_colorLightSteelBlue = 0xB0C4DE;
    public static final int b3_colorLightYellow = 0xFFFFE0;
    public static final int b3_colorLime = 0x00FF00;
    public static final int b3_colorLimeGreen = 0x32CD32;
    public static final int b3_colorLinen = 0xFAF0E6;
    public static final int b3_colorMagenta = 0xFF00FF;
    public static final int b3_colorMaroon = 0x800000;
    public static final int b3_colorMediumAquaMarine = 0x66CDAA;
    public static final int b3_colorMediumBlue = 0x0000CD;
    public static final int b3_colorMediumOrchid = 0xBA55D3;
    public static final int b3_colorMediumPurple = 0x9370DB;
    public static final int b3_colorMediumSeaGreen = 0x3CB371;
    public static final int b3_colorMediumSlateBlue = 0x7B68EE;
    public static final int b3_colorMediumSpringGreen = 0x00FA9A;
    public static final int b3_colorMediumTurquoise = 0x48D1CC;
    public static final int b3_colorMediumVioletRed = 0xC71585;
    public static final int b3_colorMidnightBlue = 0x191970;
    public static final int b3_colorMintCream = 0xF5FFFA;
    public static final int b3_colorMistyRose = 0xFFE4E1;
    public static final int b3_colorMoccasin = 0xFFE4B5;
    public static final int b3_colorNavajoWhite = 0xFFDEAD;
    public static final int b3_colorNavy = 0x000080;
    public static final int b3_colorOldLace = 0xFDF5E6;
    public static final int b3_colorOlive = 0x808000;
    public static final int b3_colorOliveDrab = 0x6B8E23;
    public static final int b3_colorOrange = 0xFFA500;
    public static final int b3_colorOrangeRed = 0xFF4500;
    public static final int b3_colorOrchid = 0xDA70D6;
    public static final int b3_colorPaleGoldenRod = 0xEEE8AA;
    public static final int b3_colorPaleGreen = 0x98FB98;
    public static final int b3_colorPaleTurquoise = 0xAFEEEE;
    public static final int b3_colorPaleVioletRed = 0xDB7093;
    public static final int b3_colorPapayaWhip = 0xFFEFD5;
    public static final int b3_colorPeachPuff = 0xFFDAB9;
    public static final int b3_colorPeru = 0xCD853F;
    public static final int b3_colorPink = 0xFFC0CB;
    public static final int b3_colorPlum = 0xDDA0DD;
    public static final int b3_colorPowderBlue = 0xB0E0E6;
    public static final int b3_colorPurple = 0x800080;
    public static final int b3_colorRebeccaPurple = 0x663399;
    public static final int b3_colorRed = 0xFF0000;
    public static final int b3_colorRosyBrown = 0xBC8F8F;
    public static final int b3_colorRoyalBlue = 0x4169E1;
    public static final int b3_colorSaddleBrown = 0x8B4513;
    public static final int b3_colorSalmon = 0xFA8072;
    public static final int b3_colorSandyBrown = 0xF4A460;
    public static final int b3_colorSeaGreen = 0x2E8B57;
    public static final int b3_colorSeaShell = 0xFFF5EE;
    public static final int b3_colorSienna = 0xA0522D;
    public static final int b3_colorSlateGray = 0x708090;
    public static final int b3_colorSilver = 0xC0C0C0;
    public static final int b3_colorSkyBlue = 0x87CEEB;
    public static final int b3_colorSlateBlue = 0x6A5ACD;
    public static final int b3_colorSnow = 0xFFFAFA;
    public static final int b3_colorSteelBlue = 0x4682B4;
    public static final int b3_colorSpringGreen = 0x00FF7F;
    public static final int b3_colorTan = 0xD2B48C;
    public static final int b3_colorTeal = 0x008080;
    public static final int b3_colorThistle = 0xD8BFD8;
    public static final int b3_colorTurquoise = 0x40E0D0;
    public static final int b3_colorTomato = 0xFF6347;
    public static final int b3_colorDodgerBlue = 0x1E90FF;
    public static final int b3_colorViolet = 0xEE82EE;
    public static final int b3_colorWheat = 0xF5DEB3;
    public static final int b3_colorWhite = 0xFFFFFF;
    public static final int b3_colorWhiteSmoke = 0xF5F5F5;
    public static final int b3_colorYellow = 0xFFFF00;
    public static final int b3_colorYellowGreen = 0x9ACD32;
    public static final int b3_colorBox2DRed = 0xDC3132;
    public static final int b3_colorBox2DBlue = 0x30AEBF;
    public static final int b3_colorBox2DGreen = 0x8CC924;
    public static final int b3_colorBox2DYellow = 0xFFEE8C;

    public static final b3Vec3 b3Vec3_zero = new b3Vec3();
    public static final b3Vec3 b3Vec3_one = new b3Vec3(1.0f, 1.0f, 1.0f);
    public static final b3Vec3 b3Vec3_axisX = new b3Vec3(1.0f, 0.0f, 0.0f);
    public static final b3Vec3 b3Vec3_axisY = new b3Vec3(0.0f, 1.0f, 0.0f);
    public static final b3Vec3 b3Vec3_axisZ = new b3Vec3(0.0f, 0.0f, 1.0f);
    public static final b3Quat b3Quat_identity = new b3Quat(0.0f, 0.0f, 0.0f, 1.0f);
    public static final b3Transform b3Transform_identity = new b3Transform(b3Vec3_zero, b3Quat_identity);
    public static final b3Matrix3 b3Mat3_zero = new b3Matrix3();
    public static final b3Matrix3 b3Mat3_identity = new b3Matrix3(b3Vec3_axisX, b3Vec3_axisY, b3Vec3_axisZ);
    public static final b3Pos b3Pos_zero = new b3Pos();
    public static final b3WorldTransform b3WorldTransform_identity = new b3WorldTransform(b3Pos_zero,
            b3Quat_identity);
    public static final b3WorldId b3_nullWorldId = new b3WorldId();
    public static final b3BodyId b3_nullBodyId = new b3BodyId();
    public static final b3ShapeId b3_nullShapeId = new b3ShapeId();
    public static final b3JointId b3_nullJointId = new b3JointId();
    public static final b3ContactId b3_nullContactId = new b3ContactId();

    private static final AtomicLong BYTE_COUNT = new AtomicLong();
    private static volatile b3AllocFcn allocator = B3::allocateAlignedBuffer;
    private static volatile b3FreeFcn freeFcn = (java.nio.ByteBuffer memory) -> {
    };
    private static volatile b3AssertFcn assertHandler = (String condition, String fileName,
            int lineNumber) -> {
        System.err.printf("BOX3D ASSERTION: %s, %s, line %d%n", condition, fileName, lineNumber);
        return 1;
    };
    private static volatile b3LogFcn logHandler = (String message) -> System.out.println("Box3D: " + message);
    private static volatile float lengthUnitsPerMeter = 1.0f;
    private static volatile float stallThreshold = Float.MAX_VALUE;

    private B3() {
    }

    public static void b3SetAllocator(B3Allocator value) {
        allocator = Objects.requireNonNull(value, "allocator");
        freeFcn = (java.nio.ByteBuffer memory) -> {
        };
    }

    public static void b3SetAllocator(IntFunction<ByteBuffer> value) {
        Objects.requireNonNull(value, "allocator");
        b3SetAllocator((int size, int alignment) -> value.apply(size));
    }

    /**
     * Overrides Box3D's allocation and release callbacks.
     *
     * @param allocFcn allocation callback, or {@code null} for the default
     * @param releaseFcn release callback, or {@code null} for a no-op
     */
    public static void b3SetAllocator(b3AllocFcn allocFcn, b3FreeFcn releaseFcn) {
        allocator = allocFcn != null ? allocFcn : B3::allocateAlignedBuffer;
        freeFcn = releaseFcn != null ? releaseFcn : (java.nio.ByteBuffer memory) -> {
        };
    }

    /**
     * Overrides allocation and release with the current sized-free callback.
     * The release size is the request rounded up to the allocator alignment.
     *
     * @param allocFcn allocation callback or {@code null} for the default allocator
     * @param releaseFcn release callback or {@code null} for a no-op
     */
    public static void b3SetAllocator(b3AllocFcn allocFcn, b3SizedFreeFcn releaseFcn) {
        b3SetAllocator(allocFcn, (b3FreeFcn) releaseFcn);
    }

    private static ByteBuffer allocateAlignedBuffer(int size, int alignment) {
        return ByteBuffer.allocateDirect(size + alignment - 1).alignedSlice(alignment);
    }

    public static void b3ResetAllocator() {
        allocator = B3::allocateAlignedBuffer;
        freeFcn = (java.nio.ByteBuffer memory) -> {
        };
    }

    /**
     * Internal-style allocation exposed for allocator parity tests and engine integration.
     *
     * @param size requested byte count
     * @return allocated memory, or {@code null} when {@code size} is zero
     * @throws IllegalArgumentException if the rounded size cannot fit in a Java ByteBuffer
     */
    public static ByteBuffer b3Alloc(int size) {
        if (size == 0) {
            return null;
        }
        if (size < 0 || size > Integer.MAX_VALUE - 31) {
            throw new IllegalArgumentException("aligned allocation size must fit in a Java ByteBuffer");
        }
        BYTE_COUNT.addAndGet(size);
        int alignedSize = ((size - 1) | 0x1F) + 1;
        ByteBuffer memory;
        try {
            memory = allocator.invoke(alignedSize, 32);
        } catch (RuntimeException | Error failure) {
            BYTE_COUNT.addAndGet(-size);
            throw failure;
        }
        if (memory == null || memory.capacity() < alignedSize) {
            BYTE_COUNT.addAndGet(-size);
            throw new IllegalStateException("Box3D allocator returned insufficient memory");
        }
        return memory;
    }

    public static void b3Free(ByteBuffer memory, int size) {
        if (memory != null) {
            long alignedSize = size > 0 ? ((long) (size - 1) | 31L) + 1 : 0;
            freeFcn.invoke(memory, alignedSize);
            BYTE_COUNT.addAndGet(-size);
        }
    }

    /**
     * Returns the total requested bytes held by Box3D allocations.
     * The total may exceed the capacity limit of a single Java ByteBuffer.
     *
     * @return total requested bytes still allocated
     */
    public static long b3GetByteCount() {
        return BYTE_COUNT.get();
    }

    public static void b3SetAssertFcn(b3AssertFcn value) {
        assertHandler = Objects.requireNonNull(value, "assertFcn");
    }

    public static int b3InternalAssert(String condition, String fileName, int lineNumber) {
        return assertHandler.invoke(condition, fileName, lineNumber);
    }

    /**
     * Overrides the warning logger used by Box3D.
     *
     * @param value non-null logging callback
     */
    public static void b3SetLogFcn(b3LogFcn value) {
        logHandler = Objects.requireNonNull(value, "logFcn");
    }

    static void b3Log(String message) {
        logHandler.invoke(message);
    }

    public static int b3GetMaxManifoldPoints() {
        return B3_MAX_MANIFOLD_POINTS;
    }

    /**
     * Reports native Box3D AVX2 kernel availability. This pure Java port returns
     * false. Vector API provider discovery runs independently.
     *
     * @return {@code false} for the pure Java implementation
     */
    public static boolean b3IsAVX2Available() {
        return false;
    }

    public static b3Version b3GetVersion() {
        return new b3Version(0, 2, 0);
    }

    public static boolean b3IsDoublePrecision() {
        return false;
    }

    /**
     * Returns monotonic platform ticks. Java ticks are nanoseconds.
     *
     * @return current monotonic tick value
     */
    public static long b3GetTicks() {
        return System.nanoTime();
    }

    /**
     * Returns elapsed milliseconds since {@code ticks}.
     *
     * @param ticks initial value returned by {@link #b3GetTicks()}
     * @return elapsed milliseconds
     */
    public static float b3GetMilliseconds(long ticks) {
        return (b3GetTicks() - ticks) / 1_000_000.0f;
    }

    /**
     * Returns elapsed milliseconds and replaces {@code ticks[0]} with the current tick value.
     *
     * @param ticks one-element mutable tick holder
     * @return elapsed milliseconds
     */
    public static float b3GetMillisecondsAndReset(long[] ticks) {
        Objects.requireNonNull(ticks, "ticks");
        if (ticks.length == 0) {
            throw new IllegalArgumentException("ticks must contain one value");
        }
        long now = b3GetTicks();
        float milliseconds = (now - ticks[0]) / 1_000_000.0f;
        ticks[0] = now;
        return milliseconds;
    }

    /**
     * Yields execution to another runnable thread.
     */
    public static void b3Yield() {
        Thread.yield();
    }

    /**
     * Sleeps the current thread, retaining its interrupted status if interrupted.
     *
     * @param milliseconds sleep duration in milliseconds
     */
    public static void b3Sleep(int milliseconds) {
        try {
            Thread.sleep(milliseconds);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    /**
     * Writes the first {@code size} bytes, mirroring Box3D's dump-file helper.
     *
     * @param data source bytes
     * @param size number of bytes to write
     * @param fileName output file name
     */
    public static void b3WriteBinaryFile(byte[] data, int size, String fileName) {
        if (data == null || size <= 0 || fileName == null) {
            return;
        }
        if (size > data.length) {
            throw new IllegalArgumentException("size exceeds data length");
        }
        try {
            Files.write(Path.of(fileName), size == data.length ? data : java.util.Arrays.copyOf(data, size));
        } catch (java.io.IOException | InvalidPathException | SecurityException ignored) {
            // The C helper deliberately reports file errors by doing nothing.
        }
    }

    /**
     * Reads {@code prefix + fileName}; returns null and stores zero on failure or an empty file.
     *
     * @param prefix path prefix concatenated directly with the file name
     * @param fileName input file name
     * @param memSize one-element output holder for the byte count
     * @return file contents, or {@code null} on failure or for an empty file
     */
    public static byte[] b3ReadBinaryFile(String prefix, String fileName, int[] memSize) {
        Objects.requireNonNull(memSize, "memSize");
        if (memSize.length == 0) {
            throw new IllegalArgumentException("memSize must contain one value");
        }
        memSize[0] = 0;
        if (prefix == null || fileName == null) {
            return null;
        }
        try {
            byte[] data = Files.readAllBytes(Path.of(prefix + fileName));
            if (data.length == 0) {
                return null;
            }
            memSize[0] = data.length;
            return data;
        } catch (java.io.IOException | InvalidPathException | SecurityException ignored) {
            return null;
        }
    }

    public static void b3SetLengthUnitsPerMeter(float lengthUnits) {
        if (!b3IsValidFloat(lengthUnits) || lengthUnits <= 0.0f) {
            throw new IllegalArgumentException("lengthUnits must be finite and positive");
        }
        lengthUnitsPerMeter = lengthUnits;
    }

    public static float b3GetLengthUnitsPerMeter() {
        return lengthUnitsPerMeter;
    }

    public static float B3_HUGE() {
        return 1.0e5f * lengthUnitsPerMeter;
    }

    public static float B3_LINEAR_SLOP() {
        return 0.005f * lengthUnitsPerMeter;
    }

    public static void b3SetStallThreshold(float seconds) {
        if (!b3IsValidFloat(seconds) || seconds <= 0.0f) {
            throw new IllegalArgumentException("seconds must be finite and positive");
        }
        stallThreshold = seconds;
    }

    public static float b3GetStallThreshold() {
        return stallThreshold;
    }

    /**
     * Computes the final upstream 64-bit content hash, reserving zero for empty handles.
     *
     * @param data input buffer
     * @param count number of bytes to hash from the start of the buffer
     * @return nonzero content hash
     */
    public static long b3Hash64NonZero(byte[] data, int count) {
        return B3Hash64Port.hashNonZero(data, count);
    }

    public static int b3Hash(int hash, byte[] data, int count) {
        if (count < 0 || count > data.length) {
            throw new IllegalArgumentException("invalid byte count");
        }
        int value = hash;
        int i = 0;
        while (i + 8 <= count) {
            int low = (data[i] & 0xFF) | (data[i + 1] & 0xFF) << 8 | (data[i + 2] & 0xFF) << 16
                    | (data[i + 3] & 0xFF) << 24;
            int high = (data[i + 4] & 0xFF) | (data[i + 5] & 0xFF) << 8 | (data[i + 6] & 0xFF) << 16
                    | (data[i + 7] & 0xFF) << 24;
            value = ((value << 5) + value) + low;
            value = ((value << 5) + value) + high;
            i += 8;
        }
        while (i < count) {
            value = ((value << 5) + value) + (data[i] & 0xFF);
            ++i;
        }
        return value;
    }

    public static int b3CLZ32(int value) {
        return Integer.numberOfLeadingZeros(value);
    }

    public static int b3CTZ32(int value) {
        return Integer.numberOfTrailingZeros(value);
    }

    public static int b3CTZ64(long value) {
        return Long.numberOfTrailingZeros(value);
    }

    public static int b3PopCount64(long value) {
        return Long.bitCount(value);
    }

    public static boolean b3IsPowerOf2(int x) {
        return (x & (x - 1)) == 0;
    }

    public static int b3BoundingPowerOf2(int x) {
        return x <= 1 ? 1 : 32 - Integer.numberOfLeadingZeros(x - 1);
    }

    public static int b3RoundUpPowerOf2(int x) {
        return x <= 1 ? 1 : 1 << (32 - Integer.numberOfLeadingZeros(x - 1));
    }

    public static int b3LowerPowerOf2Exponent(int x) {
        if (x <= 0) {
            throw new IllegalArgumentException("x must be positive");
        }
        return 31 - Integer.numberOfLeadingZeros(x);
    }

    public static b3BitSet b3CreateBitSet(int bitCapacity) {
        if (bitCapacity < 0) {
            throw new IllegalArgumentException("bitCapacity must be non-negative");
        }
        b3BitSet bitSet = new b3BitSet();
        bitSet.blockCapacity = (bitCapacity + 63) / 64;
        bitSet.blockCount = 0;
        bitSet.bits = new long[bitSet.blockCapacity];
        bitSet.allocation = b3Alloc(bitSet.blockCapacity * Long.BYTES);
        return bitSet;
    }

    public static void b3DestroyBitSet(b3BitSet bitSet) {
        b3Free(bitSet.allocation, bitSet.blockCapacity * Long.BYTES);
        bitSet.bits = null;
        bitSet.blockCapacity = 0;
        bitSet.blockCount = 0;
        bitSet.allocation = null;
    }

    public static void b3SetBitCountAndClear(b3BitSet bitSet, int bitCount) {
        if (bitCount < 0) {
            throw new IllegalArgumentException("bitCount must be non-negative");
        }
        int blockCount = (bitCount + 63) / 64;
        if (bitSet.blockCapacity < blockCount) {
            b3DestroyBitSet(bitSet);
            int newBitCapacity = bitCount + (bitCount >> 1);
            b3BitSet replacement = b3CreateBitSet(newBitCapacity);
            bitSet.bits = replacement.bits;
            bitSet.blockCapacity = replacement.blockCapacity;
            bitSet.allocation = replacement.allocation;
        }
        bitSet.blockCount = blockCount;
        java.util.Arrays.fill(bitSet.bits, 0, blockCount, 0L);
    }

    public static void b3GrowBitSet(b3BitSet bitSet, int blockCount) {
        if (blockCount <= bitSet.blockCount) {
            throw new IllegalArgumentException("blockCount must grow");
        }
        if (blockCount > bitSet.blockCapacity) {
            int oldCapacity = bitSet.blockCapacity;
            long[] oldBits = bitSet.bits;
            ByteBuffer oldAllocation = bitSet.allocation;
            bitSet.blockCapacity = blockCount + blockCount / 2;
            bitSet.bits = new long[bitSet.blockCapacity];
            bitSet.allocation = b3Alloc(bitSet.blockCapacity * Long.BYTES);
            if (oldBits != null) {
                System.arraycopy(oldBits, 0, bitSet.bits, 0, oldCapacity);
            }
            b3Free(oldAllocation, oldCapacity * Long.BYTES);
        }
        bitSet.blockCount = blockCount;
    }

    public static void b3InPlaceUnion(b3BitSet setA, b3BitSet setB) {
        if (setA.blockCount != setB.blockCount) {
            throw new IllegalArgumentException("block counts must match");
        }
        for (int i = 0; i < setA.blockCount; ++i) {
            setA.bits[i] |= setB.bits[i];
        }
    }

    public static void b3SetBit(b3BitSet bitSet, int bitIndex) {
        int blockIndex = bitIndex >>> 6;
        if (bitIndex < 0 || blockIndex >= bitSet.blockCount) {
            throw new IndexOutOfBoundsException("bitIndex=" + bitIndex);
        }
        bitSet.bits[blockIndex] |= 1L << (bitIndex & 63);
    }

    public static void b3SetBitGrow(b3BitSet bitSet, int bitIndex) {
        if (bitIndex < 0) {
            throw new IndexOutOfBoundsException("bitIndex=" + bitIndex);
        }
        int blockIndex = bitIndex >>> 6;
        if (blockIndex >= bitSet.blockCount) {
            b3GrowBitSet(bitSet, blockIndex + 1);
        }
        bitSet.bits[blockIndex] |= 1L << (bitIndex & 63);
    }

    public static void b3ClearBit(b3BitSet bitSet, int bitIndex) {
        if (bitIndex < 0) {
            return;
        }
        int blockIndex = bitIndex >>> 6;
        if (blockIndex < bitSet.blockCount) {
            bitSet.bits[blockIndex] &= ~(1L << (bitIndex & 63));
        }
    }

    public static boolean b3GetBit(b3BitSet bitSet, int bitIndex) {
        if (bitIndex < 0) {
            return false;
        }
        int blockIndex = bitIndex >>> 6;
        return blockIndex < bitSet.blockCount && (bitSet.bits[blockIndex] & 1L << (bitIndex & 63)) != 0L;
    }

    public static int b3CountSetBits(b3BitSet bitSet) {
        int count = 0;
        for (int i = 0; i < bitSet.blockCount; ++i) {
            count += Long.bitCount(bitSet.bits[i]);
        }
        return count;
    }

    public static int b3GetBitSetBytes(b3BitSet bitSet) {
        return bitSet.blockCapacity * Long.BYTES;
    }

    public static long b3ShapePairKey(int s1, int s2, int childIndex) {
        int low = Math.min(s1, s2);
        int high = Math.max(s1, s2);
        long shapeMask = B3_MAX_SHAPES - 1L;
        long childMask = B3_MAX_CHILD_SHAPES - 1L;
        return ((low & shapeMask) << (64 - B3_SHAPE_POWER))
                | ((high & shapeMask) << (64 - 2 * B3_SHAPE_POWER))
                | (childIndex & childMask);
    }

    public static b3HashSet b3CreateSet(int requestedCapacity) {
        b3HashSet set = new b3HashSet();
        set.capacity = requestedCapacity > 16 ? b3RoundUpPowerOf2(requestedCapacity) : 16;
        set.items = createSetItems(set.capacity);
        set.allocation = b3Alloc(set.capacity * 16);
        return set;
    }

    public static void b3DestroySet(b3HashSet set) {
        b3Free(set.allocation, set.capacity * 16);
        set.items = null;
        set.capacity = 0;
        set.count = 0;
        set.allocation = null;
    }

    public static void b3ClearSet(b3HashSet set) {
        set.count = 0;
        set.items = createSetItems(set.capacity);
    }

    public static boolean b3AddKey(b3HashSet set, long key) {
        requireNonZeroKey(key);
        int hash = b3KeyHash(key);
        int index = b3FindSlot(set, key, hash);
        if (set.items[index].hash != 0) {
            return true;
        }
        if (2 * set.count >= set.capacity) {
            b3GrowTable(set);
        }
        b3AddKeyHaveCapacity(set, key, hash);
        return false;
    }

    public static boolean b3RemoveKey(b3HashSet set, long key) {
        requireNonZeroKey(key);
        int hash = b3KeyHash(key);
        int i = b3FindSlot(set, key, hash);
        if (set.items[i].hash == 0) {
            return false;
        }
        set.items[i] = new b3SetItem();
        set.count -= 1;
        int j = i;
        for (;;) {
            j = (j + 1) & (set.capacity - 1);
            if (set.items[j].hash == 0) {
                break;
            }
            int k = set.items[j].hash & (set.capacity - 1);
            if (i <= j ? i < k && k <= j : i < k || k <= j) {
                continue;
            }
            set.items[i] = set.items[j];
            set.items[j] = new b3SetItem();
            i = j;
        }
        return true;
    }

    public static boolean b3ContainsKey(b3HashSet set, long key) {
        requireNonZeroKey(key);
        return set.items[b3FindSlot(set, key, b3KeyHash(key))].key == key;
    }

    public static int b3GetHashSetBytes(b3HashSet set) {
        return set.capacity * 16;
    }

    public static b3IdPool b3CreateIdPool() {
        b3IdPool pool = new b3IdPool();
        pool.freeArray = new int[32];
        pool.allocation = b3Alloc(32 * Integer.BYTES);
        return pool;
    }

    public static void b3DestroyIdPool(b3IdPool pool) {
        b3Free(pool.allocation, pool.freeArray == null ? 0 : pool.freeArray.length * Integer.BYTES);
        pool.freeArray = null;
        pool.freeCount = 0;
        pool.nextIndex = 0;
        pool.allocation = null;
    }

    public static int b3AllocId(b3IdPool pool) {
        return pool.freeCount > 0 ? pool.freeArray[--pool.freeCount] : pool.nextIndex++;
    }

    public static void b3FreeId(b3IdPool pool, int id) {
        if (id < 0 || id >= pool.nextIndex) {
            throw new IllegalArgumentException("invalid id " + id);
        }
        if (pool.freeCount == pool.freeArray.length) {
            int oldBytes = pool.freeArray.length * Integer.BYTES;
            int[] grown = java.util.Arrays.copyOf(pool.freeArray, 2 * pool.freeArray.length);
            ByteBuffer replacement = b3Alloc(grown.length * Integer.BYTES);
            b3Free(pool.allocation, oldBytes);
            pool.freeArray = grown;
            pool.allocation = replacement;
        }
        pool.freeArray[pool.freeCount++] = id;
    }

    public static int b3GetIdCount(b3IdPool pool) {
        return pool.nextIndex - pool.freeCount;
    }

    public static int b3GetIdCapacity(b3IdPool pool) {
        return pool.nextIndex;
    }

    public static int b3GetIdBytes(b3IdPool pool) {
        return pool.freeArray == null ? 0 : pool.freeArray.length * Integer.BYTES;
    }

    private static b3SetItem[] createSetItems(int count) {
        b3SetItem[] items = new b3SetItem[count];
        for (int i = 0; i < count; ++i) {
            items[i] = new b3SetItem();
        }
        return items;
    }

    private static int b3KeyHash(long key) {
        long hash = key;
        hash ^= hash >>> 33;
        hash *= 0xff51afd7ed558ccdl;
        hash ^= hash >>> 33;
        hash *= 0xc4ceb9fe1a85ec53l;
        hash ^= hash >>> 33;
        return (int) hash;
    }

    private static int b3FindSlot(b3HashSet set, long key, int hash) {
        int index = hash & (set.capacity - 1);
        while (set.items[index].hash != 0 && set.items[index].key != key) {
            index = (index + 1) & (set.capacity - 1);
        }
        return index;
    }

    private static void b3AddKeyHaveCapacity(b3HashSet set, long key, int hash) {
        int index = b3FindSlot(set, key, hash);
        set.items[index].key = key;
        set.items[index].hash = hash;
        set.count += 1;
    }

    private static void b3GrowTable(b3HashSet set) {
        b3SetItem[] oldItems = set.items;
        int oldCapacity = set.capacity;
        ByteBuffer oldAllocation = set.allocation;
        set.capacity *= 2;
        set.items = createSetItems(set.capacity);
        set.allocation = b3Alloc(set.capacity * 16);
        set.count = 0;
        for (b3SetItem item : oldItems) {
            if (item.hash != 0) {
                b3AddKeyHaveCapacity(set, item.key, item.hash);
            }
        }
        b3Free(oldAllocation, oldCapacity * 16);
    }

    private static void requireNonZeroKey(long key) {
        if (key == 0L) {
            throw new IllegalArgumentException("zero is the empty-slot sentinel");
        }
    }

    public static boolean B3_IS_NULL(b3WorldId id) {
        return id.index1 == 0;
    }

    public static boolean B3_IS_NULL(b3BodyId id) {
        return id.index1 == 0;
    }

    public static boolean B3_IS_NULL(b3ShapeId id) {
        return id.index1 == 0;
    }

    public static boolean B3_IS_NULL(b3JointId id) {
        return id.index1 == 0;
    }

    public static boolean B3_IS_NULL(b3ContactId id) {
        return id.index1 == 0;
    }

    public static int b3StoreWorldId(b3WorldId id) {
        return (id.index1 & 0xFFFF) << 16 | id.generation & 0xFFFF;
    }

    public static b3WorldId b3LoadWorldId(int value) {
        return new b3WorldId(value >>> 16, value);
    }

    public static long b3StoreBodyId(b3BodyId id) {
        return (Integer.toUnsignedLong(id.index1) << 32) | ((long) id.world0 & 0xFFFFL) << 16
                | (long) id.generation & 0xFFFFL;
    }

    public static b3BodyId b3LoadBodyId(long value) {
        return new b3BodyId((int) (value >>> 32), (int) (value >>> 16), (int) value);
    }

    public static long b3StoreShapeId(b3ShapeId id) {
        return (Integer.toUnsignedLong(id.index1) << 32) | ((long) id.world0 & 0xFFFFL) << 16
                | (long) id.generation & 0xFFFFL;
    }

    public static b3ShapeId b3LoadShapeId(long value) {
        return new b3ShapeId((int) (value >>> 32), (int) (value >>> 16), (int) value);
    }

    public static long b3StoreJointId(b3JointId id) {
        return (Integer.toUnsignedLong(id.index1) << 32) | ((long) id.world0 & 0xFFFFL) << 16
                | (long) id.generation & 0xFFFFL;
    }

    public static b3JointId b3LoadJointId(long value) {
        return new b3JointId((int) (value >>> 32), (int) (value >>> 16), (int) value);
    }

    public static void b3StoreContactId(b3ContactId id, int[] values) {
        if (values.length < 3) {
            throw new IllegalArgumentException("three output values are required");
        }
        values[0] = id.index1;
        values[1] = id.world0;
        values[2] = (int) id.generation;
    }

    public static b3ContactId b3LoadContactId(int[] values) {
        if (values.length < 3) {
            throw new IllegalArgumentException("three input values are required");
        }
        return new b3ContactId(values[0], values[1], Integer.toUnsignedLong(values[2]));
    }

    public static int b3MinInt(int a, int b) {
        return a < b ? a : b;
    }

    public static int b3MaxInt(int a, int b) {
        return a > b ? a : b;
    }

    public static int b3ClampInt(int a, int lower, int upper) {
        return a < lower ? lower : (upper < a ? upper : a);
    }

    public static boolean b3IsValidFloat(float a) {
        return Float.isFinite(a);
    }

    public static float b3AbsFloat(float a) {
        return a < 0.0f ? -a : a;
    }

    public static float b3MinFloat(float a, float b) {
        return a < b ? a : b;
    }

    public static float b3MaxFloat(float a, float b) {
        return a > b ? a : b;
    }

    public static float b3ClampFloat(float a, float lower, float upper) {
        return a < lower ? lower : (upper < a ? upper : a);
    }

    public static float b3LerpFloat(float a, float b, float alpha) {
        return (1.0f - alpha) * a + alpha * b;
    }

    public static float b3Atan2(float y, float x) {
        if (x == 0.0f && y == 0.0f) {
            return 0.0f;
        }
        float ax = b3AbsFloat(x);
        float ay = b3AbsFloat(y);
        float mx = b3MaxFloat(ay, ax);
        float mn = b3MinFloat(ay, ax);
        float a = mn / mx;
        float s = a * a;
        float c = s * a;
        float q = s * s;
        float r = 0.024840285f * q + 0.18681418f;
        float t = -0.094097948f * q - 0.33213072f;
        r = r * s + t;
        r = r * c + a;
        if (ay > ax) {
            r = 1.57079637f - r;
        }
        if (x < 0.0f) {
            r = 3.14159274f - r;
        }
        if (y < 0.0f) {
            r = -r;
        }
        return r;
    }

    /**
     * Returns the velocity after implicit spring damping toward zero position.
     * Frequency is in hertz and the time step is in seconds.
     *
     * @param hertz spring frequency in cycles per second
     * @param dampingRatio damping relative to critical damping
     * @param position displacement from equilibrium
     * @param velocity initial velocity
     * @param timeStep duration of the step in seconds
     * @return velocity at the end of the step
     */
    public static float b3SpringDamper(float hertz, float dampingRatio, float position,
            float velocity, float timeStep) {
        float omega = 2.0f * B3_PI * hertz;
        float omegaH = omega * timeStep;
        return (velocity - omega * omegaH * position)
                / (1.0f + 2.0f * dampingRatio * omegaH + omegaH * omegaH);
    }

    public static b3CosSin b3ComputeCosSin(float radians) {
        float x = b3UnwindAngle(radians);
        float pi2 = B3_PI * B3_PI;
        float c;
        if (x < -0.5f * B3_PI) {
            float y = x + B3_PI;
            float y2 = y * y;
            c = -(pi2 - 4.0f * y2) / (pi2 + y2);
        } else if (x > 0.5f * B3_PI) {
            float y = x - B3_PI;
            float y2 = y * y;
            c = -(pi2 - 4.0f * y2) / (pi2 + y2);
        } else {
            float y2 = x * x;
            c = (pi2 - 4.0f * y2) / (pi2 + y2);
        }
        float s;
        if (x < 0.0f) {
            float y = x + B3_PI;
            s = -16.0f * y * (B3_PI - y) / (5.0f * pi2 - 4.0f * y * (B3_PI - y));
        } else {
            s = 16.0f * x * (B3_PI - x) / (5.0f * pi2 - 4.0f * x * (B3_PI - x));
        }
        float mag = (float) Math.sqrt(s * s + c * c);
        float invMag = mag > 0.0f ? 1.0f / mag : 0.0f;
        return new b3CosSin(c * invMag, s * invMag);
    }

    public static float b3Sin(float radians) {
        return b3ComputeCosSin(radians).sine;
    }

    public static float b3Cos(float radians) {
        return b3ComputeCosSin(radians).cosine;
    }

    public static float b3UnwindAngle(float radians) {
        return (float) Math.IEEEremainder(radians, 2.0f * B3_PI);
    }

    public static b3Vec3 b3Add(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
    }

    public static b3Vec3 b3Sub(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    public static b3Vec3 b3Mul(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
    }

    public static b3Vec3 b3Neg(b3Vec3 a) {
        return new b3Vec3(-a.x, -a.y, -a.z);
    }

    public static float b3Dot(b3Vec3 a, b3Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    public static float b3Length(b3Vec3 v) {
        return (float) Math.sqrt(b3Dot(v, v));
    }

    public static float b3LengthSquared(b3Vec3 a) {
        return a.x * a.x + a.y * a.y + a.z * a.z;
    }

    public static float b3Distance(b3Vec3 a, b3Vec3 b) {
        return b3Length(b3Sub(b, a));
    }

    public static float b3DistanceSquared(b3Vec3 a, b3Vec3 b) {
        return b3LengthSquared(b3Sub(b, a));
    }

    public static b3Vec3 b3Normalize(b3Vec3 a) {
        float lengthSquared = a.x * a.x + a.y * a.y + a.z * a.z;
        if (lengthSquared > 1000.0f * Float.MIN_NORMAL) {
            float scale = 1.0f / (float) Math.sqrt(lengthSquared);
            return new b3Vec3(scale * a.x, scale * a.y, scale * a.z);
        }
        return new b3Vec3();
    }

    public static b3Vec3 b3GetLengthAndNormalize(float[] length, b3Vec3 a) {
        if (length == null || length.length == 0) {
            throw new IllegalArgumentException("length output is required");
        }
        float lengthSquared = a.x * a.x + a.y * a.y + a.z * a.z;
        if (lengthSquared > 1000.0f * Float.MIN_NORMAL) {
            length[0] = (float) Math.sqrt(lengthSquared);
            float scale = 1.0f / length[0];
            return new b3Vec3(scale * a.x, scale * a.y, scale * a.z);
        }
        length[0] = 0.0f;
        return new b3Vec3();
    }

    public static b3Vec3 b3Perp(b3Vec3 a) {
        b3Vec3 p = a.x < -0.5f || 0.5f < a.x
                ? new b3Vec3(a.y, -a.x, 0.0f)
                : new b3Vec3(0.0f, a.z, -a.y);
        return b3Normalize(p);
    }

    public static boolean b3IsNormalized(b3Vec3 a) {
        return b3AbsFloat(1.0f - b3Dot(a, a)) < 100.0f * Math.ulp(1.0f);
    }

    public static b3Vec3 b3MulAdd(b3Vec3 a, float s, b3Vec3 b) {
        return new b3Vec3(a.x + s * b.x, a.y + s * b.y, a.z + s * b.z);
    }

    public static b3Vec3 b3MulSub(b3Vec3 a, float s, b3Vec3 b) {
        return new b3Vec3(a.x - s * b.x, a.y - s * b.y, a.z - s * b.z);
    }

    public static b3Vec3 b3MulSV(float s, b3Vec3 a) {
        return new b3Vec3(s * a.x, s * a.y, s * a.z);
    }

    public static b3Vec3 b3Cross(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    public static b3Vec3 b3Lerp(b3Vec3 a, b3Vec3 b, float alpha) {
        return new b3Vec3(
                (1.0f - alpha) * a.x + alpha * b.x,
                (1.0f - alpha) * a.y + alpha * b.y,
                (1.0f - alpha) * a.z + alpha * b.z);
    }

    public static b3Vec3 b3Blend2(float s, b3Vec3 a, float t, b3Vec3 b) {
        return new b3Vec3(s * a.x + t * b.x, s * a.y + t * b.y, s * a.z + t * b.z);
    }

    public static b3Vec3 b3Blend3(float s, b3Vec3 a, float t, b3Vec3 b, float u, b3Vec3 c) {
        return new b3Vec3(s * a.x + t * b.x + u * c.x,
                s * a.y + t * b.y + u * c.y,
                s * a.z + t * b.z + u * c.z);
    }

    public static b3Vec3 b3Abs(b3Vec3 a) {
        return new b3Vec3(b3AbsFloat(a.x), b3AbsFloat(a.y), b3AbsFloat(a.z));
    }

    public static b3Vec3 b3Sign(b3Vec3 a) {
        return new b3Vec3(a.x >= 0.0f ? 1.0f : -1.0f, a.y >= 0.0f ? 1.0f : -1.0f,
                a.z >= 0.0f ? 1.0f : -1.0f);
    }

    public static b3Vec3 b3Min(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(b3MinFloat(a.x, b.x), b3MinFloat(a.y, b.y), b3MinFloat(a.z, b.z));
    }

    public static b3Vec3 b3Max(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(b3MaxFloat(a.x, b.x), b3MaxFloat(a.y, b.y), b3MaxFloat(a.z, b.z));
    }

    public static b3Vec3 b3Clamp(b3Vec3 a, b3Vec3 lower, b3Vec3 upper) {
        return new b3Vec3(b3ClampFloat(a.x, lower.x, upper.x), b3ClampFloat(a.y, lower.y, upper.y),
                b3ClampFloat(a.z, lower.z, upper.z));
    }

    public static b3Vec3 b3SafeScale(b3Vec3 a) {
        return b3Mul(b3Sign(a), b3Max(b3Abs(a), new b3Vec3(B3_MIN_SCALE, B3_MIN_SCALE, B3_MIN_SCALE)));
    }

    public static boolean b3IsNormalizedQuat(b3Quat q) {
        float qq = q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z + q.s * q.s;
        return 1.0f - 20.0f * Math.ulp(1.0f) < qq && qq < 1.0f + 20.0f * Math.ulp(1.0f);
    }

    public static b3Vec3 b3RotateVector(b3Quat q, b3Vec3 v) {
        b3Vec3 t1 = b3Cross(q.v, v);
        b3Vec3 t2 = b3MulAdd(t1, q.s, v);
        b3Vec3 t3 = b3Cross(q.v, t2);
        return b3MulAdd(v, 2.0f, t3);
    }

    public static b3Vec3 b3InvRotateVector(b3Quat q, b3Vec3 v) {
        b3Vec3 t1 = b3Cross(q.v, v);
        b3Vec3 t2 = b3MulSub(t1, q.s, v);
        b3Vec3 t3 = b3Cross(q.v, t2);
        return b3MulAdd(v, 2.0f, t3);
    }

    public static float b3DotQuat(b3Quat a, b3Quat b) {
        return a.v.x * b.v.x + a.v.y * b.v.y + a.v.z * b.v.z + a.s * b.s;
    }

    public static b3Quat b3MulQuat(b3Quat q1, b3Quat q2) {
        b3Vec3 t1 = b3Cross(q1.v, q2.v);
        b3Vec3 t2 = b3MulAdd(t1, q1.s, q2.v);
        b3Vec3 t3 = b3MulAdd(t2, q2.s, q1.v);
        return new b3Quat(t3, q1.s * q2.s - b3Dot(q1.v, q2.v));
    }

    public static b3Quat b3InvMulQuat(b3Quat q1, b3Quat q2) {
        b3Vec3 t1 = b3Cross(q2.v, q1.v);
        b3Vec3 t2 = b3MulAdd(t1, q1.s, q2.v);
        b3Vec3 t3 = b3MulSub(t2, q2.s, q1.v);
        return new b3Quat(t3, q1.s * q2.s + b3Dot(q1.v, q2.v));
    }

    public static b3Quat b3Conjugate(b3Quat q) {
        return new b3Quat(-q.v.x, -q.v.y, -q.v.z, q.s);
    }

    public static b3Quat b3NegateQuat(b3Quat q) {
        return new b3Quat(-q.v.x, -q.v.y, -q.v.z, -q.s);
    }

    public static b3Quat b3NormalizeQuat(b3Quat q) {
        float lengthSq = b3DotQuat(q, q);
        if (lengthSq > 1000.0f * Float.MIN_NORMAL) {
            float scale = 1.0f / (float) Math.sqrt(lengthSq);
            return new b3Quat(scale * q.v.x, scale * q.v.y, scale * q.v.z, scale * q.s);
        }
        return b3Quat_identity.copy();
    }

    public static b3Quat b3IntegrateRotation(b3Quat q1, b3Vec3 deltaRotation) {
        b3Quat qd = b3MulQuat(new b3Quat(b3MulSV(0.5f, deltaRotation), 0.0f), q1);
        return b3NormalizeQuat(new b3Quat(b3Add(q1.v, qd.v), q1.s + qd.s));
    }

    public static b3Vec3 b3DeltaQuatToRotation(b3Quat q, b3Quat target) {
        b3Quat s = b3DotQuat(q, target) < 0.0f ? b3NegateQuat(q) : q;
        b3Quat diff = new b3Quat(b3Sub(target.v, s.v), target.s - s.s);
        return b3MulSV(2.0f, b3MulQuat(diff, b3Conjugate(s)).v);
    }

    public static b3Quat b3MakeQuatFromAxisAngle(b3Vec3 axis, float radians) {
        b3CosSin cs = b3ComputeCosSin(0.5f * radians);
        return new b3Quat(cs.sine * axis.x, cs.sine * axis.y, cs.sine * axis.z, cs.cosine);
    }

    public static b3Vec3 b3GetAxisAngle(float[] radians, b3Quat q) {
        if (radians == null || radians.length == 0) {
            throw new IllegalArgumentException("radians output is required");
        }
        float length = (float) Math.sqrt(q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z);
        radians[0] = 2.0f * b3Atan2(length, q.s);
        return length > 0.0f ? b3MulSV(1.0f / length, q.v) : new b3Vec3();
    }

    public static float b3GetQuatAngle(b3Quat q) {
        float length = (float) Math.sqrt(q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z);
        return 2.0f * b3Atan2(length, q.s);
    }

    public static b3Quat b3MakeQuatFromMatrix(b3Matrix3 m) {
        b3Vec3 c1 = m.cx;
        b3Vec3 c2 = m.cy;
        b3Vec3 c3 = m.cz;
        b3Quat q = new b3Quat();
        float trace = m.cx.x + m.cy.y + m.cz.z;
        if (trace >= 0.0f) {
            q.v.x = c2.z - c3.y;
            q.v.y = c3.x - c1.z;
            q.v.z = c1.y - c2.x;
            q.s = trace + 1.0f;
        } else if (c1.x > c2.y && c1.x > c3.z) {
            q.v.x = c1.x - c2.y - c3.z + 1.0f;
            q.v.y = c2.x + c1.y;
            q.v.z = c3.x + c1.z;
            q.s = c2.z - c3.y;
        } else if (c2.y > c3.z) {
            q.v.x = c1.y + c2.x;
            q.v.y = c2.y - c3.z - c1.x + 1.0f;
            q.v.z = c3.y + c2.z;
            q.s = c3.x - c1.z;
        } else {
            q.v.x = c1.z + c3.x;
            q.v.y = c2.z + c3.y;
            q.v.z = c3.z - c1.x - c2.y + 1.0f;
            q.s = c1.y - c2.x;
        }
        return b3NormalizeQuat(q);
    }

    public static b3Quat b3ComputeQuatBetweenUnitVectors(b3Vec3 v1, b3Vec3 v2) {
        b3Quat out = new b3Quat();
        b3Vec3 m = b3Lerp(v1, v2, 0.5f);
        float tolerance = 100.0f * Math.ulp(1.0f);
        if (b3LengthSquared(m) > tolerance * tolerance) {
            out.v = b3Cross(v1, m);
            out.s = b3Dot(v1, m);
        } else {
            out.v = b3AbsFloat(v1.x) > 0.5f
                    ? new b3Vec3(v1.y, -v1.x, 0.0f)
                    : new b3Vec3(0.0f, v1.z, -v1.y);
            out.s = 0.0f;
        }
        return b3NormalizeQuat(out);
    }

    public static float b3GetTwistAngle(b3Quat q) {
        float twist = q.s < 0.0f ? b3Atan2(-q.v.z, -q.s) : b3Atan2(q.v.z, q.s);
        return 2.0f * twist;
    }

    public static float b3GetSwingAngle(b3Quat q) {
        float x = (float) Math.sqrt(q.v.z * q.v.z + q.s * q.s);
        float y = (float) Math.sqrt(q.v.x * q.v.x + q.v.y * q.v.y);
        return 2.0f * b3Atan2(y, x);
    }

    public static b3Quat b3NLerp(b3Quat q1, b3Quat q2, float alpha) {
        b3Quat a = b3DotQuat(q1, q2) < 0.0f ? b3NegateQuat(q1) : q1;
        return b3NormalizeQuat(new b3Quat(b3Lerp(a.v, q2.v, alpha), (1.0f - alpha) * a.s + alpha * q2.s));
    }

    public static b3Transform b3MulTransforms(b3Transform a, b3Transform b) {
        return new b3Transform(b3Add(b3RotateVector(a.q, b.p), a.p), b3MulQuat(a.q, b.q));
    }

    public static b3Transform b3InvMulTransforms(b3Transform a, b3Transform b) {
        return new b3Transform(b3InvRotateVector(a.q, b3Sub(b.p, a.p)), b3InvMulQuat(a.q, b.q));
    }

    public static b3Transform b3InvertTransform(b3Transform t) {
        return new b3Transform(b3InvRotateVector(t.q, b3Neg(t.p)), b3Conjugate(t.q));
    }

    public static b3Vec3 b3TransformPoint(b3Transform t, b3Vec3 v) {
        return b3Add(b3RotateVector(t.q, v), t.p);
    }

    public static b3Vec3 b3InvTransformPoint(b3Transform t, b3Vec3 v) {
        return b3InvRotateVector(t.q, b3Sub(v, t.p));
    }

    public static b3Pos b3ToPos(b3Vec3 v) {
        return new b3Pos(v);
    }

    public static b3Vec3 b3ToVec3(b3Pos p) {
        return new b3Vec3(p);
    }

    public static float b3RoundDownFloat(double x) {
        return (float) x;
    }

    public static float b3RoundUpFloat(double x) {
        return (float) x;
    }

    public static b3Vec3 b3SubPos(b3Pos a, b3Pos b) {
        return new b3Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    public static b3Pos b3OffsetPos(b3Pos p, b3Vec3 d) {
        return new b3Pos(p.x + d.x, p.y + d.y, p.z + d.z);
    }

    public static b3Pos b3LerpPosition(b3Pos a, b3Pos b, float t) {
        return new b3Pos((1.0f - t) * a.x + t * b.x, (1.0f - t) * a.y + t * b.y,
                (1.0f - t) * a.z + t * b.z);
    }

    public static b3Pos b3TransformWorldPoint(b3WorldTransform t, b3Vec3 p) {
        b3Vec3 r = b3RotateVector(t.q, p);
        return new b3Pos(t.p.x + r.x, t.p.y + r.y, t.p.z + r.z);
    }

    public static b3Vec3 b3InvTransformWorldPoint(b3WorldTransform t, b3Pos p) {
        return b3InvRotateVector(t.q, new b3Vec3(p.x - t.p.x, p.y - t.p.y, p.z - t.p.z));
    }

    public static b3Transform b3InvMulWorldTransforms(b3WorldTransform a, b3WorldTransform b) {
        return new b3Transform(
                b3InvRotateVector(a.q, new b3Vec3(b.p.x - a.p.x, b.p.y - a.p.y, b.p.z - a.p.z)),
                b3InvMulQuat(a.q, b.q));
    }

    public static b3WorldTransform b3MulWorldTransforms(b3WorldTransform a, b3Transform b) {
        b3Vec3 r = b3RotateVector(a.q, b.p);
        return new b3WorldTransform(new b3Pos(a.p.x + r.x, a.p.y + r.y, a.p.z + r.z), b3MulQuat(a.q, b.q));
    }

    public static b3Transform b3ToRelativeTransform(b3WorldTransform t, b3Pos base) {
        return new b3Transform(new b3Vec3(t.p.x - base.x, t.p.y - base.y, t.p.z - base.z), t.q);
    }

    public static b3WorldTransform b3MakeWorldTransform(b3Transform t) {
        return new b3WorldTransform(new b3Pos(t.p), t.q);
    }

    public static b3AABB b3OffsetAABB(b3AABB localBox, b3Pos origin) {
        return new b3AABB(
                new b3Vec3(b3RoundDownFloat(origin.x + localBox.lowerBound.x),
                        b3RoundDownFloat(origin.y + localBox.lowerBound.y),
                        b3RoundDownFloat(origin.z + localBox.lowerBound.z)),
                new b3Vec3(b3RoundUpFloat(origin.x + localBox.upperBound.x),
                        b3RoundUpFloat(origin.y + localBox.upperBound.y),
                        b3RoundUpFloat(origin.z + localBox.upperBound.z)));
    }

    public static float b3Det(b3Matrix3 m) {
        return b3Dot(m.cx, b3Cross(m.cy, m.cz));
    }

    public static b3Vec3 b3MulMV(b3Matrix3 m, b3Vec3 a) {
        return new b3Vec3(
                m.cx.x * a.x + m.cy.x * a.y + m.cz.x * a.z,
                m.cx.y * a.x + m.cy.y * a.y + m.cz.y * a.z,
                m.cx.z * a.x + m.cy.z * a.y + m.cz.z * a.z);
    }

    public static b3Matrix3 b3NegateMat3(b3Matrix3 a) {
        return new b3Matrix3(b3Neg(a.cx), b3Neg(a.cy), b3Neg(a.cz));
    }

    public static b3Matrix3 b3Skew(b3Vec3 v) {
        return new b3Matrix3(new b3Vec3(0.0f, v.z, -v.y),
                new b3Vec3(-v.z, 0.0f, v.x), new b3Vec3(v.y, -v.x, 0.0f));
    }

    public static b3Matrix3 b3AddMM(b3Matrix3 a, b3Matrix3 b) {
        return new b3Matrix3(b3Add(a.cx, b.cx), b3Add(a.cy, b.cy), b3Add(a.cz, b.cz));
    }

    public static b3Matrix3 b3SubMM(b3Matrix3 a, b3Matrix3 b) {
        return new b3Matrix3(b3Sub(a.cx, b.cx), b3Sub(a.cy, b.cy), b3Sub(a.cz, b.cz));
    }

    public static b3Matrix3 b3MulSM(float s, b3Matrix3 a) {
        return new b3Matrix3(b3MulSV(s, a.cx), b3MulSV(s, a.cy), b3MulSV(s, a.cz));
    }

    public static b3Matrix3 b3MulMM(b3Matrix3 a, b3Matrix3 b) {
        return new b3Matrix3(b3MulMV(a, b.cx), b3MulMV(a, b.cy), b3MulMV(a, b.cz));
    }

    public static b3Matrix3 b3Transpose(b3Matrix3 m) {
        return new b3Matrix3(new b3Vec3(m.cx.x, m.cy.x, m.cz.x), new b3Vec3(m.cx.y, m.cy.y, m.cz.y),
                new b3Vec3(m.cx.z, m.cy.z, m.cz.z));
    }

    public static b3Matrix3 b3InvertMatrix(b3Matrix3 m) {
        float det = b3Det(m);
        if (b3AbsFloat(det) > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            return b3Transpose(new b3Matrix3(b3MulSV(invDet, b3Cross(m.cy, m.cz)),
                    b3MulSV(invDet, b3Cross(m.cz, m.cx)), b3MulSV(invDet, b3Cross(m.cx, m.cy))));
        }
        return new b3Matrix3();
    }

    public static b3Vec3 b3Solve3(b3Matrix3 m, b3Vec3 a) {
        float det = b3Det(m);
        if (b3AbsFloat(det) > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            return new b3Vec3(invDet * b3Dot(b3Cross(m.cy, m.cz), a),
                    invDet * b3Dot(b3Cross(m.cz, m.cx), a), invDet * b3Dot(b3Cross(m.cx, m.cy), a));
        }
        return new b3Vec3();
    }

    public static b3Matrix3 b3InvertT(b3Matrix3 m) {
        float det = b3Det(m);
        if (b3AbsFloat(det) > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            return new b3Matrix3(b3MulSV(invDet, b3Cross(m.cy, m.cz)), b3MulSV(invDet, b3Cross(m.cz, m.cx)),
                    b3MulSV(invDet, b3Cross(m.cx, m.cy)));
        }
        return new b3Matrix3();
    }

    public static b3Matrix3 b3AbsMatrix3(b3Matrix3 m) {
        return new b3Matrix3(b3Abs(m.cx), b3Abs(m.cy), b3Abs(m.cz));
    }

    public static b3Matrix3 b3MakeMatrixFromQuat(b3Quat q) {
        float xx = q.v.x * q.v.x;
        float yy = q.v.y * q.v.y;
        float zz = q.v.z * q.v.z;
        float xy = q.v.x * q.v.y;
        float xz = q.v.x * q.v.z;
        float xw = q.v.x * q.s;
        float yz = q.v.y * q.v.z;
        float yw = q.v.y * q.s;
        float zw = q.v.z * q.s;
        return new b3Matrix3(
                new b3Vec3(1.0f - 2.0f * (yy + zz), 2.0f * (xy + zw), 2.0f * (xz - yw)),
                new b3Vec3(2.0f * (xy - zw), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + xw)),
                new b3Vec3(2.0f * (xz + yw), 2.0f * (yz - xw), 1.0f - 2.0f * (xx + yy)));
    }

    public static b3Matrix3 b3Steiner(float mass, b3Vec3 origin) {
        float ixx = mass * (origin.y * origin.y + origin.z * origin.z);
        float iyy = mass * (origin.x * origin.x + origin.z * origin.z);
        float izz = mass * (origin.x * origin.x + origin.y * origin.y);
        float ixy = -mass * origin.x * origin.y;
        float ixz = -mass * origin.x * origin.z;
        float iyz = -mass * origin.y * origin.z;
        return new b3Matrix3(new b3Vec3(ixx, ixy, ixz), new b3Vec3(ixy, iyy, iyz), new b3Vec3(ixz, iyz, izz));
    }

    public static b3Matrix3 b3MakeDiagonalMatrix(float a, float b, float c) {
        return new b3Matrix3(new b3Vec3(a, 0.0f, 0.0f), new b3Vec3(0.0f, b, 0.0f),
                new b3Vec3(0.0f, 0.0f, c));
    }

    public static b3Matrix3 b3SphereInertia(float mass, float radius) {
        float i = 0.4f * mass * radius * radius;
        return b3MakeDiagonalMatrix(i, i, i);
    }

    public static b3Matrix3 b3CylinderInertia(float mass, float radius, float height) {
        float ixx = mass * (3.0f * radius * radius + height * height) / 12.0f;
        float iyy = 0.5f * mass * radius * radius;
        return b3MakeDiagonalMatrix(ixx, iyy, ixx);
    }

    public static b3MassData b3ComputeSphereMass(b3Sphere shape, float density) {
        float radius = shape.radius;
        float volume = 4.0f / 3.0f * B3_PI * radius * radius * radius;
        b3MassData out = new b3MassData();
        out.mass = volume * density;
        out.center = shape.center.copy();
        out.inertia = b3SphereInertia(out.mass, radius);
        return out;
    }

    public static b3MassData b3ComputeCapsuleMass(b3Capsule shape, float density) {
        float radius = shape.radius;
        float cylinderHeight = b3Distance(shape.center1, shape.center2);
        float cylinderMass = B3_PI * radius * radius * cylinderHeight * density;
        float sphereMass = 4.0f / 3.0f * B3_PI * radius * radius * radius * density;
        b3Matrix3 inertia = b3AddMM(b3CylinderInertia(cylinderMass, radius, cylinderHeight),
                b3SphereInertia(sphereMass, radius));
        float steiner = 0.125f * sphereMass * (3.0f * radius + 2.0f * cylinderHeight) * cylinderHeight;
        inertia.cx.x += steiner;
        inertia.cz.z += steiner;

        b3Matrix3 rotation = b3Mat3_identity.copy();
        if (cylinderHeight * cylinderHeight > 1000.0f * Float.MIN_NORMAL) {
            b3Vec3 direction = b3Normalize(b3Sub(shape.center2, shape.center1));
            rotation = b3MakeMatrixFromQuat(b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, direction));
        }
        b3MassData out = new b3MassData();
        out.mass = sphereMass + cylinderMass;
        out.center = b3MulSV(0.5f, b3Add(shape.center1, shape.center2));
        out.inertia = b3MulMM(rotation, b3MulMM(inertia, b3Transpose(rotation)));
        return out;
    }

    public static b3AABB b3ComputeSphereAABB(b3Sphere shape, b3Transform transform) {
        b3Vec3 center = b3TransformPoint(transform, shape.center);
        b3Vec3 extent = new b3Vec3(shape.radius, shape.radius, shape.radius);
        return new b3AABB(b3Sub(center, extent), b3Add(center, extent));
    }

    public static b3AABB b3ComputeCapsuleAABB(b3Capsule shape, b3Transform transform) {
        b3Vec3 center1 = b3TransformPoint(transform, shape.center1);
        b3Vec3 center2 = b3TransformPoint(transform, shape.center2);
        b3Vec3 extent = new b3Vec3(shape.radius, shape.radius, shape.radius);
        return new b3AABB(b3Sub(b3Min(center1, center2), extent), b3Add(b3Max(center1, center2), extent));
    }

    public static boolean b3IsValidRay(b3RayCastInput input) {
        return b3IsValidVec3(input.origin) && b3IsValidVec3(input.translation)
                && b3IsValidFloat(input.maxFraction) && input.maxFraction >= 0.0f
                && input.maxFraction < B3_HUGE();
    }

    public static b3CastOutput b3RayCastSphere(b3Sphere shape, b3RayCastInput input) {
        if (!b3IsValidRay(input)) {
            throw new IllegalArgumentException("invalid ray");
        }
        b3CastOutput output = new b3CastOutput();
        b3Vec3 s = b3Sub(input.origin, shape.center);
        float rr = shape.radius * shape.radius;
        float[] length = new float[1];
        b3Vec3 direction = b3GetLengthAndNormalize(length, input.translation);
        if (length[0] == 0.0f) {
            if (b3LengthSquared(s) < rr) {
                output.point = input.origin.copy();
                output.hit = true;
            }
            return output;
        }
        float t = -b3Dot(s, direction);
        b3Vec3 closest = b3MulAdd(s, t, direction);
        float cc = b3Dot(closest, closest);
        if (cc > rr) {
            return output;
        }
        float h = (float) Math.sqrt(rr - cc);
        float distance = t - h;
        if (distance < 0.0f || input.maxFraction * length[0] < distance) {
            if (b3LengthSquared(s) < rr) {
                output.point = input.origin.copy();
                output.hit = true;
            }
            return output;
        }
        b3Vec3 hitPoint = b3MulAdd(s, distance, direction);
        output.fraction = b3MinFloat(distance / length[0], input.maxFraction);
        output.normal = b3Normalize(hitPoint);
        output.point = b3MulAdd(shape.center, shape.radius, output.normal);
        output.hit = true;
        return output;
    }

    public static b3CastOutput b3RayCastHollowSphere(b3Sphere shape, b3RayCastInput input) {
        b3CastOutput output = new b3CastOutput();
        b3Vec3 s = b3Sub(input.origin, shape.center);
        b3Vec3 direction = b3Normalize(input.translation);
        float t = -b3Dot(s, direction);
        b3Vec3 closest = b3MulAdd(s, t, direction);
        float rr = shape.radius * shape.radius;
        float cc = b3Dot(closest, closest);
        if (cc > rr) {
            return output;
        }
        float h = (float) Math.sqrt(rr - cc);
        float fraction = t - h;
        if (fraction < 0.0f) {
            fraction = t + h;
        }
        if (fraction < 0.0f || fraction > input.maxFraction) {
            return output;
        }
        b3Vec3 hitPoint = b3MulAdd(s, fraction, direction);
        output.fraction = fraction;
        output.normal = b3Normalize(hitPoint);
        output.point = b3MulAdd(shape.center, shape.radius, output.normal);
        output.hit = true;
        return output;
    }

    public static b3CastOutput b3RayCastCapsule(b3Capsule shape, b3RayCastInput input) {
        if (!b3IsValidRay(input)) {
            throw new IllegalArgumentException("invalid ray");
        }
        b3CastOutput output = new b3CastOutput();
        b3Vec3 delta = b3Sub(shape.center2, shape.center1);
        float tolerance = 0.01f * B3_LINEAR_SLOP();
        float lengthSquared = b3LengthSquared(delta);
        if (lengthSquared < tolerance * tolerance) {
            return b3RayCastSphere(
                    new b3Sphere(b3MulSV(0.5f, b3Add(shape.center1, shape.center2)), shape.radius), input);
        }

        b3Vec3 s = b3Sub(input.origin, shape.center1);
        float length = (float) Math.sqrt(lengthSquared);
        b3Vec3 axis = b3MulSV(1.0f / length, delta);
        float u = b3Dot(s, axis);
        b3Vec3 sc = b3Sub(s, b3MulSV(u, axis));
        float sc2 = b3LengthSquared(sc);
        float rr = shape.radius * shape.radius;
        if (sc2 < rr) {
            float uClamped = b3ClampFloat(u, 0.0f, length);
            b3Vec3 cp = b3MulSV(uClamped, axis);
            if (b3LengthSquared(b3Sub(s, cp)) < rr) {
                output.hit = true;
                output.point = input.origin.copy();
                return output;
            }
            return b3RayCastSphere(new b3Sphere(b3Add(shape.center1, cp), shape.radius), input);
        }

        float[] rayLengthOut = new float[1];
        b3Vec3 rayAxis = b3GetLengthAndNormalize(rayLengthOut, input.translation);
        float rayLength = rayLengthOut[0];
        if (rayLength == 0.0f) {
            return output;
        }
        float v = u + input.maxFraction * b3Dot(input.translation, axis);
        if ((u < -shape.radius && v < -shape.radius)
                || (length + shape.radius < u && length + shape.radius < v)) {
            return output;
        }

        float a12 = b3Dot(axis, rayAxis);
        float tr;
        float det = 1.0f - a12 * a12;
        if (det < Math.ulp(1.0f)) {
            b3Vec3 perp = b3MulSub(rayAxis, a12, axis);
            float perp2 = b3LengthSquared(perp);
            float beta = b3Dot(sc, perp);
            float gamma = sc2 - rr;
            float disc = beta * beta - perp2 * gamma;
            if (beta >= 0.0f || disc < 0.0f) {
                return output;
            }
            tr = gamma / (-beta + (float) Math.sqrt(disc));
        } else {
            float invDet = 1.0f / det;
            float sa2 = b3Dot(s, rayAxis);
            float t1 = (u - a12 * sa2) * invDet;
            float t2 = (a12 * u - sa2) * invDet;
            b3Vec3 g = b3Sub(b3MulAdd(s, t2, rayAxis), b3MulSV(t1, axis));
            float g2 = b3LengthSquared(g);
            if (g2 > rr) {
                return output;
            }
            tr = t2 - (float) Math.sqrt((rr - g2) * invDet);
        }
        if (tr < 0.0f || input.maxFraction * rayLength < tr) {
            return output;
        }
        float tc = u + tr * a12;
        if (tc < 0.0f) {
            return b3RayCastSphere(new b3Sphere(shape.center1, shape.radius), input);
        }
        if (length < tc) {
            return b3RayCastSphere(new b3Sphere(shape.center2, shape.radius), input);
        }
        b3Vec3 p = b3MulAdd(s, tr, rayAxis);
        output.point = b3Add(shape.center1, p);
        output.normal = b3Normalize(b3MulSub(p, tc, axis));
        output.fraction = b3ClampFloat(tr / rayLength, 0.0f, input.maxFraction);
        output.hit = true;
        return output;
    }

    public static b3AABB b3MakeAABB(b3Vec3[] points, int count, float radius) {
        if (count <= 0 || count > points.length) {
            throw new IllegalArgumentException("invalid point count");
        }
        b3Vec3 lower = points[0].copy();
        b3Vec3 upper = points[0].copy();
        for (int i = 1; i < count; ++i) {
            lower = b3Min(lower, points[i]);
            upper = b3Max(upper, points[i]);
        }
        b3Vec3 r = new b3Vec3(radius, radius, radius);
        return new b3AABB(b3Sub(lower, r), b3Add(upper, r));
    }

    public static boolean b3AABB_Contains(b3AABB a, b3AABB b) {
        return a.lowerBound.x <= b.lowerBound.x && b.upperBound.x <= a.upperBound.x
                && a.lowerBound.y <= b.lowerBound.y && b.upperBound.y <= a.upperBound.y
                && a.lowerBound.z <= b.lowerBound.z && b.upperBound.z <= a.upperBound.z;
    }

    public static float b3AABB_Area(b3AABB a) {
        b3Vec3 d = b3Sub(a.upperBound, a.lowerBound);
        return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
    }

    public static b3Vec3 b3AABB_Center(b3AABB a) {
        return b3MulSV(0.5f, b3Add(a.upperBound, a.lowerBound));
    }

    public static b3Vec3 b3AABB_Extents(b3AABB a) {
        return b3MulSV(0.5f, b3Sub(a.upperBound, a.lowerBound));
    }

    public static b3AABB b3AABB_Union(b3AABB a, b3AABB b) {
        return new b3AABB(b3Min(a.lowerBound, b.lowerBound), b3Max(a.upperBound, b.upperBound));
    }

    public static b3AABB b3AABB_Inflate(b3AABB a, float extension) {
        b3Vec3 r = new b3Vec3(extension, extension, extension);
        return new b3AABB(b3Sub(a.lowerBound, r), b3Add(a.upperBound, r));
    }

    public static boolean b3AABB_Overlaps(b3AABB a, b3AABB b) {
        return !(a.upperBound.x < b.lowerBound.x || a.lowerBound.x > b.upperBound.x
                || a.upperBound.y < b.lowerBound.y || a.lowerBound.y > b.upperBound.y
                || a.upperBound.z < b.lowerBound.z || a.lowerBound.z > b.upperBound.z);
    }

    public static b3AABB b3AABB_Transform(b3Transform transform, b3AABB a) {
        b3Vec3 center = b3TransformPoint(transform, b3AABB_Center(a));
        b3Vec3 extent = b3MulMV(b3AbsMatrix3(b3MakeMatrixFromQuat(transform.q)), b3AABB_Extents(a));
        return new b3AABB(b3Sub(center, extent), b3Add(center, extent));
    }

    public static b3Vec3 b3ClosestPointToAABB(b3Vec3 point, b3AABB a) {
        return b3Clamp(point, a.lowerBound, a.upperBound);
    }

    public static boolean b3RayCastAABB(b3AABB a, b3Vec3 p1, b3Vec3 p2,
            float[] minFraction, float[] maxFraction) {
        if (minFraction == null || minFraction.length == 0 || maxFraction == null
                || maxFraction.length == 0) {
            throw new IllegalArgumentException("fraction outputs must have at least one element");
        }
        b3Vec3 d = b3Sub(p2, p1);
        float rayLength = b3Length(d);
        if (rayLength < Math.ulp(1.0f)) {
            if (p1.x >= a.lowerBound.x && p1.x <= a.upperBound.x
                    && p1.y >= a.lowerBound.y && p1.y <= a.upperBound.y
                    && p1.z >= a.lowerBound.z && p1.z <= a.upperBound.z) {
                minFraction[0] = 0.0f;
                maxFraction[0] = 0.0f;
                return true;
            }
            return false;
        }
        b3Vec3 rayDir = b3MulSV(1.0f / rayLength, d);
        float tMin = 0.0f;
        float tMax = rayLength;
        float[] components = { rayDir.x, rayDir.y, rayDir.z };
        float[] starts = { p1.x, p1.y, p1.z };
        float[] lowers = { a.lowerBound.x, a.lowerBound.y, a.lowerBound.z };
        float[] uppers = { a.upperBound.x, a.upperBound.y, a.upperBound.z };
        for (int axis = 0; axis < 3; ++axis) {
            float rayComponent = components[axis];
            float rayStart = starts[axis];
            float boxMin = lowers[axis];
            float boxMax = uppers[axis];
            if (b3AbsFloat(rayComponent) < Math.ulp(1.0f)) {
                if (rayStart < boxMin || rayStart > boxMax) {
                    return false;
                }
            } else {
                float t1 = (boxMin - rayStart) / rayComponent;
                float t2 = (boxMax - rayStart) / rayComponent;
                if (t1 > t2) {
                    float temp = t1;
                    t1 = t2;
                    t2 = temp;
                }
                tMin = b3MaxFloat(tMin, t1);
                tMax = b3MinFloat(tMax, t2);
                if (tMin > tMax) {
                    return false;
                }
            }
        }
        if (tMax < 0.0f) {
            return false;
        }
        minFraction[0] = b3ClampFloat(tMin / rayLength, 0.0f, 1.0f);
        maxFraction[0] = b3ClampFloat(tMax / rayLength, 0.0f, 1.0f);
        return true;
    }

    public static int b3GetHeight(b3MeshData mesh) {
        if (mesh == null || mesh.nodes == null || mesh.nodes.length == 0) {
            return 0;
        }
        return b3GetMeshNodeHeight(mesh.nodes, 0);
    }

    private static int b3GetMeshNodeHeight(b3MeshNode[] nodes, int index) {
        b3MeshNode node = nodes[index];
        if (node.isLeaf()) {
            return 0;
        }
        int leftHeight = b3GetMeshNodeHeight(nodes, index + 1);
        int rightHeight = b3GetMeshNodeHeight(nodes, index + node.childOffset);
        return 1 + b3MaxInt(leftHeight, rightHeight);
    }

    public static b3AABB b3ComputeMeshAABB(b3MeshData shape, b3Transform transform, b3Vec3 scale) {
        b3Vec3 scaledLower = b3Mul(scale, shape.bounds.lowerBound);
        b3Vec3 scaledUpper = b3Mul(scale, shape.bounds.upperBound);
        return b3AABB_Transform(transform,
                new b3AABB(b3Min(scaledLower, scaledUpper), b3Max(scaledLower, scaledUpper)));
    }

    public static b3Triangle b3GetMeshTriangle(b3Mesh mesh, int triangleIndex) {
        if (mesh == null || mesh.data == null || triangleIndex < 0
                || triangleIndex >= mesh.data.triangleCount) {
            throw new IllegalArgumentException("invalid mesh triangle index");
        }
        b3MeshTriangle triangle = mesh.data.triangles[triangleIndex];
        int triangleFlags = mesh.data.flags[triangleIndex] & 0xFF;
        b3Vec3 scale = mesh.scale;
        b3Triangle result = new b3Triangle();
        result.vertices[0] = b3Mul(scale, mesh.data.vertices[triangle.index1]);
        result.i1 = triangle.index1;
        if (scale.x * scale.y * scale.z < 0.0f) {
            result.vertices[1] = b3Mul(scale, mesh.data.vertices[triangle.index3]);
            result.vertices[2] = b3Mul(scale, mesh.data.vertices[triangle.index2]);
            result.i2 = triangle.index3;
            result.i3 = triangle.index2;
            result.flags = 0;
            result.flags |= (triangleFlags & b3_inverseConcaveEdge1) != 0 ? b3_concaveEdge1 : 0;
            result.flags |= (triangleFlags & b3_inverseConcaveEdge2) != 0 ? b3_concaveEdge2 : 0;
            result.flags |= (triangleFlags & b3_inverseConcaveEdge3) != 0 ? b3_concaveEdge3 : 0;
        } else {
            result.vertices[1] = b3Mul(scale, mesh.data.vertices[triangle.index2]);
            result.vertices[2] = b3Mul(scale, mesh.data.vertices[triangle.index3]);
            result.i2 = triangle.index2;
            result.i3 = triangle.index3;
            result.flags = triangleFlags;
        }
        return result;
    }

    public static b3MeshData b3CreateMesh(b3MeshDef def, int[] degenerateTriangleIndices,
            int degenerateCapacity) {
        return B3MeshPort.createMesh(def, degenerateTriangleIndices, degenerateCapacity);
    }

    public static void b3DestroyMesh(b3MeshData mesh) {
        // Native Box3D frees one contiguous allocation; Java mesh data is GC-managed.
    }

    public static b3MeshData b3CreateGridMesh(int xCount, int zCount, float cellWidth,
            int materialCount, boolean identifyEdges) {
        return B3MeshPort.createGridMesh(xCount, zCount, cellWidth, materialCount, identifyEdges);
    }

    public static b3MeshNode[] b3GetMeshNodes(b3MeshData mesh) {
        return mesh.nodes;
    }

    public static b3Vec3[] b3GetMeshVertices(b3MeshData mesh) {
        return mesh.vertices;
    }

    public static b3MeshTriangle[] b3GetMeshTriangles(b3MeshData mesh) {
        return mesh.triangles;
    }

    public static byte[] b3GetMeshMaterialIndices(b3MeshData mesh) {
        return mesh.materialIndices;
    }

    /**
     * Returns three signed angles per triangle, or null when the mesh lacks adjacency data.
     * Each unit represents pi / 127 radians. A boundary edge has value -128.
     *
     * @param mesh cooked triangle mesh
     * @return shared angle array or {@code null} if unavailable
     */
    public static byte[] b3GetMeshEdgeAngles(b3MeshData mesh) {
        return mesh.edgeAngles;
    }

    /**
     * Returns the flat and concave masks by vertex index, or null without adjacency data.
     *
     * @param mesh cooked triangle mesh
     * @return shared vertex flags or {@code null} if unavailable
     */
    public static byte[] b3GetMeshVertexFlags(b3MeshData mesh) {
        return mesh.vertexFlags;
    }

    public static byte[] b3GetMeshFlags(b3MeshData mesh) {
        return mesh.flags;
    }

    public static char[] b3GetHeightFieldCompressedHeights(b3HeightFieldData heightField) {
        return heightField.compressedHeights;
    }

    public static byte[] b3GetHeightFieldMaterialIndices(b3HeightFieldData heightField) {
        return heightField.materialIndices;
    }

    public static byte[] b3GetHeightFieldFlags(b3HeightFieldData heightField) {
        return heightField.flags;
    }

    public static b3MeshData b3CreateWaveMesh(int xCount, int zCount, float cellWidth, float amplitude,
            float rowFrequency, float columnFrequency) {
        return B3MeshPort.createWaveMesh(xCount, zCount, cellWidth, amplitude, rowFrequency, columnFrequency);
    }

    public static b3MeshData b3CreateTorusMesh(int radialResolution, int tubularResolution,
            float radius, float thickness) {
        return B3MeshPort.createTorusMesh(radialResolution, tubularResolution, radius, thickness);
    }

    public static b3MeshData b3CreateBoxMesh(b3Vec3 center, b3Vec3 extent, boolean identifyEdges) {
        return B3MeshPort.createBoxMesh(center, extent, identifyEdges, false);
    }

    public static b3MeshData b3CreateHollowBoxMesh(b3Vec3 center, b3Vec3 extent) {
        return B3MeshPort.createBoxMesh(center, extent, true, true);
    }

    public static b3MeshData b3CreatePlatformMesh(b3Vec3 center, float height, float topWidth,
            float bottomWidth) {
        return B3MeshPort.createPlatformMesh(center, height, topWidth, bottomWidth);
    }

    public static boolean b3OverlapMesh(b3Mesh shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        return B3MeshPort.overlapMesh(shape, shapeTransform, proxy);
    }

    public static b3CastOutput b3RayCastMesh(b3Mesh mesh, b3RayCastInput input) {
        return B3MeshPort.rayCastMesh(mesh, input);
    }

    public static b3CastOutput b3ShapeCastMesh(b3Mesh mesh, b3ShapeCastInput input) {
        return B3MeshPort.shapeCastMesh(mesh, input);
    }

    public static int b3CollideMoverAndMesh(b3PlaneResult[] planes, int capacity, b3Mesh shape,
            b3Capsule mover) {
        return B3MeshPort.collideMoverAndMesh(planes, capacity, shape, mover);
    }

    public static void b3QueryMesh(b3Mesh mesh, b3AABB bounds, b3MeshQueryFcn fcn, Object context) {
        B3MeshPort.queryMesh(mesh, bounds, fcn, context);
    }

    public static b3HeightFieldData b3CreateHeightField(b3HeightFieldDef def) {
        return B3HeightFieldPort.createHeightField(def);
    }

    public static b3HeightFieldData b3CreateGrid(int rowCount, int columnCount, b3Vec3 scale,
            boolean makeHoles) {
        return B3HeightFieldPort.createGrid(rowCount, columnCount, scale, makeHoles);
    }

    public static b3HeightFieldData b3CreateWave(int rowCount, int columnCount, b3Vec3 scale,
            float rowFrequency, float columnFrequency, boolean makeHoles) {
        return B3HeightFieldPort.createWave(rowCount, columnCount, scale, rowFrequency, columnFrequency,
                makeHoles);
    }

    public static void b3DestroyHeightField(b3HeightFieldData heightField) {
        // Native Box3D frees one contiguous allocation; Java height fields are GC-managed.
    }

    public static b3Triangle b3GetHeightFieldTriangle(b3HeightFieldData heightField, int triangleIndex) {
        return B3HeightFieldPort.getTriangle(heightField, triangleIndex);
    }

    public static int b3GetHeightFieldMaterial(b3HeightFieldData heightField, int triangleIndex) {
        return B3HeightFieldPort.getMaterial(heightField, triangleIndex);
    }

    public static b3AABB b3ComputeHeightFieldAABB(b3HeightFieldData shape, b3Transform transform) {
        return b3AABB_Transform(transform, shape.aabb);
    }

    public static boolean b3OverlapHeightField(b3HeightFieldData shape, b3Transform shapeTransform,
            b3ShapeProxy proxy) {
        return B3HeightFieldPort.overlapHeightField(shape, shapeTransform, proxy);
    }

    public static void b3QueryHeightField(b3HeightFieldData heightField, b3AABB bounds,
            b3MeshQueryFcn fcn, Object context) {
        B3HeightFieldPort.queryHeightField(heightField, bounds, fcn, context);
    }

    public static int b3CollideMoverAndHeightField(b3PlaneResult[] planes, int capacity,
            b3HeightFieldData shape, b3Capsule mover) {
        return B3HeightFieldPort.collideMoverAndHeightField(planes, capacity, shape, mover);
    }

    public static b3CastOutput b3RayCastHeightField(b3HeightFieldData heightField, b3RayCastInput input) {
        return B3HeightFieldPort.rayCastHeightField(heightField, input);
    }

    public static b3CastOutput b3ShapeCastHeightField(b3HeightFieldData heightField, b3ShapeCastInput input) {
        return B3HeightFieldPort.shapeCastHeightField(heightField, input);
    }

    public static void b3DumpHeightData(b3HeightFieldDef data, String fileName) {
        B3HeightFieldPort.dumpHeightData(data, fileName);
    }

    public static b3HeightFieldData b3LoadHeightField(String fileName) {
        return B3HeightFieldPort.loadHeightField(fileName);
    }

    public static b3DynamicTree b3DynamicTree_Create(int proxyCapacity) {
        return B3DynamicTreePort.create(proxyCapacity);
    }

    public static void b3DynamicTree_Destroy(b3DynamicTree tree) {
        B3DynamicTreePort.destroy(tree);
    }

    public static int b3DynamicTree_CreateProxy(b3DynamicTree tree, b3AABB aabb,
            long categoryBits, long userData) {
        return B3DynamicTreePort.createProxy(tree, aabb, categoryBits, userData);
    }

    public static void b3DynamicTree_DestroyProxy(b3DynamicTree tree, int proxyId) {
        B3DynamicTreePort.destroyProxy(tree, proxyId);
    }

    public static void b3DynamicTree_MoveProxy(b3DynamicTree tree, int proxyId, b3AABB aabb) {
        B3DynamicTreePort.moveProxy(tree, proxyId, aabb);
    }

    public static void b3DynamicTree_EnlargeProxy(b3DynamicTree tree, int proxyId, b3AABB aabb) {
        B3DynamicTreePort.enlargeProxy(tree, proxyId, aabb);
    }

    public static void b3DynamicTree_SetCategoryBits(b3DynamicTree tree, int proxyId, long categoryBits) {
        B3DynamicTreePort.setCategoryBits(tree, proxyId, categoryBits);
    }

    public static long b3DynamicTree_GetCategoryBits(b3DynamicTree tree, int proxyId) {
        return B3DynamicTreePort.getCategoryBits(tree, proxyId);
    }

    public static long b3DynamicTree_GetUserData(b3DynamicTree tree, int proxyId) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3DynamicTreePort.currentProxy(tree, proxyId).userData;
        }
        return tree.nodes[proxyId].userData;
    }

    public static b3AABB b3DynamicTree_GetAABB(b3DynamicTree tree, int proxyId) {
        if (tree.version == B3PairedTree.VERSION) {
            return tree.nodes[B3DynamicTreePort.currentProxy(tree, proxyId).node].aabb.copy();
        }
        return new b3AABB(tree.nodes[proxyId].aabb);
    }

    public static int b3DynamicTree_GetProxyCount(b3DynamicTree tree) {
        return tree.proxyCount;
    }

    public static int b3DynamicTree_GetHeight(b3DynamicTree tree) {
        return B3DynamicTreePort.getHeight(tree);
    }

    public static float b3DynamicTree_GetAreaRatio(b3DynamicTree tree) {
        return B3DynamicTreePort.getAreaRatio(tree);
    }

    public static b3AABB b3DynamicTree_GetRootBounds(b3DynamicTree tree) {
        return B3DynamicTreePort.getRootBounds(tree);
    }

    public static int b3DynamicTree_GetByteCount(b3DynamicTree tree) {
        return B3DynamicTreePort.getByteCount(tree);
    }

    public static void b3DynamicTree_Validate(b3DynamicTree tree) {
        B3DynamicTreePort.validate(tree, false);
    }

    public static void b3DynamicTree_ValidateNoMoved(b3DynamicTree tree) {
        B3DynamicTreePort.validate(tree, true);
    }

    public static void b3DynamicTree_ValidateNoEnlarged(b3DynamicTree tree) {
        B3DynamicTreePort.validate(tree, true);
    }

    public static b3TreeStats b3DynamicTree_Query(b3DynamicTree tree, b3AABB aabb, long maskBits,
            boolean requireAllBits, b3TreeQueryCallbackFcn callback,
            Object context) {
        return B3DynamicTreePort.query(tree, aabb, maskBits, requireAllBits, callback, context);
    }

    public static b3TreeStats b3DynamicTree_QueryClosest(b3DynamicTree tree, b3Vec3 point, long maskBits,
            boolean requireAllBits,
            b3TreeQueryClosestCallbackFcn callback,
            Object context, float[] minDistanceSqr) {
        return B3DynamicTreePort.queryClosest(tree, point, maskBits, requireAllBits,
                callback, context, minDistanceSqr);
    }

    public static b3TreeStats b3DynamicTree_RayCast(b3DynamicTree tree, b3RayCastInput input,
            long maskBits, boolean requireAllBits,
            b3TreeRayCastCallbackFcn callback, Object context) {
        return B3DynamicTreePort.rayCast(tree, input, maskBits, requireAllBits, callback, context);
    }

    public static b3TreeStats b3DynamicTree_BoxCast(b3DynamicTree tree, b3BoxCastInput input,
            long maskBits, boolean requireAllBits,
            b3TreeBoxCastCallbackFcn callback, Object context) {
        return B3DynamicTreePort.boxCast(tree, input, maskBits, requireAllBits, callback, context);
    }

    public static int b3DynamicTree_Rebuild(b3DynamicTree tree, boolean fullBuild) {
        return B3DynamicTreePort.rebuild(tree, fullBuild);
    }

    public static void b3DynamicTree_Save(b3DynamicTree tree, String fileName) {
        B3DynamicTreePort.save(tree, fileName);
    }

    public static b3DynamicTree b3DynamicTree_Load(String fileName, float scale) {
        return B3DynamicTreePort.load(fileName, scale);
    }

    public static b3SurfaceMaterial b3DefaultSurfaceMaterial() {
        b3SurfaceMaterial material = new b3SurfaceMaterial();
        material.friction = 0.6f;
        return material;
    }

    public static int b3MakeDebugColor(int rgb, int material) {
        return (rgb & 0x00FFFFFF) | (material << 24);
    }

    public static int b3GetGraphColor(int index) {
        int[] colors = { b3_colorRed, b3_colorOrange, b3_colorYellow, b3_colorLimeGreen, b3_colorSpringGreen,
                b3_colorAqua, b3_colorDodgerBlue, b3_colorBlueViolet, b3_colorMagenta, b3_colorDeepPink,
                b3_colorCrimson, b3_colorCoral, b3_colorGold, b3_colorGreenYellow, b3_colorMediumSeaGreen,
                b3_colorTurquoise, b3_colorDeepSkyBlue, b3_colorCornflowerBlue, b3_colorMediumSlateBlue,
                b3_colorMediumOrchid, b3_colorHotPink, b3_colorTomato, b3_colorKhaki, b3_colorSilver };
        return colors[b3ClampInt(index, 0, colors.length - 1)];
    }

    public static b3DebugDraw b3DefaultDebugDraw() {
        b3DebugDraw draw = new b3DebugDraw();
        draw.DrawShapeFcn = (Object shape, b3WorldTransform transform, int color, Object context) -> true;
        draw.DrawSegmentFcn = (b3Pos p1, b3Pos p2, int color, Object context) -> {
        };
        draw.DrawTransformFcn = (b3WorldTransform transform, Object context) -> {
        };
        draw.DrawPointFcn = (b3Pos point, float size, int color, Object context) -> {
        };
        draw.DrawSphereFcn = (b3Pos center, float radius, int color, float alpha, Object context) -> {
        };
        draw.DrawCapsuleFcn = (b3Pos p1, b3Pos p2, float radius, int color, float alpha, Object context) -> {
        };
        draw.DrawBoundsFcn = (b3AABB bounds, int color, Object context) -> {
        };
        draw.DrawBoxFcn = (b3Vec3 extents, b3WorldTransform transform, int color, Object context) -> {
        };
        draw.DrawStringFcn = (b3Pos point, String text, int color, Object context) -> {
        };
        float h = 100.0f * b3GetLengthUnitsPerMeter();
        draw.drawingBounds = new b3AABB(new b3Vec3(-h, -h, -h), new b3Vec3(h, h, h));
        draw.jointScale = 1.0f;
        draw.forceScale = 1.0f;
        return draw;
    }

    public static b3WorldDef b3DefaultWorldDef() {
        float lengthUnits = b3GetLengthUnitsPerMeter();
        b3WorldDef def = new b3WorldDef();
        def.gravity = new b3Vec3(0.0f, -10.0f, 0.0f);
        def.hitEventThreshold = lengthUnits;
        def.restitutionThreshold = lengthUnits;
        def.restitutionIterations = 2;
        def.isotropicInertiaTolerance = .2f;
        def.contactSpeed = 3.0f * lengthUnits;
        def.contactHertz = 30.0f;
        def.contactDampingRatio = 10.0f;
        def.maximumLinearSpeed = 400.0f * lengthUnits;
        def.enableSleep = true;
        def.enableContinuous = true;
        def.internalValue = B3_SECRET_COOKIE;
        return def;
    }

    public static b3BodyDef b3DefaultBodyDef() {
        b3BodyDef def = new b3BodyDef();
        def.type = b3_staticBody;
        def.rotation = b3Quat_identity.copy();
        def.sleepThreshold = 0.05f * b3GetLengthUnitsPerMeter();
        def.safetyFactor = .5f;
        def.gravityScale = 1.0f;
        def.enableSleep = true;
        def.isAwake = true;
        def.isEnabled = true;
        def.enableContactRecycling = true;
        def.internalValue = B3_SECRET_COOKIE;
        return def;
    }

    public static b3DistanceJointDef b3DefaultDistanceJointDef() {
        b3DistanceJointDef def = new b3DistanceJointDef();
        def.base = b3DefaultJointDef();
        def.lowerSpringForce = -Float.MAX_VALUE;
        def.upperSpringForce = Float.MAX_VALUE;
        def.length = 1.0f;
        def.maxLength = B3_HUGE();
        return def;
    }

    public static b3FilterJointDef b3DefaultFilterJointDef() {
        b3FilterJointDef def = new b3FilterJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static String b3GetTaskTypeName(int type) {
        return type >= 0 && type < b3_taskTypeCount ? TASK_NAMES[type] : "";
    }

    public static b3TireJointDef b3DefaultTireJointDef() {
        b3TireJointDef def = new b3TireJointDef();
        def.base = b3DefaultJointDef();
        def.radius = 0.5f * b3GetLengthUnitsPerMeter();
        def.maxSuspensionLength = 0.1f * b3GetLengthUnitsPerMeter();
        def.restLength = def.maxSuspensionLength;
        def.suspensionHertz = 2.0f;
        def.suspensionDampingRatio = 0.5f;
        def.bumpDampingRatio = 0.5f;
        def.maxSuspensionForce = Float.MAX_VALUE;
        def.bumpStopDampingRatio = 1.0f;
        def.lateralFriction = 0.8f;
        def.rollingFriction = 0.8f;
        def.rollingResistance = 0.02f;
        return def;
    }

    public static b3MotionLockJointDef b3DefaultMotionLockJointDef() {
        b3MotionLockJointDef def = new b3MotionLockJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3MoverJointDef b3DefaultMoverJointDef() {
        b3MoverJointDef def = new b3MoverJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3PogoJointDef b3DefaultPogoJointDef() {
        b3PogoJointDef def = new b3PogoJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3MotorJointDef b3DefaultMotorJointDef() {
        b3MotorJointDef def = new b3MotorJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3ParallelJointDef b3DefaultParallelJointDef() {
        b3ParallelJointDef def = new b3ParallelJointDef();
        def.base = b3DefaultJointDef();
        def.hertz = 1.0f;
        def.dampingRatio = 1.0f;
        def.maxTorque = Float.MAX_VALUE;
        return def;
    }

    public static b3WeldJointDef b3DefaultWeldJointDef() {
        b3WeldJointDef def = new b3WeldJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3SphericalJointDef b3DefaultSphericalJointDef() {
        b3SphericalJointDef def = new b3SphericalJointDef();
        def.base = b3DefaultJointDef();
        def.targetRotation = b3Quat_identity.copy();
        return def;
    }

    public static b3RevoluteJointDef b3DefaultRevoluteJointDef() {
        b3RevoluteJointDef def = new b3RevoluteJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3PrismaticJointDef b3DefaultPrismaticJointDef() {
        b3PrismaticJointDef def = new b3PrismaticJointDef();
        def.base = b3DefaultJointDef();
        return def;
    }

    public static b3WheelJointDef b3DefaultWheelJointDef() {
        b3WheelJointDef def = new b3WheelJointDef();
        def.base = b3DefaultJointDef();
        def.enableSuspensionSpring = true;
        def.suspensionHertz = 1.0f;
        def.suspensionDampingRatio = 0.7f;
        def.steeringHertz = 1.0f;
        def.steeringDampingRatio = 0.7f;
        return def;
    }

    public static b3ExplosionDef b3DefaultExplosionDef() {
        b3ExplosionDef def = new b3ExplosionDef();
        def.maskBits = B3_DEFAULT_MASK_BITS;
        return def;
    }

    private static b3JointDef b3DefaultJointDef() {
        b3JointDef def = new b3JointDef();
        def.localFrameA.q = b3Quat_identity.copy();
        def.localFrameB.q = b3Quat_identity.copy();
        def.forceThreshold = Float.MAX_VALUE;
        def.torqueThreshold = Float.MAX_VALUE;
        def.constraintHertz = 60.0f;
        def.constraintDampingRatio = 2.0f;
        def.drawScale = b3GetLengthUnitsPerMeter();
        def.internalValue = B3_SECRET_COOKIE;
        return def;
    }

    public static b3Filter b3DefaultFilter() {
        b3Filter filter = new b3Filter();
        filter.categoryBits = B3_DEFAULT_CATEGORY_BITS;
        filter.maskBits = B3_DEFAULT_MASK_BITS;
        return filter;
    }

    public static b3QueryFilter b3DefaultQueryFilter() {
        b3QueryFilter filter = new b3QueryFilter();
        filter.categoryBits = B3_DEFAULT_CATEGORY_BITS;
        filter.maskBits = B3_DEFAULT_MASK_BITS;
        return filter;
    }

    public static b3ShapeDef b3DefaultShapeDef() {
        float lengthUnits = b3GetLengthUnitsPerMeter();
        b3ShapeDef def = new b3ShapeDef();
        def.baseMaterial = b3DefaultSurfaceMaterial();
        def.density = 1000.0f / (lengthUnits * lengthUnits * lengthUnits);
        def.explosionScale = 1.0f;
        def.filter = b3DefaultFilter();
        def.updateBodyMass = true;
        def.invokeContactCreation = true;
        def.enableSpeculativeContact = true;
        def.internalValue = B3_SECRET_COOKIE;
        return def;
    }

    public static b3WorldId b3CreateWorld(b3WorldDef def) {
        return B3WorldPort.createWorld(def);
    }

    public static void b3DestroyWorld(b3WorldId worldId) {
        B3WorldPort.destroyWorld(worldId);
    }

    public static int b3GetWorldCount() {
        return B3WorldPort.getWorldCount();
    }

    public static int b3GetMaxWorldCount() {
        return B3WorldPort.getMaxWorldCount();
    }

    public static boolean b3World_IsValid(b3WorldId worldId) {
        return B3WorldPort.isValid(worldId);
    }

    public static void b3World_EnableSleeping(b3WorldId worldId, boolean flag) {
        B3WorldPort.enableSleeping(worldId, flag);
    }

    public static boolean b3World_IsSleepingEnabled(b3WorldId worldId) {
        return B3WorldPort.isSleepingEnabled(worldId);
    }

    public static void b3World_EnableContinuous(b3WorldId worldId, boolean flag) {
        B3WorldPort.enableContinuous(worldId, flag);
    }

    public static boolean b3World_IsContinuousEnabled(b3WorldId worldId) {
        return B3WorldPort.isContinuousEnabled(worldId);
    }

    public static void b3World_EnableWarmStarting(b3WorldId worldId, boolean flag) {
        B3WorldPort.enableWarmStarting(worldId, flag);
    }

    public static boolean b3World_IsWarmStartingEnabled(b3WorldId worldId) {
        return B3WorldPort.isWarmStartingEnabled(worldId);
    }

    public static int b3World_GetAwakeBodyCount(b3WorldId worldId) {
        return B3WorldPort.getAwakeBodyCount(worldId);
    }

    public static b3Profile b3World_GetProfile(b3WorldId worldId) {
        return B3WorldPort.getProfile(worldId);
    }

    public static b3Capacity b3World_GetMaxCapacity(b3WorldId worldId) {
        return B3WorldPort.getMaxCapacity(worldId);
    }

    public static void b3World_DumpMemoryStats(b3WorldId worldId) {
        B3WorldPort.dumpMemoryStats(worldId);
    }

    public static void b3World_DumpShapeBounds(b3WorldId worldId, int type) {
        B3WorldPort.dumpShapeBounds(worldId, type);
    }

    public static void b3World_DumpAwake(b3WorldId worldId) {
        B3WorldPort.dumpAwake(worldId);
    }

    public static void b3World_Dump(b3WorldId worldId) {
        B3WorldPort.dumpWorld(worldId);
    }

    public static void b3World_SetRestitutionThreshold(b3WorldId worldId, float value) {
        B3WorldPort.setRestitutionThreshold(worldId, value);
    }

    public static void b3World_SetRestitutionIterations(b3WorldId worldId, int iterations) {
        B3WorldPort.setRestitutionIterations(worldId, iterations);
    }

    public static int b3World_GetRestitutionIterations(b3WorldId worldId) {
        return B3WorldPort.getRestitutionIterations(worldId);
    }

    public static void b3World_EnableRestitutionPropagation(b3WorldId worldId, boolean enabled) {
        B3WorldPort.enableRestitutionPropagation(worldId, enabled);
    }

    public static boolean b3World_IsRestitutionPropagationEnabled(b3WorldId worldId) {
        return B3WorldPort.isRestitutionPropagationEnabled(worldId);
    }

    public static void b3World_SetIsotropicInertiaTolerance(b3WorldId worldId, float tolerance) {
        B3WorldPort.setIsotropicInertiaTolerance(worldId, tolerance);
    }

    public static float b3World_GetIsotropicInertiaTolerance(b3WorldId worldId) {
        return B3WorldPort.getIsotropicInertiaTolerance(worldId);
    }

    /**
     * Native-dispatch compatibility entry point. The Java Vector API species is
     * selected by backend settings. This call validates the world handle.
     *
     * @param worldId world to validate
     * @param enabled native dispatch preference, ignored by the Java solver
     */
    public static void b3World_EnableSSE2Fallback(b3WorldId worldId, boolean enabled) {
        B3WorldPort.getRestitutionIterations(worldId);
    }

    public static float b3World_GetRestitutionThreshold(b3WorldId worldId) {
        return B3WorldPort.getRestitutionThreshold(worldId);
    }

    public static void b3World_SetHitEventThreshold(b3WorldId worldId, float value) {
        B3WorldPort.setHitEventThreshold(worldId, value);
    }

    public static float b3World_GetHitEventThreshold(b3WorldId worldId) {
        return B3WorldPort.getHitEventThreshold(worldId);
    }

    public static void b3World_SetContactTuning(b3WorldId worldId, float hertz,
            float dampingRatio, float contactSpeed) {
        B3WorldPort.setContactTuning(worldId, hertz, dampingRatio, contactSpeed);
    }

    public static void b3World_SetContactRecycleDistance(b3WorldId worldId, float distance) {
        B3WorldPort.setContactRecycleDistance(worldId, distance);
    }

    public static float b3World_GetContactRecycleDistance(b3WorldId worldId) {
        return B3WorldPort.getContactRecycleDistance(worldId);
    }

    public static void b3World_SetMaximumLinearSpeed(b3WorldId worldId, float speed) {
        B3WorldPort.setMaximumLinearSpeed(worldId, speed);
    }

    public static float b3World_GetMaximumLinearSpeed(b3WorldId worldId) {
        return B3WorldPort.getMaximumLinearSpeed(worldId);
    }

    public static void b3World_SetGravity(b3WorldId worldId, b3Vec3 gravity) {
        B3WorldPort.setGravity(worldId, gravity);
    }

    public static b3Vec3 b3World_GetGravity(b3WorldId worldId) {
        return B3WorldPort.getGravity(worldId);
    }

    public static void b3World_Explode(b3WorldId worldId, b3ExplosionDef explosionDef) {
        B3WorldPort.explode(worldId, explosionDef);
    }

    public static void b3World_RebuildStaticTree(b3WorldId worldId) {
        B3WorldPort.rebuildStaticTree(worldId);
    }

    public static void b3World_EnableSpeculative(b3WorldId worldId, boolean flag) {
        B3WorldPort.enableSpeculative(worldId, flag);
    }

    public static void b3World_SetUserData(b3WorldId worldId, Object userData) {
        B3WorldPort.setUserData(worldId, userData);
    }

    public static Object b3World_GetUserData(b3WorldId worldId) {
        return B3WorldPort.getUserData(worldId);
    }

    public static void b3World_SetFrictionCallback(b3WorldId worldId, b3FrictionCallback callback) {
        B3WorldPort.setFrictionCallback(worldId, callback);
    }

    public static void b3World_SetRestitutionCallback(b3WorldId worldId, b3RestitutionCallback callback) {
        B3WorldPort.setRestitutionCallback(worldId, callback);
    }

    public static void b3World_SetCustomFilterCallback(b3WorldId worldId, b3CustomFilterFcn callback,
            Object context) {
        B3WorldPort.setCustomFilterCallback(worldId, callback, context);
    }

    public static void b3World_SetPreSolveCallback(b3WorldId worldId, b3PreSolveFcn callback,
            Object context) {
        B3WorldPort.setPreSolveCallback(worldId, callback, context);
    }

    public static void b3World_SetWorkerCount(b3WorldId worldId, int count) {
        B3WorldPort.setWorkerCount(worldId, count);
    }

    public static int b3World_GetWorkerCount(b3WorldId worldId) {
        return B3WorldPort.getWorkerCount(worldId);
    }

    public static b3BodyId b3CreateBody(b3WorldId worldId, b3BodyDef def) {
        return B3WorldPort.createBody(worldId, def);
    }

    public static void b3DestroyBody(b3BodyId bodyId) {
        B3WorldPort.destroyBody(bodyId);
    }

    public static boolean b3Body_IsValid(b3BodyId bodyId) {
        return B3WorldPort.isBodyValid(bodyId);
    }

    public static int b3Body_GetType(b3BodyId bodyId) {
        return B3WorldPort.getBodyType(bodyId);
    }

    public static void b3Body_SetType(b3BodyId bodyId, int type) {
        B3WorldPort.setBodyType(bodyId, type);
    }

    public static void b3Body_SetName(b3BodyId bodyId, String name) {
        B3WorldPort.setBodyName(bodyId, name);
    }

    public static String b3Body_GetName(b3BodyId bodyId) {
        return B3WorldPort.getBodyName(bodyId);
    }

    public static void b3Body_SetUserData(b3BodyId bodyId, Object userData) {
        B3WorldPort.setBodyUserData(bodyId, userData);
    }

    public static Object b3Body_GetUserData(b3BodyId bodyId) {
        return B3WorldPort.getBodyUserData(bodyId);
    }

    public static b3Pos b3Body_GetPosition(b3BodyId bodyId) {
        return B3WorldPort.getBodyPosition(bodyId);
    }

    public static void b3Body_GetPosition(b3BodyId bodyId, b3Pos output) {
        B3WorldPort.getBodyPosition(bodyId, output);
    }

    public static b3Quat b3Body_GetRotation(b3BodyId bodyId) {
        return B3WorldPort.getBodyRotation(bodyId);
    }

    public static void b3Body_GetRotation(b3BodyId bodyId, b3Quat output) {
        B3WorldPort.getBodyRotation(bodyId, output);
    }

    public static b3WorldTransform b3Body_GetTransform(b3BodyId bodyId) {
        return B3WorldPort.getBodyTransform(bodyId);
    }

    public static void b3Body_SetTransform(b3BodyId bodyId, b3Pos position, b3Quat rotation) {
        B3WorldPort.setBodyTransform(bodyId, position, rotation);
    }

    public static void b3Body_SetTargetTransform(b3BodyId bodyId, b3WorldTransform target,
            float timeStep, boolean wake) {
        B3WorldPort.setBodyTargetTransform(bodyId, target, timeStep, wake);
    }

    public static b3Vec3 b3Body_GetLocalPoint(b3BodyId bodyId, b3Pos worldPoint) {
        return B3WorldPort.getBodyLocalPoint(bodyId, worldPoint);
    }

    public static b3Pos b3Body_GetWorldPoint(b3BodyId bodyId, b3Vec3 localPoint) {
        return B3WorldPort.getBodyWorldPoint(bodyId, localPoint);
    }

    public static b3Vec3 b3Body_GetLocalVector(b3BodyId bodyId, b3Vec3 worldVector) {
        return B3WorldPort.getBodyLocalVector(bodyId, worldVector);
    }

    public static b3Vec3 b3Body_GetWorldVector(b3BodyId bodyId, b3Vec3 localVector) {
        return B3WorldPort.getBodyWorldVector(bodyId, localVector);
    }

    public static b3Vec3 b3Body_GetLinearVelocity(b3BodyId bodyId) {
        return B3WorldPort.getBodyLinearVelocity(bodyId);
    }

    public static void b3Body_GetLinearVelocity(b3BodyId bodyId, b3Vec3 output) {
        B3WorldPort.getBodyLinearVelocity(bodyId, output);
    }

    public static b3Vec3 b3Body_GetAngularVelocity(b3BodyId bodyId) {
        return B3WorldPort.getBodyAngularVelocity(bodyId);
    }

    public static void b3Body_GetAngularVelocity(b3BodyId bodyId, b3Vec3 output) {
        B3WorldPort.getBodyAngularVelocity(bodyId, output);
    }

    public static void b3Body_SetLinearVelocity(b3BodyId bodyId, b3Vec3 velocity) {
        B3WorldPort.setBodyLinearVelocity(bodyId, velocity);
    }

    public static void b3Body_SetAngularVelocity(b3BodyId bodyId, b3Vec3 velocity) {
        B3WorldPort.setBodyAngularVelocity(bodyId, velocity);
    }

    public static b3Vec3 b3Body_GetLocalPointVelocity(b3BodyId id, b3Vec3 point) {
        return B3WorldPort.getBodyLocalPointVelocity(id, point);
    }

    public static b3Vec3 b3Body_GetWorldPointVelocity(b3BodyId id, b3Pos point) {
        return B3WorldPort.getBodyWorldPointVelocity(id, point);
    }

    public static void b3Body_ApplyForce(b3BodyId id, b3Vec3 force, b3Pos point, boolean wake) {
        B3WorldPort.applyBodyForce(id, force, point, wake);
    }

    public static void b3Body_ApplyForceToCenter(b3BodyId id, b3Vec3 force, boolean wake) {
        B3WorldPort.applyBodyForceToCenter(id, force, wake);
    }

    public static void b3Body_ApplyTorque(b3BodyId id, b3Vec3 torque, boolean wake) {
        B3WorldPort.applyBodyTorque(id, torque, wake);
    }

    public static void b3Body_ApplyLinearImpulse(b3BodyId id, b3Vec3 impulse, b3Pos point, boolean wake) {
        B3WorldPort.applyBodyLinearImpulse(id, impulse, point, wake);
    }

    public static void b3Body_ApplyLinearImpulseToCenter(b3BodyId id, b3Vec3 impulse, boolean wake) {
        B3WorldPort.applyBodyLinearImpulseToCenter(id, impulse, wake);
    }

    public static void b3Body_ApplyAngularImpulse(b3BodyId id, b3Vec3 impulse, boolean wake) {
        B3WorldPort.applyBodyAngularImpulse(id, impulse, wake);
    }

    public static float b3Body_GetMass(b3BodyId bodyId) {
        return B3WorldPort.getBodyMass(bodyId);
    }

    public static b3Matrix3 b3Body_GetLocalRotationalInertia(b3BodyId bodyId) {
        return B3WorldPort.getBodyLocalInertia(bodyId);
    }

    public static float b3Body_GetInverseMass(b3BodyId bodyId) {
        return B3WorldPort.getBodyInverseMass(bodyId);
    }

    public static b3Matrix3 b3Body_GetWorldInverseRotationalInertia(b3BodyId bodyId) {
        return B3WorldPort.getBodyWorldInverseInertia(bodyId);
    }

    public static b3Vec3 b3Body_GetLocalCenterOfMass(b3BodyId bodyId) {
        return B3WorldPort.getBodyLocalCenter(bodyId);
    }

    public static b3Vec3 b3Body_GetLocalCenter(b3BodyId bodyId) {
        return B3WorldPort.getBodyLocalCenter(bodyId);
    }

    public static b3Pos b3Body_GetWorldCenterOfMass(b3BodyId bodyId) {
        return B3WorldPort.getBodyWorldCenter(bodyId);
    }

    public static b3Pos b3Body_GetWorldCenter(b3BodyId bodyId) {
        return B3WorldPort.getBodyWorldCenter(bodyId);
    }

    public static void b3Body_AllowFastRotation(b3BodyId bodyId, boolean enabled) {
        B3WorldPort.allowBodyFastRotation(bodyId, enabled);
    }

    public static boolean b3Body_IsFastRotationAllowed(b3BodyId bodyId) {
        return B3WorldPort.isBodyFastRotationAllowed(bodyId);
    }

    public static void b3Body_SetSafetyFactor(b3BodyId bodyId, float safetyFactor) {
        B3WorldPort.setBodySafetyFactor(bodyId, safetyFactor);
    }

    public static float b3Body_GetSafetyFactor(b3BodyId bodyId) {
        return B3WorldPort.getBodySafetyFactor(bodyId);
    }

    public static float b3Body_GetMinExtent(b3BodyId bodyId) {
        return B3WorldPort.getBodyMinExtent(bodyId);
    }

    public static b3Vec3 b3Body_GetMaxExtent(b3BodyId bodyId) {
        return B3WorldPort.getBodyMaxExtent(bodyId);
    }

    public static b3Vec3 b3Body_GetMaxExtentOrigin(b3BodyId bodyId) {
        return B3WorldPort.getBodyMaxExtentOrigin(bodyId);
    }

    public static void b3Body_SetMassData(b3BodyId bodyId, b3MassData massData) {
        B3WorldPort.setBodyMassData(bodyId, massData);
    }

    public static void b3Body_ApplyMassFromShapes(b3BodyId bodyId) {
        B3WorldPort.applyBodyMassFromShapes(bodyId);
    }

    public static b3MassData b3Body_GetMassData(b3BodyId bodyId) {
        return B3WorldPort.getBodyMassData(bodyId);
    }

    public static void b3Body_SetLinearDamping(b3BodyId bodyId, float value) {
        B3WorldPort.setBodyLinearDamping(bodyId, value);
    }

    public static float b3Body_GetLinearDamping(b3BodyId bodyId) {
        return B3WorldPort.getBodyLinearDamping(bodyId);
    }

    public static void b3Body_SetAngularDamping(b3BodyId bodyId, float value) {
        B3WorldPort.setBodyAngularDamping(bodyId, value);
    }

    public static float b3Body_GetAngularDamping(b3BodyId bodyId) {
        return B3WorldPort.getBodyAngularDamping(bodyId);
    }

    public static void b3Body_SetGravityScale(b3BodyId bodyId, float value) {
        B3WorldPort.setBodyGravityScale(bodyId, value);
    }

    public static float b3Body_GetGravityScale(b3BodyId bodyId) {
        return B3WorldPort.getBodyGravityScale(bodyId);
    }

    public static boolean b3Body_IsAwake(b3BodyId bodyId) {
        return B3WorldPort.isBodyAwake(bodyId);
    }

    public static void b3Body_SetAwake(b3BodyId bodyId, boolean awake) {
        B3WorldPort.setBodyAwake(bodyId, awake);
    }

    public static void b3Body_EnableSleep(b3BodyId bodyId, boolean flag) {
        B3WorldPort.enableBodySleep(bodyId, flag);
    }

    public static boolean b3Body_IsSleepEnabled(b3BodyId bodyId) {
        return B3WorldPort.isBodySleepEnabled(bodyId);
    }

    public static void b3Body_SetSleepThreshold(b3BodyId bodyId, float value) {
        B3WorldPort.setBodySleepThreshold(bodyId, value);
    }

    public static float b3Body_GetSleepThreshold(b3BodyId bodyId) {
        return B3WorldPort.getBodySleepThreshold(bodyId);
    }

    public static boolean b3Body_IsEnabled(b3BodyId bodyId) {
        return B3WorldPort.isBodyEnabled(bodyId);
    }

    public static void b3Body_Disable(b3BodyId bodyId) {
        B3WorldPort.disableBody(bodyId);
    }

    public static void b3Body_Enable(b3BodyId bodyId) {
        B3WorldPort.enableBody(bodyId);
    }

    /**
     * Locks or releases all angular axes, preserving the existing linear locks.
     * Enabling the lock clears angular velocity.
     *
     * @param bodyId body to update
     * @param fixed whether to lock rotation about all three axes
     */
    public static void b3Body_SetFixedRotation(b3BodyId bodyId, boolean fixed) {
        B3WorldPort.setFixedRotation(bodyId, fixed);
    }

    /**
     * Returns whether all three angular axes are locked.
     *
     * @param bodyId body to query
     * @return whether rotation is fixed
     */
    public static boolean b3Body_IsFixedRotation(b3BodyId bodyId) {
        return B3WorldPort.isFixedRotation(bodyId);
    }

    public static void b3Body_SetMotionLocks(b3BodyId bodyId, b3MotionLocks locks) {
        B3WorldPort.setBodyMotionLocks(bodyId, locks);
    }

    public static b3MotionLocks b3Body_GetMotionLocks(b3BodyId bodyId) {
        return B3WorldPort.getBodyMotionLocks(bodyId);
    }

    public static void b3Body_SetBullet(b3BodyId bodyId, boolean flag) {
        B3WorldPort.setBodyBullet(bodyId, flag);
    }

    public static boolean b3Body_IsBullet(b3BodyId bodyId) {
        return B3WorldPort.isBodyBullet(bodyId);
    }

    public static void b3Body_EnableContactRecycling(b3BodyId bodyId, boolean flag) {
        B3WorldPort.enableBodyContactRecycling(bodyId, flag);
    }

    public static boolean b3Body_IsContactRecyclingEnabled(b3BodyId bodyId) {
        return B3WorldPort.isBodyContactRecyclingEnabled(bodyId);
    }

    public static void b3Body_EnableHitEvents(b3BodyId bodyId, boolean flag) {
        B3WorldPort.enableBodyHitEvents(bodyId, flag);
    }

    public static b3WorldId b3Body_GetWorld(b3BodyId bodyId) {
        return B3WorldPort.getBodyWorld(bodyId);
    }

    public static int b3Body_GetShapeCount(b3BodyId bodyId) {
        return B3WorldPort.getBodyShapeCount(bodyId);
    }

    public static int b3Body_GetShapes(b3BodyId bodyId, b3ShapeId[] shapeArray, int capacity) {
        return B3WorldPort.getBodyShapes(bodyId, shapeArray, capacity);
    }

    public static int b3Body_GetJointCount(b3BodyId bodyId) {
        return B3WorldPort.getBodyJointCount(bodyId);
    }

    public static int b3Body_GetJoints(b3BodyId bodyId, b3JointId[] jointArray, int capacity) {
        return B3WorldPort.getBodyJoints(bodyId, jointArray, capacity);
    }

    public static int b3Body_GetContactCapacity(b3BodyId bodyId) {
        return B3WorldPort.getBodyContactCapacity(bodyId);
    }

    public static int b3Body_GetContactData(b3BodyId bodyId, b3ContactData[] data, int capacity) {
        return B3WorldPort.getBodyContactData(bodyId, data, capacity);
    }

    public static b3AABB b3Body_ComputeAABB(b3BodyId bodyId) {
        return B3WorldPort.computeBodyAabb(bodyId);
    }

    public static float b3Body_GetClosestPoint(b3BodyId bodyId, b3Vec3 result, b3Vec3 target) {
        return B3WorldPort.getBodyClosestPoint(bodyId, result, target);
    }

    public static b3BodyCastResult b3Body_CastRay(b3BodyId bodyId, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, float maxFraction, b3WorldTransform bodyTransform) {
        return B3WorldPort.castBodyRay(bodyId, origin, translation, filter, maxFraction, bodyTransform);
    }

    public static b3BodyCastResult b3Body_CastShape(b3BodyId bodyId, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, float maxFraction, boolean canEncroach,
            b3WorldTransform bodyTransform) {
        return B3WorldPort.castBodyShape(bodyId, origin, proxy, translation, filter, maxFraction, canEncroach,
                bodyTransform);
    }

    public static boolean b3Body_OverlapShape(b3BodyId bodyId, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3WorldTransform bodyTransform) {
        return B3WorldPort.overlapBodyShape(bodyId, origin, proxy, filter, bodyTransform);
    }

    public static int b3Body_CollideMover(b3BodyId bodyId, b3BodyPlaneResult[] bodyPlanes, int planeCapacity,
            b3Pos origin, b3Capsule mover, b3QueryFilter filter, b3WorldTransform bodyTransform) {
        return B3WorldPort.collideBodyMover(bodyId, bodyPlanes, planeCapacity, origin, mover, filter,
                bodyTransform);
    }

    /**
     * Sweep a mover against the body's convex shapes between two supplied poses.
     * Initial overlaps are skipped. The returned point is in world space.
     *
     * @param bodyId body to sweep against
     * @param origin world origin for the capsule coordinates
     * @param mover capsule at the start of the sweep
     * @param moverTranslation displacement of the capsule
     * @param filter collision filter
     * @param bodyTransform1 initial body pose
     * @param bodyTransform2 final body pose
     * @return time of impact and contact data
     */
    public static b3BodyTOIResult b3Body_TimeOfImpactMover(b3BodyId bodyId, b3Pos origin,
            b3Capsule mover, b3Vec3 moverTranslation, b3QueryFilter filter,
            b3WorldTransform bodyTransform1, b3WorldTransform bodyTransform2) {
        return B3WorldPort.timeOfImpactBodyMover(bodyId, origin, mover, moverTranslation,
                filter, bodyTransform1, bodyTransform2);
    }

    public static b3JointId b3CreateDistanceJoint(b3WorldId worldId, b3DistanceJointDef def) {
        return B3WorldPort.createDistanceJoint(worldId, def);
    }

    public static b3JointId b3CreateFilterJoint(b3WorldId worldId, b3FilterJointDef def) {
        return B3WorldPort.createFilterJoint(worldId, def);
    }

    public static b3JointId b3CreateTireJoint(b3WorldId worldId, b3TireJointDef def) {
        return B3WorldPort.createTireJoint(worldId, def);
    }

    public static void b3TireJoint_SetContact(b3JointId id, b3Vec3 localPointA, b3Vec3 normal) {
        B3WorldPort.setTireContact(id, localPointA, normal);
    }

    public static void b3TireJoint_SetBrakeForce(b3JointId id, float force) {
        B3WorldPort.setTireBrakeForce(id, force);
    }

    public static b3Vec3 b3TireJoint_GetNormal(b3JointId id) {
        return B3WorldPort.getTireNormal(id);
    }

    public static float b3TireJoint_GetBrakeForce(b3JointId id) {
        return B3WorldPort.getTireBrakeForce(id);
    }

    public static float b3TireJoint_GetSuspensionLength(b3JointId id) {
        return B3WorldPort.getTireSuspensionLength(id);
    }

    public static float b3TireJoint_GetNormalForce(b3JointId id) {
        return B3WorldPort.getTireNormalForce(id);
    }

    public static float b3TireJoint_GetLateralForce(b3JointId id) {
        return B3WorldPort.getTireLateralForce(id);
    }

    public static float b3TireJoint_GetRollingForce(b3JointId id) {
        return B3WorldPort.getTireRollingForce(id);
    }

    public static boolean b3TireJoint_IsSaturated(b3JointId id) {
        return B3WorldPort.isTireSaturated(id);
    }

    public static float b3TireJoint_GetSuspensionImpulse(b3JointId id) {
        return B3WorldPort.getTireSuspensionImpulse(id);
    }

    public static float b3TireJoint_GetStopImpulse(b3JointId id) {
        return B3WorldPort.getTireStopImpulse(id);
    }

    public static float b3TireJoint_GetLateralImpulse(b3JointId id) {
        return B3WorldPort.getTireLateralImpulse(id);
    }

    public static float b3TireJoint_GetRollingImpulse(b3JointId id) {
        return B3WorldPort.getTireRollingImpulse(id);
    }

    public static b3JointId b3CreateMotionLockJoint(b3WorldId worldId, b3MotionLockJointDef def) {
        return B3WorldPort.createMotionLockJoint(worldId, def);
    }

    public static void b3MotionLockJoint_EnableLinearLock(b3JointId id, int axis, boolean flag) {
        B3WorldPort.enableLinearLock(id, axis, flag);
    }

    public static boolean b3MotionLockJoint_IsLinearLockEnabled(b3JointId id, int axis) {
        return B3WorldPort.isLinearLockEnabled(id, axis);
    }

    public static void b3MotionLockJoint_EnableAngularLock(b3JointId id, boolean flag) {
        B3WorldPort.enableAngularLock(id, flag);
    }

    public static boolean b3MotionLockJoint_IsAngularLockEnabled(b3JointId id) {
        return B3WorldPort.isAngularLockEnabled(id);
    }

    public static b3JointId b3CreateMoverJoint(b3WorldId worldId, b3MoverJointDef def) {
        return B3WorldPort.createMoverJoint(worldId, def);
    }

    public static void b3MoverJoint_SetLinearVelocity(b3JointId id, b3Vec3 value) {
        B3WorldPort.setMoverLinearVelocity(id, value);
    }

    public static b3Vec3 b3MoverJoint_GetLinearVelocity(b3JointId id) {
        return B3WorldPort.getMoverLinearVelocity(id);
    }

    public static void b3MoverJoint_SetMaxVelocityForce(b3JointId id, float value) {
        B3WorldPort.setMoverMaxVelocityForce(id, value);
    }

    public static float b3MoverJoint_GetMaxVelocityForce(b3JointId id) {
        return B3WorldPort.getMoverMaxVelocityForce(id);
    }

    public static b3JointId b3CreatePogoJoint(b3WorldId worldId, b3PogoJointDef def) {
        return B3WorldPort.createPogoJoint(worldId, def);
    }

    public static void b3PogoJoint_SetNormal(b3JointId id, b3Vec3 value) {
        B3WorldPort.setPogoNormal(id, value);
    }

    public static b3Vec3 b3PogoJoint_GetNormal(b3JointId id) {
        return B3WorldPort.getPogoNormal(id);
    }

    public static void b3PogoJoint_SetRestLength(b3JointId id, float value) {
        B3WorldPort.setPogoRestLength(id, value);
    }

    public static float b3PogoJoint_GetRestLength(b3JointId id) {
        return B3WorldPort.getPogoRestLength(id);
    }

    public static void b3PogoJoint_SetSpringHertz(b3JointId id, float value) {
        B3WorldPort.setPogoSpringHertz(id, value);
    }

    public static float b3PogoJoint_GetSpringHertz(b3JointId id) {
        return B3WorldPort.getPogoSpringHertz(id);
    }

    public static void b3PogoJoint_SetSpringDampingRatio(b3JointId id, float value) {
        B3WorldPort.setPogoSpringDampingRatio(id, value);
    }

    public static float b3PogoJoint_GetSpringDampingRatio(b3JointId id) {
        return B3WorldPort.getPogoSpringDampingRatio(id);
    }

    public static void b3PogoJoint_SetMaxTensionForce(b3JointId id, float value) {
        B3WorldPort.setPogoMaxTensionForce(id, value);
    }

    public static float b3PogoJoint_GetMaxTensionForce(b3JointId id) {
        return B3WorldPort.getPogoMaxTensionForce(id);
    }

    public static void b3PogoJoint_SetMaxCompressionForce(b3JointId id, float value) {
        B3WorldPort.setPogoMaxCompressionForce(id, value);
    }

    public static float b3PogoJoint_GetMaxCompressionForce(b3JointId id) {
        return B3WorldPort.getPogoMaxCompressionForce(id);
    }

    public static float b3PogoJoint_GetCurrentSpeed(b3JointId id) {
        return B3WorldPort.getPogoCurrentSpeed(id);
    }

    public static float b3PogoJoint_GetImpulse(b3JointId id) {
        return B3WorldPort.getPogoImpulse(id);
    }

    public static float b3PogoJoint_GetCurrentLength(b3JointId id) {
        return B3WorldPort.getPogoCurrentLength(id);
    }

    public static b3JointId b3CreateMotorJoint(b3WorldId worldId, b3MotorJointDef def) {
        return B3WorldPort.createMotorJoint(worldId, def);
    }

    public static b3JointId b3CreateParallelJoint(b3WorldId worldId, b3ParallelJointDef def) {
        return B3WorldPort.createParallelJoint(worldId, def);
    }

    public static b3JointId b3CreateWeldJoint(b3WorldId worldId, b3WeldJointDef def) {
        return B3WorldPort.createWeldJoint(worldId, def);
    }

    public static b3JointId b3CreateSphericalJoint(b3WorldId worldId, b3SphericalJointDef def) {
        return B3WorldPort.createSphericalJoint(worldId, def);
    }

    public static b3JointId b3CreateRevoluteJoint(b3WorldId worldId, b3RevoluteJointDef def) {
        return B3WorldPort.createRevoluteJoint(worldId, def);
    }

    public static b3JointId b3CreatePrismaticJoint(b3WorldId worldId, b3PrismaticJointDef def) {
        return B3WorldPort.createPrismaticJoint(worldId, def);
    }

    public static b3JointId b3CreateWheelJoint(b3WorldId worldId, b3WheelJointDef def) {
        return B3WorldPort.createWheelJoint(worldId, def);
    }

    public static void b3DestroyJoint(b3JointId jointId, boolean wakeAttached) {
        B3WorldPort.destroyJoint(jointId, wakeAttached);
    }

    public static boolean b3Joint_IsAwake(b3JointId jointId) {
        return B3WorldPort.isJointAwake(jointId);
    }

    public static boolean b3Joint_IsValid(b3JointId jointId) {
        return B3WorldPort.isJointValid(jointId);
    }

    public static int b3Joint_GetType(b3JointId jointId) {
        return B3WorldPort.getJointType(jointId);
    }

    public static b3BodyId b3Joint_GetBodyA(b3JointId jointId) {
        return B3WorldPort.getJointBodyA(jointId);
    }

    public static b3BodyId b3Joint_GetBodyB(b3JointId jointId) {
        return B3WorldPort.getJointBodyB(jointId);
    }

    public static b3WorldId b3Joint_GetWorld(b3JointId jointId) {
        return B3WorldPort.getJointWorld(jointId);
    }

    public static void b3Joint_SetLocalFrameA(b3JointId jointId, b3Transform frame) {
        B3WorldPort.setJointLocalFrameA(jointId, frame);
    }

    public static b3Transform b3Joint_GetLocalFrameA(b3JointId jointId) {
        return B3WorldPort.getJointLocalFrameA(jointId);
    }

    public static void b3Joint_SetLocalFrameB(b3JointId jointId, b3Transform frame) {
        B3WorldPort.setJointLocalFrameB(jointId, frame);
    }

    public static b3Transform b3Joint_GetLocalFrameB(b3JointId jointId) {
        return B3WorldPort.getJointLocalFrameB(jointId);
    }

    public static void b3Joint_SetCollideConnected(b3JointId jointId, boolean collide) {
        B3WorldPort.setJointCollideConnected(jointId, collide);
    }

    public static boolean b3Joint_GetCollideConnected(b3JointId jointId) {
        return B3WorldPort.getJointCollideConnected(jointId);
    }

    public static void b3Joint_SetUserData(b3JointId jointId, Object userData) {
        B3WorldPort.setJointUserData(jointId, userData);
    }

    public static Object b3Joint_GetUserData(b3JointId jointId) {
        return B3WorldPort.getJointUserData(jointId);
    }

    public static void b3Joint_WakeBodies(b3JointId jointId) {
        B3WorldPort.wakeJointBodies(jointId);
    }

    public static b3Vec3 b3Joint_GetConstraintForce(b3JointId jointId) {
        return B3WorldPort.getJointConstraintForce(jointId);
    }

    public static b3Vec3 b3Joint_GetConstraintTorque(b3JointId jointId) {
        return B3WorldPort.getJointConstraintTorque(jointId);
    }

    public static float b3Joint_GetLinearSeparation(b3JointId jointId) {
        return B3WorldPort.getJointLinearSeparation(jointId);
    }

    public static float b3Joint_GetAngularSeparation(b3JointId jointId) {
        return B3WorldPort.getJointAngularSeparation(jointId);
    }

    public static void b3Joint_SetConstraintTuning(b3JointId jointId, float hertz, float dampingRatio) {
        B3WorldPort.setJointConstraintTuning(jointId, hertz, dampingRatio);
    }

    public static void b3Joint_GetConstraintTuning(b3JointId jointId, float[] hertz, float[] dampingRatio) {
        B3WorldPort.getJointConstraintTuning(jointId, hertz, dampingRatio);
    }

    public static void b3Joint_SetForceThreshold(b3JointId jointId, float threshold) {
        B3WorldPort.setJointForceThreshold(jointId, threshold);
    }

    public static float b3Joint_GetForceThreshold(b3JointId jointId) {
        return B3WorldPort.getJointForceThreshold(jointId);
    }

    public static void b3Joint_SetTorqueThreshold(b3JointId jointId, float threshold) {
        B3WorldPort.setJointTorqueThreshold(jointId, threshold);
    }

    public static float b3Joint_GetTorqueThreshold(b3JointId jointId) {
        return B3WorldPort.getJointTorqueThreshold(jointId);
    }

    public static void b3DistanceJoint_SetLength(b3JointId jointId, float length) {
        B3WorldPort.setDistanceJointLength(jointId, length);
    }

    public static float b3DistanceJoint_GetLength(b3JointId jointId) {
        return B3WorldPort.getDistanceJointLength(jointId);
    }

    public static void b3DistanceJoint_EnableSpring(b3JointId jointId, boolean enable) {
        B3WorldPort.enableDistanceJointSpring(jointId, enable);
    }

    public static boolean b3DistanceJoint_IsSpringEnabled(b3JointId jointId) {
        return B3WorldPort.isDistanceJointSpringEnabled(jointId);
    }

    public static void b3DistanceJoint_SetSpringForceRange(b3JointId jointId, float lower, float upper) {
        B3WorldPort.setDistanceJointSpringForceRange(jointId, lower, upper);
    }

    public static void b3DistanceJoint_GetSpringForceRange(b3JointId jointId, float[] lower, float[] upper) {
        B3WorldPort.getDistanceJointSpringForceRange(jointId, lower, upper);
    }

    public static void b3DistanceJoint_SetSpringHertz(b3JointId jointId, float hertz) {
        B3WorldPort.setDistanceJointSpringHertz(jointId, hertz);
    }

    public static float b3DistanceJoint_GetSpringHertz(b3JointId jointId) {
        return B3WorldPort.getDistanceJointSpringHertz(jointId);
    }

    public static void b3DistanceJoint_SetSpringDampingRatio(b3JointId jointId, float ratio) {
        B3WorldPort.setDistanceJointSpringDampingRatio(jointId, ratio);
    }

    public static float b3DistanceJoint_GetSpringDampingRatio(b3JointId jointId) {
        return B3WorldPort.getDistanceJointSpringDampingRatio(jointId);
    }

    public static void b3DistanceJoint_EnableLimit(b3JointId jointId, boolean enable) {
        B3WorldPort.enableDistanceJointLimit(jointId, enable);
    }

    public static boolean b3DistanceJoint_IsLimitEnabled(b3JointId jointId) {
        return B3WorldPort.isDistanceJointLimitEnabled(jointId);
    }

    public static void b3DistanceJoint_SetLengthRange(b3JointId jointId, float min, float max) {
        B3WorldPort.setDistanceJointLengthRange(jointId, min, max);
    }

    public static float b3DistanceJoint_GetMinLength(b3JointId jointId) {
        return B3WorldPort.getDistanceJointMinLength(jointId);
    }

    public static float b3DistanceJoint_GetMaxLength(b3JointId jointId) {
        return B3WorldPort.getDistanceJointMaxLength(jointId);
    }

    public static float b3DistanceJoint_GetCurrentLength(b3JointId jointId) {
        return B3WorldPort.getDistanceJointCurrentLength(jointId);
    }

    public static void b3DistanceJoint_EnableMotor(b3JointId jointId, boolean enable) {
        B3WorldPort.enableDistanceJointMotor(jointId, enable);
    }

    public static boolean b3DistanceJoint_IsMotorEnabled(b3JointId jointId) {
        return B3WorldPort.isDistanceJointMotorEnabled(jointId);
    }

    public static void b3DistanceJoint_SetMotorSpeed(b3JointId jointId, float speed) {
        B3WorldPort.setDistanceJointMotorSpeed(jointId, speed);
    }

    public static float b3DistanceJoint_GetMotorSpeed(b3JointId jointId) {
        return B3WorldPort.getDistanceJointMotorSpeed(jointId);
    }

    public static void b3DistanceJoint_SetMaxMotorForce(b3JointId jointId, float force) {
        B3WorldPort.setDistanceJointMaxMotorForce(jointId, force);
    }

    public static float b3DistanceJoint_GetMaxMotorForce(b3JointId jointId) {
        return B3WorldPort.getDistanceJointMaxMotorForce(jointId);
    }

    public static float b3DistanceJoint_GetMotorForce(b3JointId jointId) {
        return B3WorldPort.getDistanceJointMotorForce(jointId);
    }

    public static void b3MotorJoint_SetLinearVelocity(b3JointId id, b3Vec3 value) {
        B3WorldPort.setMotorJointLinearVelocity(id, value);
    }

    public static b3Vec3 b3MotorJoint_GetLinearVelocity(b3JointId id) {
        return B3WorldPort.getMotorJointLinearVelocity(id);
    }

    public static void b3MotorJoint_SetAngularVelocity(b3JointId id, b3Vec3 value) {
        B3WorldPort.setMotorJointAngularVelocity(id, value);
    }

    public static b3Vec3 b3MotorJoint_GetAngularVelocity(b3JointId id) {
        return B3WorldPort.getMotorJointAngularVelocity(id);
    }

    public static void b3MotorJoint_SetMaxVelocityForce(b3JointId id, float value) {
        B3WorldPort.setMotorJointMaxVelocityForce(id, value);
    }

    public static float b3MotorJoint_GetMaxVelocityForce(b3JointId id) {
        return B3WorldPort.getMotorJointMaxVelocityForce(id);
    }

    public static void b3MotorJoint_SetMaxVelocityTorque(b3JointId id, float value) {
        B3WorldPort.setMotorJointMaxVelocityTorque(id, value);
    }

    public static float b3MotorJoint_GetMaxVelocityTorque(b3JointId id) {
        return B3WorldPort.getMotorJointMaxVelocityTorque(id);
    }

    public static void b3MotorJoint_SetLinearHertz(b3JointId id, float value) {
        B3WorldPort.setMotorJointLinearHertz(id, value);
    }

    public static float b3MotorJoint_GetLinearHertz(b3JointId id) {
        return B3WorldPort.getMotorJointLinearHertz(id);
    }

    public static void b3MotorJoint_SetLinearDampingRatio(b3JointId id, float value) {
        B3WorldPort.setMotorJointLinearDampingRatio(id, value);
    }

    public static float b3MotorJoint_GetLinearDampingRatio(b3JointId id) {
        return B3WorldPort.getMotorJointLinearDampingRatio(id);
    }

    public static void b3MotorJoint_SetAngularHertz(b3JointId id, float value) {
        B3WorldPort.setMotorJointAngularHertz(id, value);
    }

    public static float b3MotorJoint_GetAngularHertz(b3JointId id) {
        return B3WorldPort.getMotorJointAngularHertz(id);
    }

    public static void b3MotorJoint_SetAngularDampingRatio(b3JointId id, float value) {
        B3WorldPort.setMotorJointAngularDampingRatio(id, value);
    }

    public static float b3MotorJoint_GetAngularDampingRatio(b3JointId id) {
        return B3WorldPort.getMotorJointAngularDampingRatio(id);
    }

    public static void b3MotorJoint_SetMaxSpringForce(b3JointId id, float value) {
        B3WorldPort.setMotorJointMaxSpringForce(id, value);
    }

    public static float b3MotorJoint_GetMaxSpringForce(b3JointId id) {
        return B3WorldPort.getMotorJointMaxSpringForce(id);
    }

    public static void b3MotorJoint_SetMaxSpringTorque(b3JointId id, float value) {
        B3WorldPort.setMotorJointMaxSpringTorque(id, value);
    }

    public static float b3MotorJoint_GetMaxSpringTorque(b3JointId id) {
        return B3WorldPort.getMotorJointMaxSpringTorque(id);
    }

    public static void b3ParallelJoint_SetSpringHertz(b3JointId id, float value) {
        B3WorldPort.setParallelJointHertz(id, value);
    }

    public static float b3ParallelJoint_GetSpringHertz(b3JointId id) {
        return B3WorldPort.getParallelJointHertz(id);
    }

    public static void b3ParallelJoint_SetSpringDampingRatio(b3JointId id, float value) {
        B3WorldPort.setParallelJointDampingRatio(id, value);
    }

    public static float b3ParallelJoint_GetSpringDampingRatio(b3JointId id) {
        return B3WorldPort.getParallelJointDampingRatio(id);
    }

    public static void b3ParallelJoint_SetMaxTorque(b3JointId id, float value) {
        B3WorldPort.setParallelJointMaxTorque(id, value);
    }

    public static float b3ParallelJoint_GetMaxTorque(b3JointId id) {
        return B3WorldPort.getParallelJointMaxTorque(id);
    }

    public static void b3WeldJoint_SetLinearHertz(b3JointId id, float v) {
        B3WorldPort.setWeldLinearHertz(id, v);
    }

    public static float b3WeldJoint_GetLinearHertz(b3JointId id) {
        return B3WorldPort.getWeldLinearHertz(id);
    }

    public static void b3WeldJoint_SetLinearDampingRatio(b3JointId id, float v) {
        B3WorldPort.setWeldLinearDamping(id, v);
    }

    public static float b3WeldJoint_GetLinearDampingRatio(b3JointId id) {
        return B3WorldPort.getWeldLinearDamping(id);
    }

    public static void b3WeldJoint_SetAngularHertz(b3JointId id, float v) {
        B3WorldPort.setWeldAngularHertz(id, v);
    }

    public static float b3WeldJoint_GetAngularHertz(b3JointId id) {
        return B3WorldPort.getWeldAngularHertz(id);
    }

    public static void b3WeldJoint_SetAngularDampingRatio(b3JointId id, float v) {
        B3WorldPort.setWeldAngularDamping(id, v);
    }

    public static float b3WeldJoint_GetAngularDampingRatio(b3JointId id) {
        return B3WorldPort.getWeldAngularDamping(id);
    }

    public static void b3SphericalJoint_EnableConeLimit(b3JointId id, boolean v) {
        B3WorldPort.enableSphericalCone(id, v);
    }

    public static boolean b3SphericalJoint_IsConeLimitEnabled(b3JointId id) {
        return B3WorldPort.isSphericalConeEnabled(id);
    }

    public static float b3SphericalJoint_GetConeLimit(b3JointId id) {
        return B3WorldPort.getSphericalConeLimit(id);
    }

    public static void b3SphericalJoint_SetConeLimit(b3JointId id, float v) {
        B3WorldPort.setSphericalConeLimit(id, v);
    }

    public static float b3SphericalJoint_GetConeAngle(b3JointId id) {
        return B3WorldPort.getSphericalConeAngle(id);
    }

    public static void b3SphericalJoint_EnableTwistLimit(b3JointId id, boolean v) {
        B3WorldPort.enableSphericalTwist(id, v);
    }

    public static boolean b3SphericalJoint_IsTwistLimitEnabled(b3JointId id) {
        return B3WorldPort.isSphericalTwistEnabled(id);
    }

    public static float b3SphericalJoint_GetLowerTwistLimit(b3JointId id) {
        return B3WorldPort.getSphericalLowerTwist(id);
    }

    public static float b3SphericalJoint_GetUpperTwistLimit(b3JointId id) {
        return B3WorldPort.getSphericalUpperTwist(id);
    }

    public static void b3SphericalJoint_SetTwistLimits(b3JointId id, float lo, float hi) {
        B3WorldPort.setSphericalTwistLimits(id, lo, hi);
    }

    public static float b3SphericalJoint_GetTwistAngle(b3JointId id) {
        return B3WorldPort.getSphericalTwistAngle(id);
    }

    public static void b3SphericalJoint_EnableSpring(b3JointId id, boolean v) {
        B3WorldPort.enableSphericalSpring(id, v);
    }

    public static boolean b3SphericalJoint_IsSpringEnabled(b3JointId id) {
        return B3WorldPort.isSphericalSpringEnabled(id);
    }

    public static void b3SphericalJoint_SetSpringHertz(b3JointId id, float v) {
        B3WorldPort.setSphericalHertz(id, v);
    }

    public static float b3SphericalJoint_GetSpringHertz(b3JointId id) {
        return B3WorldPort.getSphericalHertz(id);
    }

    public static void b3SphericalJoint_SetSpringDampingRatio(b3JointId id, float v) {
        B3WorldPort.setSphericalDamping(id, v);
    }

    public static float b3SphericalJoint_GetSpringDampingRatio(b3JointId id) {
        return B3WorldPort.getSphericalDamping(id);
    }

    public static void b3SphericalJoint_SetTargetRotation(b3JointId id, b3Quat q) {
        B3WorldPort.setSphericalTarget(id, q);
    }

    public static b3Quat b3SphericalJoint_GetTargetRotation(b3JointId id) {
        return B3WorldPort.getSphericalTarget(id);
    }

    public static void b3SphericalJoint_EnableMotor(b3JointId id, boolean v) {
        B3WorldPort.enableSphericalMotor(id, v);
    }

    public static boolean b3SphericalJoint_IsMotorEnabled(b3JointId id) {
        return B3WorldPort.isSphericalMotorEnabled(id);
    }

    public static void b3SphericalJoint_SetMotorVelocity(b3JointId id, b3Vec3 v) {
        B3WorldPort.setSphericalMotorVelocity(id, v);
    }

    public static b3Vec3 b3SphericalJoint_GetMotorVelocity(b3JointId id) {
        return B3WorldPort.getSphericalMotorVelocity(id);
    }

    public static b3Vec3 b3SphericalJoint_GetMotorTorque(b3JointId id) {
        return B3WorldPort.getSphericalMotorTorque(id);
    }

    public static void b3SphericalJoint_SetMaxMotorTorque(b3JointId id, float v) {
        B3WorldPort.setSphericalMaxMotorTorque(id, v);
    }

    public static float b3SphericalJoint_GetMaxMotorTorque(b3JointId id) {
        return B3WorldPort.getSphericalMaxMotorTorque(id);
    }

    public static void b3RevoluteJoint_EnableSpring(b3JointId id, boolean v) {
        B3WorldPort.enableRevoluteSpring(id, v);
    }

    public static boolean b3RevoluteJoint_IsSpringEnabled(b3JointId id) {
        return B3WorldPort.isRevoluteSpringEnabled(id);
    }

    public static void b3RevoluteJoint_SetSpringHertz(b3JointId id, float v) {
        B3WorldPort.setRevoluteHertz(id, v);
    }

    public static float b3RevoluteJoint_GetSpringHertz(b3JointId id) {
        return B3WorldPort.getRevoluteHertz(id);
    }

    public static void b3RevoluteJoint_SetSpringDampingRatio(b3JointId id, float v) {
        B3WorldPort.setRevoluteDamping(id, v);
    }

    public static float b3RevoluteJoint_GetSpringDampingRatio(b3JointId id) {
        return B3WorldPort.getRevoluteDamping(id);
    }

    public static void b3RevoluteJoint_SetTargetAngle(b3JointId id, float v) {
        B3WorldPort.setRevoluteTarget(id, v);
    }

    public static float b3RevoluteJoint_GetTargetAngle(b3JointId id) {
        return B3WorldPort.getRevoluteTarget(id);
    }

    public static float b3RevoluteJoint_GetAngle(b3JointId id) {
        return B3WorldPort.getRevoluteAngle(id);
    }

    public static void b3RevoluteJoint_EnableLimit(b3JointId id, boolean v) {
        B3WorldPort.enableRevoluteLimit(id, v);
    }

    public static boolean b3RevoluteJoint_IsLimitEnabled(b3JointId id) {
        return B3WorldPort.isRevoluteLimitEnabled(id);
    }

    public static float b3RevoluteJoint_GetLowerLimit(b3JointId id) {
        return B3WorldPort.getRevoluteLower(id);
    }

    public static float b3RevoluteJoint_GetUpperLimit(b3JointId id) {
        return B3WorldPort.getRevoluteUpper(id);
    }

    public static void b3RevoluteJoint_SetLimits(b3JointId id, float lo, float hi) {
        B3WorldPort.setRevoluteLimits(id, lo, hi);
    }

    public static void b3RevoluteJoint_EnableMotor(b3JointId id, boolean v) {
        B3WorldPort.enableRevoluteMotor(id, v);
    }

    public static boolean b3RevoluteJoint_IsMotorEnabled(b3JointId id) {
        return B3WorldPort.isRevoluteMotorEnabled(id);
    }

    public static void b3RevoluteJoint_SetMotorSpeed(b3JointId id, float v) {
        B3WorldPort.setRevoluteMotorSpeed(id, v);
    }

    public static float b3RevoluteJoint_GetMotorSpeed(b3JointId id) {
        return B3WorldPort.getRevoluteMotorSpeed(id);
    }

    public static float b3RevoluteJoint_GetMotorTorque(b3JointId id) {
        return B3WorldPort.getRevoluteMotorTorque(id);
    }

    public static void b3RevoluteJoint_SetMaxSpringTorque(b3JointId id, float torque) {
        B3WorldPort.setRevoluteMaxSpringTorque(id, torque);
    }

    public static float b3RevoluteJoint_GetMaxSpringTorque(b3JointId id) {
        return B3WorldPort.getRevoluteMaxSpringTorque(id);
    }

    public static void b3RevoluteJoint_SetMaxMotorTorque(b3JointId id, float v) {
        B3WorldPort.setRevoluteMaxMotorTorque(id, v);
    }

    public static float b3RevoluteJoint_GetMaxMotorTorque(b3JointId id) {
        return B3WorldPort.getRevoluteMaxMotorTorque(id);
    }

    public static void b3PrismaticJoint_EnableSpring(b3JointId id, boolean v) {
        B3WorldPort.enablePrismaticSpring(id, v);
    }

    public static boolean b3PrismaticJoint_IsSpringEnabled(b3JointId id) {
        return B3WorldPort.isPrismaticSpringEnabled(id);
    }

    public static void b3PrismaticJoint_SetSpringHertz(b3JointId id, float v) {
        B3WorldPort.setPrismaticHertz(id, v);
    }

    public static float b3PrismaticJoint_GetSpringHertz(b3JointId id) {
        return B3WorldPort.getPrismaticHertz(id);
    }

    public static void b3PrismaticJoint_SetSpringDampingRatio(b3JointId id, float v) {
        B3WorldPort.setPrismaticDamping(id, v);
    }

    public static float b3PrismaticJoint_GetSpringDampingRatio(b3JointId id) {
        return B3WorldPort.getPrismaticDamping(id);
    }

    public static void b3PrismaticJoint_SetTargetTranslation(b3JointId id, float v) {
        B3WorldPort.setPrismaticTarget(id, v);
    }

    public static float b3PrismaticJoint_GetTargetTranslation(b3JointId id) {
        return B3WorldPort.getPrismaticTarget(id);
    }

    public static void b3PrismaticJoint_EnableLimit(b3JointId id, boolean v) {
        B3WorldPort.enablePrismaticLimit(id, v);
    }

    public static boolean b3PrismaticJoint_IsLimitEnabled(b3JointId id) {
        return B3WorldPort.isPrismaticLimitEnabled(id);
    }

    public static float b3PrismaticJoint_GetLowerLimit(b3JointId id) {
        return B3WorldPort.getPrismaticLower(id);
    }

    public static float b3PrismaticJoint_GetUpperLimit(b3JointId id) {
        return B3WorldPort.getPrismaticUpper(id);
    }

    public static void b3PrismaticJoint_SetLimits(b3JointId id, float lo, float hi) {
        B3WorldPort.setPrismaticLimits(id, lo, hi);
    }

    public static void b3PrismaticJoint_EnableMotor(b3JointId id, boolean v) {
        B3WorldPort.enablePrismaticMotor(id, v);
    }

    public static boolean b3PrismaticJoint_IsMotorEnabled(b3JointId id) {
        return B3WorldPort.isPrismaticMotorEnabled(id);
    }

    public static void b3PrismaticJoint_SetMotorSpeed(b3JointId id, float v) {
        B3WorldPort.setPrismaticMotorSpeed(id, v);
    }

    public static float b3PrismaticJoint_GetMotorSpeed(b3JointId id) {
        return B3WorldPort.getPrismaticMotorSpeed(id);
    }

    public static void b3PrismaticJoint_SetMaxMotorForce(b3JointId id, float v) {
        B3WorldPort.setPrismaticMaxMotorForce(id, v);
    }

    public static float b3PrismaticJoint_GetMaxMotorForce(b3JointId id) {
        return B3WorldPort.getPrismaticMaxMotorForce(id);
    }

    public static float b3PrismaticJoint_GetMotorForce(b3JointId id) {
        return B3WorldPort.getPrismaticMotorForce(id);
    }

    public static float b3PrismaticJoint_GetTranslation(b3JointId id) {
        return B3WorldPort.getPrismaticTranslation(id);
    }

    public static float b3PrismaticJoint_GetSpeed(b3JointId id) {
        return B3WorldPort.getPrismaticSpeed(id);
    }

    public static void b3WheelJoint_EnableSuspension(b3JointId id, boolean v) {
        B3WorldPort.enableWheelSuspension(id, v);
    }

    public static boolean b3WheelJoint_IsSuspensionEnabled(b3JointId id) {
        return B3WorldPort.isWheelSuspensionEnabled(id);
    }

    public static void b3WheelJoint_SetSuspensionHertz(b3JointId id, float v) {
        B3WorldPort.setWheelSuspensionHertz(id, v);
    }

    public static float b3WheelJoint_GetSuspensionHertz(b3JointId id) {
        return B3WorldPort.getWheelSuspensionHertz(id);
    }

    public static void b3WheelJoint_SetSuspensionDampingRatio(b3JointId id, float v) {
        B3WorldPort.setWheelSuspensionDamping(id, v);
    }

    public static float b3WheelJoint_GetSuspensionDampingRatio(b3JointId id) {
        return B3WorldPort.getWheelSuspensionDamping(id);
    }

    public static void b3WheelJoint_EnableSuspensionLimit(b3JointId id, boolean v) {
        B3WorldPort.enableWheelSuspensionLimit(id, v);
    }

    public static boolean b3WheelJoint_IsSuspensionLimitEnabled(b3JointId id) {
        return B3WorldPort.isWheelSuspensionLimitEnabled(id);
    }

    public static float b3WheelJoint_GetLowerSuspensionLimit(b3JointId id) {
        return B3WorldPort.getWheelLowerSuspensionLimit(id);
    }

    public static float b3WheelJoint_GetUpperSuspensionLimit(b3JointId id) {
        return B3WorldPort.getWheelUpperSuspensionLimit(id);
    }

    public static void b3WheelJoint_SetSuspensionLimits(b3JointId id, float lo, float hi) {
        B3WorldPort.setWheelSuspensionLimits(id, lo, hi);
    }

    public static void b3WheelJoint_EnableSpinMotor(b3JointId id, boolean v) {
        B3WorldPort.enableWheelSpinMotor(id, v);
    }

    public static boolean b3WheelJoint_IsSpinMotorEnabled(b3JointId id) {
        return B3WorldPort.isWheelSpinMotorEnabled(id);
    }

    public static void b3WheelJoint_SetSpinMotorSpeed(b3JointId id, float v) {
        B3WorldPort.setWheelSpinMotorSpeed(id, v);
    }

    public static float b3WheelJoint_GetSpinMotorSpeed(b3JointId id) {
        return B3WorldPort.getWheelSpinMotorSpeed(id);
    }

    public static void b3WheelJoint_SetMaxSpinTorque(b3JointId id, float v) {
        B3WorldPort.setWheelMaxSpinTorque(id, v);
    }

    public static float b3WheelJoint_GetMaxSpinTorque(b3JointId id) {
        return B3WorldPort.getWheelMaxSpinTorque(id);
    }

    public static float b3WheelJoint_GetSpinSpeed(b3JointId id) {
        return B3WorldPort.getWheelSpinSpeed(id);
    }

    public static float b3WheelJoint_GetSpinTorque(b3JointId id) {
        return B3WorldPort.getWheelSpinTorque(id);
    }

    public static void b3WheelJoint_EnableSteering(b3JointId id, boolean v) {
        B3WorldPort.enableWheelSteering(id, v);
    }

    public static boolean b3WheelJoint_IsSteeringEnabled(b3JointId id) {
        return B3WorldPort.isWheelSteeringEnabled(id);
    }

    public static void b3WheelJoint_SetSteeringHertz(b3JointId id, float v) {
        B3WorldPort.setWheelSteeringHertz(id, v);
    }

    public static float b3WheelJoint_GetSteeringHertz(b3JointId id) {
        return B3WorldPort.getWheelSteeringHertz(id);
    }

    public static void b3WheelJoint_SetSteeringDampingRatio(b3JointId id, float v) {
        B3WorldPort.setWheelSteeringDamping(id, v);
    }

    public static float b3WheelJoint_GetSteeringDampingRatio(b3JointId id) {
        return B3WorldPort.getWheelSteeringDamping(id);
    }

    public static void b3WheelJoint_SetMaxSteeringTorque(b3JointId id, float v) {
        B3WorldPort.setWheelMaxSteeringTorque(id, v);
    }

    public static float b3WheelJoint_GetMaxSteeringTorque(b3JointId id) {
        return B3WorldPort.getWheelMaxSteeringTorque(id);
    }

    public static void b3WheelJoint_EnableSteeringLimit(b3JointId id, boolean v) {
        B3WorldPort.enableWheelSteeringLimit(id, v);
    }

    public static boolean b3WheelJoint_IsSteeringLimitEnabled(b3JointId id) {
        return B3WorldPort.isWheelSteeringLimitEnabled(id);
    }

    public static float b3WheelJoint_GetLowerSteeringLimit(b3JointId id) {
        return B3WorldPort.getWheelLowerSteeringLimit(id);
    }

    public static float b3WheelJoint_GetUpperSteeringLimit(b3JointId id) {
        return B3WorldPort.getWheelUpperSteeringLimit(id);
    }

    public static void b3WheelJoint_SetSteeringLimits(b3JointId id, float lo, float hi) {
        B3WorldPort.setWheelSteeringLimits(id, lo, hi);
    }

    public static void b3WheelJoint_SetTargetSteeringAngle(b3JointId id, float v) {
        B3WorldPort.setWheelTargetSteeringAngle(id, v);
    }

    public static float b3WheelJoint_GetTargetSteeringAngle(b3JointId id) {
        return B3WorldPort.getWheelTargetSteeringAngle(id);
    }

    public static float b3WheelJoint_GetSteeringAngle(b3JointId id) {
        return B3WorldPort.getWheelSteeringAngle(id);
    }

    public static float b3WheelJoint_GetSteeringTorque(b3JointId id) {
        return B3WorldPort.getWheelSteeringTorque(id);
    }

    public static b3ShapeId b3CreateSphereShape(b3BodyId bodyId, b3ShapeDef def, b3Sphere sphere) {
        return B3WorldPort.createSphereShape(bodyId, def, sphere);
    }

    public static b3ShapeId b3CreateCapsuleShape(b3BodyId bodyId, b3ShapeDef def, b3Capsule capsule) {
        return B3WorldPort.createCapsuleShape(bodyId, def, capsule);
    }

    public static b3ShapeId b3CreateHullShape(b3BodyId bodyId, b3ShapeDef def, b3HullData hull) {
        return B3WorldPort.createHullShape(bodyId, def, hull);
    }

    public static b3ShapeId b3CreateTransformedHullShape(b3BodyId bodyId, b3ShapeDef def, b3HullData hull,
            b3Transform transform, b3Vec3 scale) {
        return B3WorldPort.createTransformedHullShape(bodyId, def, hull, transform, scale);
    }

    public static b3ShapeId b3CreateMeshShape(b3BodyId bodyId, b3ShapeDef def, b3MeshData mesh,
            b3Vec3 scale) {
        return B3WorldPort.createMeshShape(bodyId, def, mesh, scale);
    }

    public static b3ShapeId b3CreateHeightFieldShape(b3BodyId bodyId, b3ShapeDef def,
            b3HeightFieldData heightField) {
        return B3WorldPort.createHeightFieldShape(bodyId, def, heightField);
    }

    public static b3ShapeId b3CreateCompoundShape(b3BodyId bodyId, b3ShapeDef def, b3CompoundData compound) {
        return B3WorldPort.createCompoundShape(bodyId, def, compound);
    }

    public static b3ShapeId b3CreateBakedCompoundShape(b3BodyId bodyId, b3ShapeDef def,
            b3CompoundData compound) {
        return B3WorldPort.createCompoundShape(bodyId, def, compound);
    }

    public static void b3DestroyShape(b3ShapeId shapeId, boolean updateBodyMass) {
        B3WorldPort.destroyShape(shapeId, updateBodyMass);
    }

    public static boolean b3Shape_IsValid(b3ShapeId shapeId) {
        return B3WorldPort.isShapeValid(shapeId);
    }

    public static int b3Shape_GetType(b3ShapeId shapeId) {
        return B3WorldPort.getShapeType(shapeId);
    }

    public static b3BodyId b3Shape_GetBody(b3ShapeId shapeId) {
        return B3WorldPort.getShapeBody(shapeId);
    }

    public static b3WorldId b3Shape_GetWorld(b3ShapeId shapeId) {
        return B3WorldPort.getShapeWorld(shapeId);
    }

    public static boolean b3Shape_IsSensor(b3ShapeId shapeId) {
        return B3WorldPort.isShapeSensor(shapeId);
    }

    public static void b3Shape_SetName(b3ShapeId shapeId, String name) {
        B3WorldPort.setShapeName(shapeId, name);
    }

    public static String b3Shape_GetName(b3ShapeId shapeId) {
        return B3WorldPort.getShapeName(shapeId);
    }

    public static void b3Shape_SetUserData(b3ShapeId shapeId, Object value) {
        B3WorldPort.setShapeUserData(shapeId, value);
    }

    public static Object b3Shape_GetUserData(b3ShapeId shapeId) {
        return B3WorldPort.getShapeUserData(shapeId);
    }

    public static void b3Shape_SetDensity(b3ShapeId shapeId, float density, boolean updateBodyMass) {
        B3WorldPort.setShapeDensity(shapeId, density, updateBodyMass);
    }

    public static float b3Shape_GetDensity(b3ShapeId shapeId) {
        return B3WorldPort.getShapeDensity(shapeId);
    }

    public static void b3Shape_SetFriction(b3ShapeId shapeId, float friction) {
        B3WorldPort.setShapeFriction(shapeId, friction);
    }

    public static float b3Shape_GetFriction(b3ShapeId shapeId) {
        return B3WorldPort.getShapeFriction(shapeId);
    }

    public static void b3Shape_SetRestitution(b3ShapeId shapeId, float restitution) {
        B3WorldPort.setShapeRestitution(shapeId, restitution);
    }

    public static float b3Shape_GetRestitution(b3ShapeId shapeId) {
        return B3WorldPort.getShapeRestitution(shapeId);
    }

    public static void b3Shape_SetSurfaceMaterial(b3ShapeId shapeId, b3SurfaceMaterial material) {
        B3WorldPort.setShapeMaterial(shapeId, material);
    }

    public static b3SurfaceMaterial b3Shape_GetSurfaceMaterial(b3ShapeId shapeId) {
        return B3WorldPort.getShapeMaterial(shapeId);
    }

    public static int b3Shape_GetMeshMaterialCount(b3ShapeId shapeId) {
        return B3WorldPort.getShapeMaterialCount(shapeId);
    }

    public static void b3Shape_SetMeshMaterial(b3ShapeId shapeId, b3SurfaceMaterial material, int index) {
        B3WorldPort.setShapeMeshMaterial(shapeId, material, index);
    }

    public static b3SurfaceMaterial b3Shape_GetMeshSurfaceMaterial(b3ShapeId shapeId, int index) {
        return B3WorldPort.getShapeMeshMaterial(shapeId, index);
    }

    public static b3Filter b3Shape_GetFilter(b3ShapeId shapeId) {
        return B3WorldPort.getShapeFilter(shapeId);
    }

    public static void b3Shape_SetFilter(b3ShapeId shapeId, b3Filter filter, boolean invokeContacts) {
        B3WorldPort.setShapeFilter(shapeId, filter, invokeContacts);
    }

    public static void b3Shape_EnableSensorEvents(b3ShapeId id, boolean flag) {
        B3WorldPort.enableShapeSensorEvents(id, flag);
    }

    public static boolean b3Shape_AreSensorEventsEnabled(b3ShapeId id) {
        return B3WorldPort.areShapeSensorEventsEnabled(id);
    }

    public static void b3Shape_EnableContactEvents(b3ShapeId id, boolean flag) {
        B3WorldPort.enableShapeContactEvents(id, flag);
    }

    public static boolean b3Shape_AreContactEventsEnabled(b3ShapeId id) {
        return B3WorldPort.areShapeContactEventsEnabled(id);
    }

    public static void b3Shape_EnablePreSolveEvents(b3ShapeId id, boolean flag) {
        B3WorldPort.enableShapePreSolveEvents(id, flag);
    }

    public static boolean b3Shape_ArePreSolveEventsEnabled(b3ShapeId id) {
        return B3WorldPort.areShapePreSolveEventsEnabled(id);
    }

    public static void b3Shape_EnableHitEvents(b3ShapeId id, boolean flag) {
        B3WorldPort.enableShapeHitEvents(id, flag);
    }

    public static boolean b3Shape_AreHitEventsEnabled(b3ShapeId id) {
        return B3WorldPort.areShapeHitEventsEnabled(id);
    }

    public static b3AABB b3Shape_GetAABB(b3ShapeId id) {
        return B3WorldPort.getShapeAabb(id);
    }

    public static b3MassData b3Shape_ComputeMassData(b3ShapeId id) {
        return B3WorldPort.computeShapeMass(id);
    }

    public static b3WorldCastOutput b3Shape_RayCast(b3ShapeId id, b3Pos origin, b3Vec3 translation) {
        return B3WorldPort.rayCastShape(id, origin, translation);
    }

    public static b3Vec3 b3Shape_GetClosestPoint(b3ShapeId id, b3Vec3 target) {
        return B3WorldPort.getShapeClosestPoint(id, target);
    }

    public static b3Sphere b3Shape_GetSphere(b3ShapeId id) {
        return B3WorldPort.getShapeSphere(id);
    }

    public static b3Capsule b3Shape_GetCapsule(b3ShapeId id) {
        return B3WorldPort.getShapeCapsule(id);
    }

    public static void b3Shape_SetSphere(b3ShapeId id, b3Sphere sphere) {
        B3WorldPort.setShapeSphere(id, sphere);
    }

    public static void b3Shape_SetCapsule(b3ShapeId id, b3Capsule capsule) {
        B3WorldPort.setShapeCapsule(id, capsule);
    }

    public static void b3Shape_SetHull(b3ShapeId id, b3HullData hull) {
        B3WorldPort.setShapeHull(id, hull);
    }

    public static void b3Shape_SetMesh(b3ShapeId id, b3MeshData mesh, b3Vec3 scale) {
        B3WorldPort.setShapeMesh(id, mesh, scale);
    }

    /**
     * Applies wind with a time-step-dependent energy limit. Requires an earlier positive step.
     *
     * @param id shape exposed to wind
     * @param wind wind velocity in world coordinates
     * @param drag drag coefficient
     * @param lift lift coefficient
     * @param wake whether to wake the body when applying the force
     */
    public static void b3Shape_ApplyWind(b3ShapeId id, b3Vec3 wind, float drag, float lift, boolean wake) {
        B3WorldPort.applyShapeWind(id, wind, drag, lift, Float.MAX_VALUE, wake, true);
    }

    /**
     * Applies buoyancy and drag below a plane defined by a unit outward normal and a world point.
     * Density is mass per volume. Supported shapes are spheres, capsules and convex hulls.
     *
     * @param id shape to immerse
     * @param waterNormal unit normal pointing out of the fluid
     * @param waterPosition point on the fluid surface
     * @param density fluid mass per unit volume
     * @param waterVelocity world velocity of the fluid
     * @param linearDrag linear drag coefficient
     * @param angularDrag angular drag coefficient
     * @param wake whether to wake the body when applying the force
     */
    public static void b3Shape_ApplyBuoyancy(b3ShapeId id, b3Vec3 waterNormal, b3Pos waterPosition,
            float density, b3Vec3 waterVelocity, float linearDrag, float angularDrag, boolean wake) {
        B3WorldPort.applyBuoyancy(id, waterNormal, waterPosition, density, waterVelocity,
                linearDrag, angularDrag, wake);
    }

    /**
     * Applies wind with the explicit speed cap used in recording format 6.9.
     *
     * @param id shape exposed to wind
     * @param wind wind velocity in world coordinates
     * @param drag drag coefficient
     * @param lift lift coefficient
     * @param maxSpeed speed limit for the wind calculation
     * @param wake whether to wake the body when applying the force
     */
    public static void b3Shape_ApplyWind(b3ShapeId id, b3Vec3 wind, float drag, float lift, float maxSpeed,
            boolean wake) {
        B3WorldPort.applyShapeWind(id, wind, drag, lift, maxSpeed, wake);
    }

    public static b3CompoundData b3Shape_GetCompound(b3ShapeId shapeId) {
        return B3WorldPort.getShapeCompound(shapeId);
    }

    public static b3HullData b3Shape_GetHull(b3ShapeId id) {
        return B3WorldPort.getShapeHull(id);
    }

    public static b3Mesh b3Shape_GetMesh(b3ShapeId id) {
        return B3WorldPort.getShapeMesh(id);
    }

    public static b3HeightFieldData b3Shape_GetHeightField(b3ShapeId id) {
        return B3WorldPort.getShapeHeightField(id);
    }

    public static int b3Shape_GetContactCapacity(b3ShapeId id) {
        return B3WorldPort.getShapeContactCapacity(id);
    }

    public static int b3Shape_GetContactData(b3ShapeId id, b3ContactData[] data, int capacity) {
        return B3WorldPort.getShapeContactData(id, data, capacity);
    }

    public static int b3Shape_GetSensorCapacity(b3ShapeId id) {
        return B3WorldPort.getShapeSensorCapacity(id);
    }

    public static int b3Shape_GetSensorData(b3ShapeId id, b3ShapeId[] data, int capacity) {
        return B3WorldPort.getShapeSensorData(id, data, capacity);
    }

    public static boolean b3Contact_IsValid(b3ContactId id) {
        return B3WorldPort.isContactValid(id);
    }

    public static b3ContactData b3Contact_GetData(b3ContactId id) {
        return B3WorldPort.getContactData(id);
    }

    public static b3ContactEvents b3World_GetContactEvents(b3WorldId id) {
        return B3WorldPort.getContactEvents(id);
    }

    public static b3SensorEvents b3World_GetSensorEvents(b3WorldId id) {
        return B3WorldPort.getSensorEvents(id);
    }

    public static b3BodyEvents b3World_GetBodyEvents(b3WorldId id) {
        return B3WorldPort.getBodyEvents(id);
    }

    public static b3JointEvents b3World_GetJointEvents(b3WorldId id) {
        return B3WorldPort.getJointEvents(id);
    }

    public static b3Counters b3World_GetCounters(b3WorldId id) {
        return B3WorldPort.getCounters(id);
    }

    public static void b3World_Step(b3WorldId id, float timeStep, int subStepCount) {
        B3WorldPort.stepWorld(id, timeStep, subStepCount);
    }

    /**
     * Starts a step driven by the caller. Run each returned task exactly once and keep
     * the world unchanged until a batch with zero tasks is returned.
     */
    public static b3TaskBatch b3World_BeginStep(b3WorldId id, float timeStep, int subStepCount) {
        return B3WorldPort.beginStep(id, timeStep, subStepCount);
    }

    /**
     * Advances after all regular tasks and all entries in the join list have completed.
     * Deferred tasks may keep running until listed for joining.
     */
    public static b3TaskBatch b3World_ContinueStep(b3WorldId id) {
        return B3WorldPort.continueStep(id);
    }

    public static void b3World_Draw(b3WorldId id, b3DebugDraw draw, long maskBits) {
        B3WorldPort.drawWorld(id, draw, maskBits);
    }

    public static b3Recording b3CreateRecording(int byteCapacity) {
        return B3RecordingPort.create(byteCapacity);
    }

    public static void b3DestroyRecording(b3Recording recording) {
        B3RecordingPort.destroy(recording);
    }

    public static byte[] b3Recording_GetData(b3Recording recording) {
        return B3RecordingPort.getData(recording);
    }

    public static int b3Recording_GetSize(b3Recording recording) {
        return B3RecordingPort.getSize(recording);
    }

    public static boolean b3SaveRecordingToFile(b3Recording recording, String path) {
        return B3RecordingPort.save(recording, path);
    }

    public static b3Recording b3LoadRecordingFromFile(String path) {
        return B3RecordingPort.load(path);
    }

    public static void b3World_StartRecording(b3WorldId worldId, b3Recording recording) {
        B3WorldPort.startRecording(worldId, recording);
    }

    public static void b3World_StopRecording(b3WorldId worldId) {
        B3WorldPort.stopRecording(worldId);
    }

    public static boolean b3ValidateReplay(byte[] data, int size, int workerCount) {
        return B3RecordingPort.validateReplay(data, size, workerCount);
    }

    public static b3RecPlayer b3CreatePlayer(byte[] data, int size, int workerCount) {
        return B3RecPlayerPort.create(data, size, workerCount);
    }

    public static void b3DestroyPlayer(b3RecPlayer player) {
        B3RecPlayerPort.destroy(player);
    }

    public static b3RecPlayer b3RecPlayer_Create(byte[] data, int size, int workerCount) {
        return B3RecPlayerPort.create(data, size, workerCount);
    }

    public static void b3RecPlayer_Destroy(b3RecPlayer player) {
        B3RecPlayerPort.destroy(player);
    }

    public static boolean b3RecPlayer_StepFrame(b3RecPlayer player) {
        return B3RecPlayerPort.stepFrame(player);
    }

    public static void b3RecPlayer_SubStepFrame(b3RecPlayer player) {
        B3RecPlayerPort.subStepFrame(player);
    }

    public static void b3RecPlayer_Restart(b3RecPlayer player) {
        B3RecPlayerPort.restart(player);
    }

    public static void b3RecPlayer_SeekFrame(b3RecPlayer player, int targetFrame) {
        B3RecPlayerPort.seekFrame(player, targetFrame);
    }

    public static void b3RecPlayer_SetKeyframePolicy(b3RecPlayer player, long budgetBytes,
            int minIntervalFrames) {
        B3RecPlayerPort.setKeyframePolicy(player, budgetBytes, minIntervalFrames);
    }

    public static long b3RecPlayer_GetKeyframeBudget(b3RecPlayer player) {
        return B3RecPlayerPort.getKeyframeBudget(player);
    }

    public static int b3RecPlayer_GetKeyframeMinInterval(b3RecPlayer player) {
        return B3RecPlayerPort.getKeyframeMinInterval(player);
    }

    public static int b3RecPlayer_GetKeyframeInterval(b3RecPlayer player) {
        return B3RecPlayerPort.getKeyframeInterval(player);
    }

    public static long b3RecPlayer_GetKeyframeBytes(b3RecPlayer player) {
        return B3RecPlayerPort.getKeyframeBytes(player);
    }

    public static b3WorldId b3RecPlayer_GetWorldId(b3RecPlayer player) {
        return B3RecPlayerPort.getWorldId(player);
    }

    public static int b3RecPlayer_GetFrame(b3RecPlayer player) {
        return B3RecPlayerPort.getFrame(player);
    }

    public static int b3RecPlayer_GetFrameCount(b3RecPlayer player) {
        return B3RecPlayerPort.getFrameCount(player);
    }

    public static boolean b3RecPlayer_IsAtEnd(b3RecPlayer player) {
        return B3RecPlayerPort.isAtEnd(player);
    }

    public static boolean b3RecPlayer_IsAtPreStep(b3RecPlayer player) {
        return B3RecPlayerPort.isAtPreStep(player);
    }

    public static boolean b3RecPlayer_HasDiverged(b3RecPlayer player) {
        return B3RecPlayerPort.hasDiverged(player);
    }

    public static b3RecPlayerInfo b3RecPlayer_GetInfo(b3RecPlayer player) {
        return B3RecPlayerPort.getInfo(player);
    }

    public static int b3RecPlayer_GetDivergeFrame(b3RecPlayer player) {
        return B3RecPlayerPort.getDivergeFrame(player);
    }

    public static void b3RecPlayer_SetWorkerCount(b3RecPlayer player, int count) {
        B3RecPlayerPort.setWorkerCount(player, count);
    }

    public static int b3RecPlayer_GetBodyCount(b3RecPlayer player) {
        return B3RecPlayerPort.getBodyCount(player);
    }

    public static b3BodyId b3RecPlayer_GetBodyId(b3RecPlayer player, int index) {
        return B3RecPlayerPort.getBodyId(player, index);
    }

    public static int b3RecPlayer_GetFrameQueryCount(b3RecPlayer player) {
        return B3RecPlayerPort.getFrameQueryCount(player);
    }

    public static b3RecQueryInfo b3RecPlayer_GetFrameQuery(b3RecPlayer player, int index) {
        return B3RecPlayerPort.getFrameQuery(player, index);
    }

    public static b3RecQueryHit b3RecPlayer_GetFrameQueryHit(b3RecPlayer player, int queryIndex,
            int hitIndex) {
        return B3RecPlayerPort.getFrameQueryHit(player, queryIndex, hitIndex);
    }

    public static void b3RecPlayer_DrawFrameQueries(b3RecPlayer player, b3DebugDraw draw, int queryIndex,
            int selectedIndex) {
        B3RecPlayerPort.drawFrameQueries(player, draw, queryIndex, selectedIndex);
    }

    public static void b3RecPlayer_SetDebugShapeCallbacks(b3RecPlayer player,
            b3CreateDebugShapeCallback createDebugShape, b3DestroyDebugShapeCallback destroyDebugShape,
            Object context) {
        B3RecPlayerPort.setDebugShapeCallbacks(player, createDebugShape, destroyDebugShape, context);
    }

    public static b3AABB b3World_GetBounds(b3WorldId id) {
        return B3WorldPort.getWorldBounds(id);
    }

    public static b3TreeStats b3World_OverlapAABB(b3WorldId id, b3AABB aabb, b3QueryFilter filter,
            b3OverlapResultFcn callback, Object context) {
        return B3WorldPort.overlapWorldAabb(id, aabb, filter, callback, context);
    }

    /**
     * Queries only static bodies. May run during a step while the world and static geometry
     * remain alive and unchanged. Avoid world mutations and blocking callbacks during the query.
     * Static queries do not append to the recording journal.
     *
     * @param id world to query
     * @param aabb world bounds to query
     * @param filter collision filter
     * @param callback receives matching shapes
     * @param context value passed through to the callback
     * @return tree traversal statistics
     */
    public static b3TreeStats b3World_OverlapAABB_Static(b3WorldId id, b3AABB aabb, b3QueryFilter filter,
            b3OverlapResultFcn callback, Object context) {
        return B3WorldPort.overlapWorldAabbStatic(id, aabb, filter, callback, context);
    }

    public static b3TreeStats b3World_OverlapShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3OverlapResultFcn callback, Object context) {
        return B3WorldPort.overlapWorldShape(id, origin, proxy, filter, callback, context);
    }

    /**
     * Queries only static bodies. May run during a step while the world and static geometry
     * remain alive and unchanged. Avoid world mutations and blocking callbacks during the query.
     * Static queries do not append to the recording journal.
     *
     * @param id world to query
     * @param origin world origin for the proxy
     * @param proxy query shape relative to the origin
     * @param filter collision filter
     * @param callback receives matching shapes
     * @param context value passed through to the callback
     * @return tree traversal statistics
     */
    public static b3TreeStats b3World_OverlapShape_Static(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3OverlapResultFcn callback, Object context) {
        return B3WorldPort.overlapWorldShapeStatic(id, origin, proxy, filter, callback, context);
    }

    public static b3TreeStats b3World_CastRay(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return B3WorldPort.castWorldRay(id, origin, translation, filter, callback, context);
    }

    /**
     * Queries only static bodies. May run during a step while the world and static geometry
     * remain alive and unchanged. Avoid world mutations and blocking callbacks during the query.
     * Static queries do not append to the recording journal.
     *
     * @param id world to query
     * @param origin ray start in world coordinates
     * @param translation ray displacement
     * @param filter collision filter
     * @param callback receives hits and controls clipping
     * @param context value passed through to the callback
     * @return tree traversal statistics
     */
    public static b3TreeStats b3World_CastRay_Static(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return B3WorldPort.castWorldRayStatic(id, origin, translation, filter, callback, context);
    }

    public static b3RayResult b3World_CastRayClosest(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter) {
        return B3WorldPort.castWorldRayClosest(id, origin, translation, filter);
    }

    public static b3TreeStats b3World_CastShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return B3WorldPort.castWorldShape(id, origin, proxy, translation, filter, callback, context);
    }

    /**
     * Queries only static bodies. May run during a step while the world and static geometry
     * remain alive and unchanged. Avoid world mutations and blocking callbacks during the query.
     * Static queries do not append to the recording journal.
     *
     * @param id world to query
     * @param origin world origin for the proxy
     * @param proxy query shape relative to the origin
     * @param translation sweep displacement
     * @param filter collision filter
     * @param callback receives hits and controls clipping
     * @param context value passed through to the callback
     * @return tree traversal statistics
     */
    public static b3TreeStats b3World_CastShape_Static(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return B3WorldPort.castWorldShapeStatic(id, origin, proxy, translation, filter, callback, context);
    }

    public static float b3World_CastMover(b3WorldId id, b3Pos origin, b3Capsule mover, b3Vec3 translation,
            b3QueryFilter filter, b3MoverFilterFcn callback, Object context) {
        return B3WorldPort.castWorldMover(id, origin, mover, translation, filter, callback, context);
    }

    public static void b3World_CollideMover(b3WorldId id, b3Pos origin, b3Capsule mover, b3QueryFilter filter,
            b3PlaneResultFcn callback, Object context) {
        B3WorldPort.collideWorldMover(id, origin, mover, filter, callback, context);
    }

    public static b3CompoundData b3CreateCompound(b3CompoundDef def) {
        return B3CompoundPort.createCompound(def);
    }

    public static void b3DestroyCompound(b3CompoundData compound) {
        // Native Box3D frees one contiguous allocation; Java compounds are GC-managed.
    }

    public static b3SurfaceMaterial[] b3GetCompoundMaterials(b3CompoundData compound) {
        return compound.materials;
    }

    public static b3CompoundCapsule b3GetCompoundCapsule(b3CompoundData compound, int index) {
        return B3CompoundPort.getCapsule(compound, index);
    }

    public static b3CompoundHull b3GetCompoundHull(b3CompoundData compound, int index) {
        return B3CompoundPort.getHull(compound, index);
    }

    public static b3CompoundMesh b3GetCompoundMesh(b3CompoundData compound, int index) {
        return B3CompoundPort.getMesh(compound, index);
    }

    public static b3CompoundSphere b3GetCompoundSphere(b3CompoundData compound, int index) {
        return B3CompoundPort.getSphere(compound, index);
    }

    public static b3ChildShape b3GetCompoundChild(b3CompoundData compound, int childIndex) {
        return B3CompoundPort.getChild(compound, childIndex);
    }

    public static b3AABB b3ComputeCompoundAABB(b3CompoundData shape, b3Transform transform) {
        return b3AABB_Transform(transform, b3DynamicTree_GetRootBounds(shape.tree));
    }

    public static byte[] b3ConvertCompoundToBytes(b3CompoundData compound) {
        return B3CompoundPort.convertToBytes(compound);
    }

    /**
     * Validates a current native compound blob and returns its read-only Java copy.
     * Invalid or unsupported blobs return null.
     *
     * @param bytes buffer containing the compound
     * @param byteCount number of bytes available
     * @return validated compound or {@code null} on failure
     */
    public static b3CompoundData b3ValidateCompound(byte[] bytes, int byteCount) {
        if (bytes == null || byteCount < B3CompoundFormat.HEADER_BYTES || byteCount > bytes.length) {
            return null;
        }
        try {
            return B3CompoundFormat.read(byteCount == bytes.length ? bytes : Arrays.copyOf(bytes, byteCount));
        } catch (IllegalArgumentException failure) {
            return null;
        }
    }

    public static b3CompoundData b3ConvertBytesToCompound(byte[] bytes, int byteCount) {
        return B3CompoundPort.convertFromBytes(bytes, byteCount);
    }

    public static int B3_PROXY_TYPE(int key) {
        return key & 3;
    }

    public static int B3_PROXY_ID(int key) {
        return key >> 2;
    }

    public static int B3_PROXY_KEY(int id, int type) {
        return id << 2 | type;
    }

    public static b3BroadPhase b3CreateBroadPhase(b3Capacity capacity) {
        return B3BroadPhasePort.create(capacity);
    }

    public static void b3DestroyBroadPhase(b3BroadPhase broadPhase) {
        B3BroadPhasePort.destroy(broadPhase);
    }

    public static int b3BroadPhase_CreateProxy(b3BroadPhase broadPhase, int proxyType, b3AABB aabb,
            long categoryBits, int shapeIndex, boolean forcePairCreation) {
        return B3BroadPhasePort.createProxy(broadPhase, proxyType, aabb, categoryBits,
                shapeIndex, forcePairCreation);
    }

    public static void b3BroadPhase_DestroyProxy(b3BroadPhase broadPhase, int proxyKey) {
        B3BroadPhasePort.destroyProxy(broadPhase, proxyKey);
    }

    public static void b3BroadPhase_MoveProxy(b3BroadPhase broadPhase, int proxyKey, b3AABB aabb) {
        B3BroadPhasePort.moveProxy(broadPhase, proxyKey, aabb);
    }

    public static void b3BroadPhase_EnlargeProxy(b3BroadPhase broadPhase, int proxyKey, b3AABB aabb) {
        B3BroadPhasePort.enlargeProxy(broadPhase, proxyKey, aabb);
    }

    public static int b3BroadPhase_GetShapeIndex(b3BroadPhase broadPhase, int proxyKey) {
        return B3BroadPhasePort.getShapeIndex(broadPhase, proxyKey);
    }

    public static boolean b3BroadPhase_TestOverlap(b3BroadPhase broadPhase, int proxyKeyA, int proxyKeyB) {
        return B3BroadPhasePort.testOverlap(broadPhase, proxyKeyA, proxyKeyB);
    }

    public static void b3ValidateBroadPhase(b3BroadPhase broadPhase) {
        B3BroadPhasePort.validate(broadPhase, false);
    }

    public static void b3ValidateNoEnlarged(b3BroadPhase broadPhase) {
        B3BroadPhasePort.validate(broadPhase, true);
    }

    public static boolean b3OverlapCompound(b3CompoundData shape, b3Transform shapeTransform,
            b3ShapeProxy proxy) {
        return B3CompoundPort.overlapCompound(shape, shapeTransform, proxy);
    }

    public static b3CastOutput b3RayCastCompound(b3CompoundData shape, b3RayCastInput input) {
        return B3CompoundPort.rayCastCompound(shape, input);
    }

    public static b3CastOutput b3ShapeCastCompound(b3CompoundData shape, b3ShapeCastInput input) {
        return B3CompoundPort.shapeCastCompound(shape, input);
    }

    public static void b3QueryCompound(b3CompoundData compound, b3AABB aabb,
            b3CompoundQueryFcn fcn, Object context) {
        B3CompoundPort.queryCompound(compound, aabb, fcn, context);
    }

    public static int b3CollideMoverAndCompound(b3PlaneResult[] planes, int capacity,
            b3CompoundData shape, b3Capsule mover) {
        return B3CompoundPort.collideMoverAndCompound(planes, capacity, shape, mover);
    }

    public static b3Sweep b3MakeCompoundChildSweep(b3Transform compoundTransform,
            b3Transform childTransform) {
        b3Transform transform = b3MulTransforms(compoundTransform, childTransform);
        b3Sweep sweep = new b3Sweep();
        sweep.localCenter = new b3Vec3();
        sweep.c1 = transform.p.copy();
        sweep.c2 = transform.p.copy();
        sweep.q1 = new b3Quat(transform.q);
        sweep.q2 = new b3Quat(transform.q);
        return sweep;
    }

    public static boolean b3OverlapSphere(b3Sphere shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(new b3Vec3[] { shape.center }, 1, shape.radius);
        input.proxyB = proxy;
        input.transform = b3InvMulTransforms(shapeTransform, b3Transform_identity);
        input.useRadii = true;
        return b3ShapeDistance(input, new b3SimplexCache(), null, 0).distance < 0.1f * B3_LINEAR_SLOP();
    }

    public static boolean b3OverlapCapsule(b3Capsule shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(new b3Vec3[] { shape.center1, shape.center2 }, 2, shape.radius);
        input.proxyB = proxy;
        input.transform = b3InvMulTransforms(shapeTransform, b3Transform_identity);
        input.useRadii = true;
        return b3ShapeDistance(input, new b3SimplexCache(), null, 0).distance < 0.1f * B3_LINEAR_SLOP();
    }

    public static int b3CollideMoverAndSphere(b3PlaneResult result, b3Sphere shape, b3Capsule mover) {
        float totalRadius = mover.radius + shape.radius;
        b3Vec3 closest = b3PointToSegmentDistance(mover.center1, mover.center2, shape.center);
        float[] distance = new float[1];
        b3Vec3 normal = b3GetLengthAndNormalize(distance, b3Sub(closest, shape.center));
        if (distance[0] > totalRadius) {
            return 0;
        }
        if (distance[0] < B3_LINEAR_SLOP()) {
            float[] length = new float[1];
            b3Vec3 axis = b3GetLengthAndNormalize(length, b3Sub(mover.center2, mover.center1));
            normal = length[0] > B3_LINEAR_SLOP() ? b3Perp(axis) : b3Vec3_axisY.copy();
            distance[0] = 0.0f;
        }
        result.plane = new b3Plane(normal, totalRadius - distance[0]);
        result.point = shape.center.copy();
        result.triangleIndex = result.childIndex = result.materialIndex = 0;
        return 1;
    }

    public static int b3CollideMoverAndCapsule(b3PlaneResult result, b3Capsule shape, b3Capsule mover) {
        float totalRadius = mover.radius + shape.radius;
        b3SegmentDistanceResult approach = b3SegmentDistance(shape.center1, shape.center2,
                mover.center1, mover.center2);
        float[] distance = new float[1];
        b3Vec3 normal = b3GetLengthAndNormalize(distance, b3Sub(approach.point2, approach.point1));
        if (distance[0] > totalRadius) {
            return 0;
        }
        if (distance[0] < B3_LINEAR_SLOP()) {
            float[] length = new float[1];
            b3Vec3 axis = b3GetLengthAndNormalize(length, b3Sub(mover.center2, mover.center1));
            normal = length[0] > B3_LINEAR_SLOP() ? b3Perp(axis) : b3Vec3_axisY.copy();
            distance[0] = 0.0f;
        }
        result.plane = new b3Plane(normal, totalRadius - distance[0]);
        result.point = approach.point1.copy();
        result.triangleIndex = result.childIndex = result.materialIndex = 0;
        return 1;
    }

    public static b3Vec3 b3PointToSegmentDistance(b3Vec3 a, b3Vec3 b, b3Vec3 q) {
        b3Vec3 ab = b3Sub(b, a);
        float alpha = b3Dot(ab, b3Sub(q, a));
        if (alpha <= 0.0f) {
            return a.copy();
        }
        float denominator = b3Dot(ab, ab);
        if (alpha > denominator) {
            return b.copy();
        }
        return b3MulAdd(a, alpha / denominator, ab);
    }

    public static b3SegmentDistanceResult b3LineDistance(b3Vec3 p1, b3Vec3 d1, b3Vec3 p2, b3Vec3 d2) {
        b3SegmentDistanceResult result = new b3SegmentDistanceResult();
        float a11 = b3Dot(d1, d1);
        float a12 = -b3Dot(d1, d2);
        float a21 = b3Dot(d2, d1);
        float a22 = -b3Dot(d2, d2);
        b3Vec3 w = b3Sub(p1, p2);
        float b1 = -b3Dot(d1, w);
        float b2 = -b3Dot(d2, w);
        float det = a11 * a22 - a12 * a21;
        float s1;
        float s2;
        if (det * det < 1000.0f * Float.MIN_NORMAL) {
            s1 = b3Dot(b3Sub(p2, p1), d1) / b3Dot(d1, d1);
            s2 = 0.0f;
        } else {
            s1 = (a22 * b1 - a12 * b2) / det;
            s2 = (a11 * b2 - a21 * b1) / det;
        }
        result.point1 = b3MulAdd(p1, s1, d1);
        result.fraction1 = s1;
        result.point2 = b3MulAdd(p2, s2, d2);
        result.fraction2 = s2;
        return result;
    }

    public static b3SegmentDistanceResult b3SegmentDistance(b3Vec3 p1, b3Vec3 q1, b3Vec3 p2, b3Vec3 q2) {
        b3SegmentDistanceResult result = new b3SegmentDistanceResult();
        b3Vec3 d1 = b3Sub(q1, p1);
        b3Vec3 d2 = b3Sub(q2, p2);
        b3Vec3 r = b3Sub(p1, p2);
        float a = b3Dot(d1, d1);
        float b = b3Dot(d1, d2);
        float c = b3Dot(d1, r);
        float e = b3Dot(d2, d2);
        float f = b3Dot(d2, r);
        float epsilon = 100.0f * Math.ulp(1.0f);
        float s1;
        float s2;
        if (a < epsilon && e < epsilon) {
            s1 = 0.0f;
            s2 = 0.0f;
        } else if (a < epsilon) {
            s1 = 0.0f;
            s2 = b3ClampFloat(f / e, 0.0f, 1.0f);
        } else if (e < epsilon) {
            s1 = b3ClampFloat(-c / a, 0.0f, 1.0f);
            s2 = 0.0f;
        } else {
            float denom = a * e - b * b;
            s1 = denom > 1000.0f * Float.MIN_NORMAL ? b3ClampFloat((b * f - c * e) / denom, 0.0f, 1.0f)
                    : 0.0f;
            s2 = (b * s1 + f) / e;
            if (s2 < 0.0f) {
                s1 = b3ClampFloat(-c / a, 0.0f, 1.0f);
                s2 = 0.0f;
            } else if (s2 > 1.0f) {
                s1 = b3ClampFloat((b - c) / a, 0.0f, 1.0f);
                s2 = 1.0f;
            }
        }
        result.point1 = b3MulAdd(p1, s1, d1);
        result.fraction1 = s1;
        result.point2 = b3MulAdd(p2, s2, d2);
        result.fraction2 = s2;
        return result;
    }

    public static int b3GetProxySupport(b3ShapeProxy proxy, b3Vec3 axis) {
        if (proxy == null || proxy.points == null || proxy.count <= 0 || proxy.count > proxy.points.length) {
            throw new IllegalArgumentException("invalid shape proxy");
        }
        b3Vec3 origin = proxy.points[0];
        int maxIndex = 0;
        float maxProjection = 0.0f;
        for (int index = 1; index < proxy.count; ++index) {
            float projection = b3Dot(axis, b3Sub(proxy.points[index], origin));
            if (projection > maxProjection) {
                maxIndex = index;
                maxProjection = projection;
            }
        }
        return maxIndex;
    }

    public static int b3GetPointSupport(b3Vec3[] points, int count, b3Vec3 axis) {
        return b3GetProxySupport(new b3ShapeProxy(points, count, 0.0f), axis);
    }

    private static float[] b3BarycentricCoordsEdge(b3Vec3 a, b3Vec3 b) {
        b3Vec3 ab = b3Sub(b, a);
        return new float[] { b3Dot(b, ab), -b3Dot(a, ab), b3Dot(ab, ab) };
    }

    private static float[] b3BarycentricCoordsTri(b3Vec3 a, b3Vec3 b, b3Vec3 c) {
        b3Vec3 ab = b3Sub(b, a);
        b3Vec3 ac = b3Sub(c, a);
        b3Vec3 abXac = b3Cross(ab, ac);
        return new float[] {
                b3Dot(b3Cross(b, c), abXac),
                b3Dot(b3Cross(c, a), abXac),
                b3Dot(b3Cross(a, b), abXac),
                b3Dot(abXac, abXac)
        };
    }

    private static float[] b3BarycentricCoordsTet(b3Vec3 a, b3Vec3 b, b3Vec3 c, b3Vec3 d) {
        float divisor = b3ScalarTripleProduct(b3Sub(b, a), b3Sub(c, a), b3Sub(d, a));
        float sign = divisor < 0.0f ? -1.0f : 1.0f;
        return new float[] {
                sign * b3ScalarTripleProduct(b, c, d),
                sign * b3ScalarTripleProduct(a, d, c),
                sign * b3ScalarTripleProduct(a, b, d),
                sign * b3ScalarTripleProduct(a, c, b),
                sign * divisor
        };
    }

    private static float b3GetMetric(b3Simplex simplex) {
        b3SimplexVertex[] v = simplex.vertices;
        switch (simplex.count) {
            case 1:
                return 0.0f;
            case 2:
                return b3Distance(v[0].w, v[1].w);
            case 3:
                return b3Length(b3Cross(b3Sub(v[1].w, v[0].w), b3Sub(v[2].w, v[0].w))) / 2.0f;
            case 4:
                return b3ScalarTripleProduct(b3Sub(v[1].w, v[0].w), b3Sub(v[2].w, v[0].w),
                        b3Sub(v[3].w, v[0].w)) / 6.0f;
            default:
                throw new IllegalStateException("invalid simplex count " + simplex.count);
        }
    }

    private static void b3WriteCache(b3SimplexCache cache, b3Simplex simplex) {
        cache.metric = b3GetMetric(simplex);
        cache.count = simplex.count;
        for (int i = 0; i < simplex.count; ++i) {
            cache.indexA[i] = simplex.vertices[i].indexA;
            cache.indexB[i] = simplex.vertices[i].indexB;
        }
    }

    private static void b3SetSimplex1(b3Simplex simplex, b3SimplexVertex a) {
        simplex.count = 1;
        simplex.vertices[0] = a.copy();
        simplex.vertices[0].a = 1.0f;
    }

    private static boolean b3SetSimplex2(b3Simplex simplex, b3SimplexVertex a, b3SimplexVertex b,
            float weightA, float weightB, float divisor) {
        if (divisor <= 0.0f) {
            return false;
        }
        simplex.count = 2;
        simplex.vertices[0] = a.copy();
        simplex.vertices[1] = b.copy();
        float denominator = 1.0f / divisor;
        simplex.vertices[0].a = denominator * weightA;
        simplex.vertices[1].a = denominator * weightB;
        return true;
    }

    private static boolean b3SetSimplex2ByDivision(b3Simplex simplex, b3SimplexVertex a,
            b3SimplexVertex b, float weightA,
            float weightB, float divisor) {
        if (divisor <= 0.0f) {
            return false;
        }
        simplex.count = 2;
        simplex.vertices[0] = a.copy();
        simplex.vertices[1] = b.copy();
        simplex.vertices[0].a = weightA / divisor;
        simplex.vertices[1].a = weightB / divisor;
        return true;
    }

    private static boolean b3SetSimplex3(b3Simplex simplex, b3SimplexVertex a, b3SimplexVertex b,
            b3SimplexVertex c, float wa, float wb, float wc, float divisor) {
        if (divisor <= 0.0f) {
            return false;
        }
        simplex.count = 3;
        simplex.vertices[0] = a.copy();
        simplex.vertices[1] = b.copy();
        simplex.vertices[2] = c.copy();
        simplex.vertices[0].a = wa / divisor;
        simplex.vertices[1].a = wb / divisor;
        simplex.vertices[2].a = wc / divisor;
        return true;
    }

    private static boolean b3SolveSimplex2(b3Simplex simplex) {
        b3SimplexVertex[] vs = simplex.vertices;
        b3Vec3 a = vs[0].w;
        b3Vec3 b = vs[1].w;
        b3Vec3 ab = b3Sub(b, a);
        float divisor = b3Dot(ab, ab);
        float u = b3Dot(b, ab);
        float v = -b3Dot(a, ab);
        if (v <= 0.0f) {
            b3SetSimplex1(simplex, vs[0]);
            return true;
        }
        if (u <= 0.0f) {
            b3SetSimplex1(simplex, vs[1]);
            return true;
        }
        return b3SetSimplex2(simplex, vs[0], vs[1], u, v, divisor);
    }

    private static boolean b3SolveSimplex3(b3Simplex simplex) {
        b3SimplexVertex a = simplex.vertices[0].copy();
        b3SimplexVertex b = simplex.vertices[1].copy();
        b3SimplexVertex c = simplex.vertices[2].copy();
        float[] wAB = b3BarycentricCoordsEdge(a.w, b.w);
        float[] wBC = b3BarycentricCoordsEdge(b.w, c.w);
        float[] wCA = b3BarycentricCoordsEdge(c.w, a.w);
        if (wAB[1] <= 0.0f && wCA[0] <= 0.0f) {
            b3SetSimplex1(simplex, a);
            return true;
        }
        if (wBC[1] <= 0.0f && wAB[0] <= 0.0f) {
            b3SetSimplex1(simplex, b);
            return true;
        }
        if (wCA[1] <= 0.0f && wBC[0] <= 0.0f) {
            b3SetSimplex1(simplex, c);
            return true;
        }
        float[] wABC = b3BarycentricCoordsTri(a.w, b.w, c.w);
        if (wABC[2] <= 0.0f && wAB[0] > 0.0f && wAB[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, a, b, wAB[0], wAB[1], wAB[2]);
        }
        if (wABC[0] <= 0.0f && wBC[0] > 0.0f && wBC[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, b, c, wBC[0], wBC[1], wBC[2]);
        }
        if (wABC[1] <= 0.0f && wCA[0] > 0.0f && wCA[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, c, a, wCA[0], wCA[1], wCA[2]);
        }
        return b3SetSimplex3(simplex, a, b, c, wABC[0], wABC[1], wABC[2], wABC[3]);
    }

    private static boolean b3SolveSimplex4(b3Simplex simplex) {
        b3SimplexVertex a = simplex.vertices[0].copy();
        b3SimplexVertex b = simplex.vertices[1].copy();
        b3SimplexVertex c = simplex.vertices[2].copy();
        b3SimplexVertex d = simplex.vertices[3].copy();
        float[] wAB = b3BarycentricCoordsEdge(a.w, b.w);
        float[] wAC = b3BarycentricCoordsEdge(a.w, c.w);
        float[] wAD = b3BarycentricCoordsEdge(a.w, d.w);
        float[] wBC = b3BarycentricCoordsEdge(b.w, c.w);
        float[] wCD = b3BarycentricCoordsEdge(c.w, d.w);
        float[] wDB = b3BarycentricCoordsEdge(d.w, b.w);
        if (wAB[1] <= 0.0f && wAC[1] <= 0.0f && wAD[1] <= 0.0f) {
            b3SetSimplex1(simplex, a);
            return true;
        }
        if (wAB[0] <= 0.0f && wDB[0] <= 0.0f && wBC[1] <= 0.0f) {
            b3SetSimplex1(simplex, b);
            return true;
        }
        if (wAC[0] <= 0.0f && wBC[0] <= 0.0f && wCD[1] <= 0.0f) {
            b3SetSimplex1(simplex, c);
            return true;
        }
        if (wAD[0] <= 0.0f && wCD[0] <= 0.0f && wDB[1] <= 0.0f) {
            b3SetSimplex1(simplex, d);
            return true;
        }

        float[] wACB = b3BarycentricCoordsTri(a.w, c.w, b.w);
        float[] wABD = b3BarycentricCoordsTri(a.w, b.w, d.w);
        float[] wADC = b3BarycentricCoordsTri(a.w, d.w, c.w);
        float[] wBCD = b3BarycentricCoordsTri(b.w, c.w, d.w);
        if (wABD[2] <= 0.0f && wACB[1] <= 0.0f && wAB[0] > 0.0f && wAB[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, a, b, wAB[0], wAB[1], wAB[2]);
        }
        if (wACB[2] <= 0.0f && wADC[1] <= 0.0f && wAC[0] > 0.0f && wAC[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, a, c, wAC[0], wAC[1], wAC[2]);
        }
        if (wADC[2] <= 0.0f && wABD[1] <= 0.0f && wAD[0] > 0.0f && wAD[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, a, d, wAD[0], wAD[1], wAD[2]);
        }
        if (wACB[0] <= 0.0f && wBCD[2] <= 0.0f && wBC[0] > 0.0f && wBC[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, b, c, wBC[0], wBC[1], wBC[2]);
        }
        if (wADC[0] <= 0.0f && wBCD[0] <= 0.0f && wCD[0] > 0.0f && wCD[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, c, d, wCD[0], wCD[1], wCD[2]);
        }
        if (wABD[0] <= 0.0f && wBCD[1] <= 0.0f && wDB[0] > 0.0f && wDB[1] > 0.0f) {
            return b3SetSimplex2ByDivision(simplex, d, b, wDB[0], wDB[1], wDB[2]);
        }

        float[] wABCD = b3BarycentricCoordsTet(a.w, b.w, c.w, d.w);
        if (wABCD[3] < 0.0f && wACB[0] > 0.0f && wACB[1] > 0.0f && wACB[2] > 0.0f) {
            return b3SetSimplex3(simplex, a, c, b, wACB[0], wACB[1], wACB[2], wACB[3]);
        }
        if (wABCD[2] < 0.0f && wABD[0] > 0.0f && wABD[1] > 0.0f && wABD[2] > 0.0f) {
            return b3SetSimplex3(simplex, a, b, d, wABD[0], wABD[1], wABD[2], wABD[3]);
        }
        if (wABCD[1] < 0.0f && wADC[0] > 0.0f && wADC[1] > 0.0f && wADC[2] > 0.0f) {
            return b3SetSimplex3(simplex, a, d, c, wADC[0], wADC[1], wADC[2], wADC[3]);
        }
        if (wABCD[0] < 0.0f && wBCD[0] > 0.0f && wBCD[1] > 0.0f && wBCD[2] > 0.0f) {
            return b3SetSimplex3(simplex, b, c, d, wBCD[0], wBCD[1], wBCD[2], wBCD[3]);
        }
        if (wABCD[4] <= 0.0f) {
            return false;
        }
        simplex.vertices[0] = a;
        simplex.vertices[1] = b;
        simplex.vertices[2] = c;
        simplex.vertices[3] = d;
        simplex.vertices[0].a = wABCD[0] / wABCD[4];
        simplex.vertices[1].a = wABCD[1] / wABCD[4];
        simplex.vertices[2].a = wABCD[2] / wABCD[4];
        simplex.vertices[3].a = wABCD[3] / wABCD[4];
        simplex.count = 4;
        return true;
    }

    private static b3Vec3[] b3ComputeWitnessPoints(b3Simplex simplex) {
        b3SimplexVertex[] v = simplex.vertices;
        switch (simplex.count) {
            case 1:
                return new b3Vec3[] { v[0].wA.copy(), v[0].wB.copy() };
            case 2:
                return new b3Vec3[] {
                        b3Blend2(v[0].a, v[0].wA, v[1].a, v[1].wA),
                        b3Blend2(v[0].a, v[0].wB, v[1].a, v[1].wB)
                };
            case 3:
                return new b3Vec3[] {
                        b3Blend3(v[0].a, v[0].wA, v[1].a, v[1].wA, v[2].a, v[2].wA),
                        b3Blend3(v[0].a, v[0].wB, v[1].a, v[1].wB, v[2].a, v[2].wB)
                };
            case 4:
                b3Vec3 sum = b3Add(b3Blend2(v[0].a, v[0].wA, v[1].a, v[1].wA),
                        b3Blend2(v[2].a, v[2].wA, v[3].a, v[3].wA));
                return new b3Vec3[] { sum, sum.copy() };
            default:
                throw new IllegalStateException("invalid simplex count " + simplex.count);
        }
    }

    public static b3DistanceOutput b3ShapeDistance(b3DistanceInput input, b3SimplexCache cache,
            b3Simplex[] simplexes, int simplexCapacity) {
        if (input == null || input.proxyA == null || input.proxyB == null || input.transform == null
                || cache == null) {
            throw new IllegalArgumentException("distance input and cache are required");
        }
        if (cache.count < 0 || cache.count > 4) {
            throw new IllegalArgumentException("invalid simplex cache count");
        }
        b3Transform xf = input.transform;
        b3Matrix3 m = b3MakeMatrixFromQuat(xf.q);
        b3Matrix3 mt = b3Transpose(m);
        b3Simplex simplex = new b3Simplex();
        simplex.count = cache.count;
        for (int i = 0; i < cache.count; ++i) {
            int indexA = cache.indexA[i];
            int indexB = cache.indexB[i];
            if (indexA < 0 || indexA >= input.proxyA.count || indexB < 0 || indexB >= input.proxyB.count) {
                throw new IllegalArgumentException("cache index out of range");
            }
            b3SimplexVertex v = simplex.vertices[i];
            v.indexA = indexA;
            v.indexB = indexB;
            v.wA = input.proxyA.points[indexA].copy();
            v.wB = b3Add(b3MulMV(m, input.proxyB.points[indexB]), xf.p);
            v.w = b3Sub(v.wB, v.wA);
            v.a = 0.0f;
        }
        if (simplex.count > 0) {
            float metric1 = cache.metric;
            float metric2 = b3GetMetric(simplex);
            if (2.0f * metric1 < metric2 || metric2 < 0.5f * metric1 || metric2 < Math.ulp(1.0f)) {
                simplex.count = 0;
            }
        }
        if (simplex.count == 0) {
            b3SimplexVertex v = simplex.vertices[0];
            simplex.count = 1;
            v.indexA = 0;
            v.indexB = 0;
            v.wA = input.proxyA.points[0].copy();
            v.wB = b3Add(b3MulMV(m, input.proxyB.points[0]), xf.p);
            v.w = b3Sub(v.wB, v.wA);
            v.a = 0.0f;
        }

        b3Simplex backup = new b3Simplex();
        int simplexIndex = 0;
        if (simplexes != null && simplexIndex < simplexCapacity && simplexIndex < simplexes.length) {
            simplexes[simplexIndex++] = simplex.copy();
        }
        b3DistanceOutput output = new b3DistanceOutput();
        float distanceSq = Float.MAX_VALUE;
        b3Vec3 normal = new b3Vec3();
        int iteration = 0;
        for (; iteration < 32; ++iteration) {
            boolean solved;
            switch (simplex.count) {
                case 1:
                    simplex.vertices[0].a = 1.0f;
                    solved = true;
                    break;
                case 2:
                    solved = b3SolveSimplex2(simplex);
                    break;
                case 3:
                    solved = b3SolveSimplex3(simplex);
                    break;
                case 4:
                    solved = b3SolveSimplex4(simplex);
                    break;
                default:
                    throw new IllegalStateException("invalid simplex count");
            }
            if (!solved) {
                if (backup.count == 0) {
                    throw new IllegalStateException("GJK failed before making progress");
                }
                simplex = backup.copy();
                break;
            }
            if (simplexes != null && simplexIndex < simplexCapacity && simplexIndex < simplexes.length) {
                simplexes[simplexIndex++] = simplex.copy();
                output.iterations = iteration;
                output.simplexCount = simplexIndex;
            }
            if (simplex.count == 4) {
                b3Vec3[] witness = b3ComputeWitnessPoints(simplex);
                output.pointA = witness[0];
                output.pointB = witness[1];
                output.iterations = iteration;
                output.simplexCount = simplexIndex;
                return output;
            }

            float oldDistanceSq = distanceSq;
            b3SimplexVertex[] v = simplex.vertices;
            b3Vec3 closestPoint;
            if (simplex.count == 1) {
                closestPoint = v[0].w;
            } else if (simplex.count == 2) {
                closestPoint = b3Blend2(v[0].a, v[0].w, v[1].a, v[1].w);
            } else {
                closestPoint = b3Blend3(v[0].a, v[0].w, v[1].a, v[1].w, v[2].a, v[2].w);
            }
            distanceSq = b3Dot(closestPoint, closestPoint);
            if (distanceSq >= oldDistanceSq) {
                if (backup.count == 0) {
                    throw new IllegalStateException("GJK did not progress");
                }
                simplex = backup.copy();
                break;
            }

            b3Vec3 searchDirection;
            if (simplex.count == 1) {
                searchDirection = b3Neg(v[0].w);
            } else if (simplex.count == 2) {
                b3Vec3 ab = b3Sub(v[1].w, v[0].w);
                searchDirection = b3Cross(b3Cross(ab, b3Neg(v[0].w)), ab);
            } else {
                b3Vec3 ab = b3Sub(v[1].w, v[0].w);
                b3Vec3 ac = b3Sub(v[2].w, v[0].w);
                b3Vec3 n = b3Cross(ab, ac);
                searchDirection = b3Dot(n, v[0].w) < 0.0f ? n : b3Neg(n);
            }
            if (b3LengthSquared(searchDirection) < 1000.0f * Float.MIN_NORMAL) {
                b3Vec3[] witness = b3ComputeWitnessPoints(simplex);
                output.pointA = witness[0];
                output.pointB = witness[1];
                output.iterations = iteration;
                output.simplexCount = simplexIndex;
                return output;
            }
            normal = b3Neg(searchDirection);
            int indexA = b3GetProxySupport(input.proxyA, b3Neg(searchDirection));
            b3Vec3 searchDirectionB = b3MulMV(mt, searchDirection);
            int indexB = b3GetProxySupport(input.proxyB, searchDirectionB);
            b3Vec3 supportA = input.proxyA.points[indexA];
            b3Vec3 supportB = b3Add(b3MulMV(m, input.proxyB.points[indexB]), xf.p);
            backup = simplex.copy();
            boolean duplicate = false;
            for (int i = 0; i < simplex.count; ++i) {
                if (v[i].indexA == indexA && v[i].indexB == indexB) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) {
                break;
            }
            b3SimplexVertex next = v[simplex.count];
            next.indexA = indexA;
            next.indexB = indexB;
            next.wA = supportA.copy();
            next.wB = supportB;
            next.w = b3Sub(supportB, supportA);
            simplex.count += 1;
        }

        b3Vec3[] witness = b3ComputeWitnessPoints(simplex);
        output.pointA = witness[0];
        output.pointB = witness[1];
        output.iterations = iteration;
        output.simplexCount = simplexIndex;
        normal = b3Normalize(normal);
        if (!b3IsNormalized(normal)) {
            return output;
        }
        output.distance = b3Distance(witness[0], witness[1]);
        output.normal = normal;
        if (input.useRadii) {
            float radiusA = input.proxyA.radius;
            float radiusB = input.proxyB.radius;
            output.distance = b3MaxFloat(0.0f, output.distance - radiusA - radiusB);
            output.pointA = b3Add(output.pointA, b3MulSV(radiusA, normal));
            output.pointB = b3Sub(output.pointB, b3MulSV(radiusB, normal));
        }
        b3WriteCache(cache, simplex);
        return output;
    }

    public static b3CastOutput b3ShapeCast(b3ShapeCastPairInput input) {
        if (input == null || input.proxyA == null || input.proxyB == null || input.transform == null
                || input.translationB == null) {
            throw new IllegalArgumentException("complete shape cast input is required");
        }
        float linearSlop = B3_LINEAR_SLOP();
        float target = b3MaxFloat(linearSlop, input.proxyA.radius + input.proxyB.radius - linearSlop);
        float tolerance = 0.25f * linearSlop;
        b3SimplexCache cache = new b3SimplexCache();
        float alpha = 0.0f;
        b3DistanceInput distanceInput = new b3DistanceInput();
        distanceInput.proxyA = input.proxyA;
        distanceInput.proxyB = input.proxyB;
        distanceInput.useRadii = false;
        distanceInput.transform = input.transform.copy();
        b3CastOutput output = new b3CastOutput();
        output.triangleIndex = -1;

        for (int iteration = 0; iteration < 20; ++iteration) {
            output.iterations += 1;
            b3DistanceOutput distance = b3ShapeDistance(distanceInput, cache, null, 0);
            if (distance.distance < target + tolerance) {
                if (iteration == 0) {
                    if (input.canEncroach && distance.distance > 2.0f * linearSlop) {
                        target = distance.distance - linearSlop;
                    } else if (input.canEncroach && distance.distance > 0.0f) {
                        float retained = 0.5f * linearSlop;
                        float needed = distance.distance - retained;
                        float approach = -b3Dot(input.translationB, distance.normal);
                        if (approach <= b3MaxFloat(needed, 0.0f)) {
                            return output;
                        }
                        float fraction = needed > 0.0f ? needed / approach : 0.0f;
                        if (fraction >= input.maxFraction) {
                            return output;
                        }
                        output.fraction = fraction;
                        output.point = b3MulAdd(distance.pointA, input.proxyA.radius, distance.normal);
                        output.normal = distance.normal;
                        output.hit = true;
                        return output;
                    } else {
                        output.hit = true;
                        b3Vec3 c1 = b3MulAdd(distance.pointA, input.proxyA.radius, distance.normal);
                        b3Vec3 c2 = b3MulAdd(distance.pointB, -input.proxyB.radius, distance.normal);
                        output.point = b3Lerp(c1, c2, 0.5f);
                        return output;
                    }
                } else {
                    if (distance.distance > 0.0f && !b3IsNormalized(distance.normal)) {
                        return output;
                    }
                    output.fraction = alpha;
                    output.point = b3MulAdd(distance.pointA, input.proxyA.radius, distance.normal);
                    output.normal = distance.normal;
                    output.hit = true;
                    return output;
                }
            }
            float denominator = b3Dot(input.translationB, distance.normal);
            if (denominator >= 0.0f) {
                return output;
            }
            alpha += (target - distance.distance) / denominator;
            if (alpha >= input.maxFraction) {
                return output;
            }
            distanceInput.transform.p = b3MulAdd(input.transform.p, alpha, input.translationB);
        }
        return output;
    }

    public static b3CastOutput b3ShapeCastSphere(b3Sphere sphere, b3ShapeCastInput input) {
        b3ShapeCastPairInput pair = new b3ShapeCastPairInput();
        pair.proxyA = new b3ShapeProxy(new b3Vec3[] { sphere.center }, 1, sphere.radius);
        pair.proxyB = input.proxy;
        pair.transform = b3Transform_identity.copy();
        pair.translationB = input.translation.copy();
        pair.maxFraction = input.maxFraction;
        pair.canEncroach = input.canEncroach;
        return b3ShapeCast(pair);
    }

    public static b3CastOutput b3ShapeCastCapsule(b3Capsule capsule, b3ShapeCastInput input) {
        b3ShapeCastPairInput pair = new b3ShapeCastPairInput();
        pair.proxyA = new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 }, 2, capsule.radius);
        pair.proxyB = input.proxy;
        pair.transform = b3Transform_identity.copy();
        pair.translationB = input.translation.copy();
        pair.maxFraction = input.maxFraction;
        pair.canEncroach = input.canEncroach;
        return b3ShapeCast(pair);
    }

    public static b3Transform b3GetSweepTransform(b3Sweep sweep, float time) {
        b3Quat rotation = b3NLerp(sweep.q1, sweep.q2, time);
        b3Vec3 position = b3Sub(b3Lerp(sweep.c1, sweep.c2, time),
                b3RotateVector(rotation, sweep.localCenter));
        return new b3Transform(position, rotation);
    }

    private static final int B3_SEPARATION_UNKNOWN = 0;
    private static final int B3_SEPARATION_VERTICES = 1;
    private static final int B3_SEPARATION_EDGES = 2;
    private static final int B3_SEPARATION_FACE_A = 3;
    private static final int B3_SEPARATION_FACE_B = 4;

    private static final class B3SeparationFunction {
        b3ShapeProxy proxyA;
        b3ShapeProxy proxyB;
        b3Sweep sweepA;
        b3Sweep sweepB;
        b3Vec3 witness1 = new b3Vec3();
        b3Vec3 witness2 = new b3Vec3();
        int type;
    }

    private static b3Transform b3GetFinalSweepTransform(b3Sweep sweep) {
        return new b3Transform(b3Sub(sweep.c2, b3RotateVector(sweep.q2, sweep.localCenter)), sweep.q2);
    }

    private static int b3UniqueCount(int vertexCount, int[] vertices) {
        if (vertexCount == 1) {
            return 1;
        }
        if (vertexCount == 2) {
            return vertices[0] != vertices[1] ? 2 : 1;
        }
        if (vertices[0] != vertices[1] && vertices[0] != vertices[2] && vertices[1] != vertices[2]) {
            return 3;
        }
        if (vertices[0] == vertices[1] && vertices[0] == vertices[2]) {
            return 1;
        }
        return 2;
    }

    private static boolean b3CheckFastEdges(b3Transform transformA, b3Vec3 localEdgeA,
            b3Transform transformB, b3Vec3 localEdgeB, b3Vec3 axis0) {
        b3Vec3 edgeA = b3RotateVector(transformA.q, localEdgeA);
        b3Vec3 edgeB = b3RotateVector(transformB.q, localEdgeB);
        return b3Dot(b3Cross(edgeA, edgeB), axis0) < 0.0f;
    }

    private static void b3ConfigureEdgeSeparation(B3SeparationFunction function,
            b3Vec3 vertexA1, b3Vec3 vertexA2,
            b3Vec3 vertexB1, b3Vec3 vertexB2,
            b3Quat rotationA, b3Quat rotationB,
            b3Vec3 deltaP, float toleranceSquared,
            b3Vec3 fallbackNormal) {
        b3Vec3 localEdgeA = b3Normalize(b3Sub(vertexA2, vertexA1));
        b3Vec3 localEdgeB = b3Normalize(b3Sub(vertexB2, vertexB1));
        b3Vec3 edgeA = b3RotateVector(rotationA, localEdgeA);
        b3Vec3 edgeB = b3RotateVector(rotationB, localEdgeB);
        b3Vec3 axis = b3Cross(edgeA, edgeB);
        if (b3LengthSquared(axis) < toleranceSquared) {
            function.type = B3_SEPARATION_VERTICES;
            function.witness1 = fallbackNormal.copy();
            return;
        }
        b3Vec3 delta = b3Add(b3Sub(b3RotateVector(rotationB, vertexB1),
                b3RotateVector(rotationA, vertexA1)), deltaP);
        if (b3Dot(delta, axis) < 0.0f) {
            axis = b3Neg(axis);
            localEdgeB = b3Neg(localEdgeB);
        }
        boolean fastEdges = b3CheckFastEdges(b3GetFinalSweepTransform(function.sweepA), localEdgeA,
                b3GetFinalSweepTransform(function.sweepB), localEdgeB, axis);
        if (fastEdges) {
            function.type = B3_SEPARATION_VERTICES;
            function.witness1 = b3Normalize(axis);
        } else {
            function.type = B3_SEPARATION_EDGES;
            function.witness1 = localEdgeA;
            function.witness2 = localEdgeB;
        }
    }

    private static B3SeparationFunction b3MakeSeparationFunction(b3SimplexCache cache,
            b3ShapeProxy proxyA, b3Sweep sweepA,
            b3ShapeProxy proxyB, b3Sweep sweepB,
            b3Vec3 worldNormal, float time) {
        if (cache.count < 1 || cache.count > 3 || !b3IsNormalized(worldNormal)) {
            throw new IllegalArgumentException("invalid separation cache or normal");
        }
        B3SeparationFunction function = new B3SeparationFunction();
        function.proxyA = proxyA;
        function.proxyB = proxyB;
        function.sweepA = sweepA.copy();
        function.sweepB = sweepB.copy();
        function.type = B3_SEPARATION_UNKNOWN;
        int[] indexA = { cache.indexA[0], cache.indexA[1], cache.indexA[2] };
        int[] indexB = { cache.indexB[0], cache.indexB[1], cache.indexB[2] };
        int uniqueA = b3UniqueCount(cache.count, indexA);
        int uniqueB = b3UniqueCount(cache.count, indexB);
        b3Transform transformA = b3GetSweepTransform(sweepA, time);
        b3Transform transformB = b3GetSweepTransform(sweepB, time);
        b3Vec3 deltaP = b3Sub(transformB.p, transformA.p);

        if (cache.count == 1) {
            function.type = B3_SEPARATION_VERTICES;
            function.witness1 = worldNormal.copy();
            return function;
        }
        if (cache.count == 2) {
            if (uniqueA == 2 && uniqueB == 2) {
                b3ConfigureEdgeSeparation(function,
                        proxyA.points[indexA[0]], proxyA.points[indexA[1]],
                        proxyB.points[indexB[0]], proxyB.points[indexB[1]],
                        transformA.q, transformB.q, deltaP, 0.05f * 0.05f, worldNormal);
            } else {
                function.type = B3_SEPARATION_VERTICES;
                function.witness1 = worldNormal.copy();
            }
            return function;
        }

        if (uniqueA == 3) {
            b3Vec3 a1 = proxyA.points[indexA[0]];
            b3Vec3 a2 = proxyA.points[indexA[1]];
            b3Vec3 a3 = proxyA.points[indexA[2]];
            b3Vec3 localAxis = b3Normalize(b3Cross(b3Sub(a2, a1), b3Sub(a3, a1)));
            b3Vec3 axis = b3RotateVector(transformA.q, localAxis);
            b3Vec3 localPointA = b3MulSV(1.0f / 3.0f, b3Add(b3Add(a1, a2), a3));
            b3Vec3 localPointB = proxyB.points[indexB[0]];
            b3Vec3 delta = b3Add(b3Sub(b3RotateVector(transformB.q, localPointB),
                    b3RotateVector(transformA.q, localPointA)), deltaP);
            if (b3Dot(delta, axis) < 0.0f) {
                localAxis = b3Neg(localAxis);
            }
            function.type = B3_SEPARATION_FACE_A;
            function.witness1 = localAxis;
            function.witness2 = localPointA;
            return function;
        }
        if (uniqueB == 3) {
            b3Vec3 b1 = proxyB.points[indexB[0]];
            b3Vec3 b2 = proxyB.points[indexB[1]];
            b3Vec3 b3 = proxyB.points[indexB[2]];
            b3Vec3 localAxis = b3Normalize(b3Cross(b3Sub(b2, b1), b3Sub(b3, b1)));
            b3Vec3 axis = b3RotateVector(transformB.q, localAxis);
            b3Vec3 localPointA = proxyA.points[indexA[0]];
            b3Vec3 localPointB = b3MulSV(1.0f / 3.0f, b3Add(b3Add(b1, b2), b3));
            b3Vec3 delta = b3Sub(b3Sub(b3RotateVector(transformA.q, localPointA),
                    b3RotateVector(transformB.q, localPointB)), deltaP);
            if (b3Dot(delta, axis) < 0.0f) {
                localAxis = b3Neg(localAxis);
            }
            function.type = B3_SEPARATION_FACE_B;
            function.witness1 = localAxis;
            function.witness2 = localPointB;
            return function;
        }

        if (indexA[0] == indexA[1]) {
            indexA[1] = indexA[2];
        }
        if (indexB[0] == indexB[1]) {
            indexB[1] = indexB[2];
        }
        b3ConfigureEdgeSeparation(function,
                proxyA.points[indexA[0]], proxyA.points[indexA[1]],
                proxyB.points[indexB[0]], proxyB.points[indexB[1]],
                transformA.q, transformB.q, deltaP, 0.005f * 0.005f, worldNormal);
        return function;
    }

    private static float b3FindMinSeparation(B3SeparationFunction function, int[] indexA, int[] indexB,
            float time) {
        b3Transform transformA = b3GetSweepTransform(function.sweepA, time);
        b3Transform transformB = b3GetSweepTransform(function.sweepB, time);
        if (function.type == B3_SEPARATION_VERTICES) {
            b3Vec3 axis = function.witness1;
            indexA[0] = b3GetPointSupport(function.proxyA.points, function.proxyA.count,
                    b3InvRotateVector(transformA.q, axis));
            indexB[0] = b3GetPointSupport(function.proxyB.points, function.proxyB.count,
                    b3InvRotateVector(transformB.q, b3Neg(axis)));
            b3Vec3 delta = b3Add(b3Sub(b3RotateVector(transformB.q, function.proxyB.points[indexB[0]]),
                    b3RotateVector(transformA.q, function.proxyA.points[indexA[0]])),
                    b3Sub(transformB.p, transformA.p));
            return b3Dot(delta, axis);
        }
        if (function.type == B3_SEPARATION_EDGES) {
            b3Vec3 edgeA = b3RotateVector(transformA.q, function.witness1);
            b3Vec3 edgeB = b3RotateVector(transformB.q, function.witness2);
            b3Vec3 axis = b3Normalize(b3Cross(edgeA, edgeB));
            indexA[0] = b3GetPointSupport(function.proxyA.points, function.proxyA.count,
                    b3InvRotateVector(transformA.q, axis));
            indexB[0] = b3GetPointSupport(function.proxyB.points, function.proxyB.count,
                    b3Neg(b3InvRotateVector(transformB.q, axis)));
            b3Vec3 delta = b3Add(b3Sub(b3RotateVector(transformB.q, function.proxyB.points[indexB[0]]),
                    b3RotateVector(transformA.q, function.proxyA.points[indexA[0]])),
                    b3Sub(transformB.p, transformA.p));
            return b3Dot(delta, axis);
        }
        if (function.type == B3_SEPARATION_FACE_A) {
            b3Vec3 normal = b3RotateVector(transformA.q, function.witness1);
            indexA[0] = -1;
            indexB[0] = b3GetPointSupport(function.proxyB.points, function.proxyB.count,
                    b3Neg(b3InvRotateVector(transformB.q, normal)));
            return b3Dot(b3Sub(b3TransformPoint(transformB, function.proxyB.points[indexB[0]]),
                    b3TransformPoint(transformA, function.witness2)), normal);
        }
        if (function.type == B3_SEPARATION_FACE_B) {
            b3Vec3 normal = b3RotateVector(transformB.q, function.witness1);
            indexA[0] = b3GetPointSupport(function.proxyA.points, function.proxyA.count,
                    b3Neg(b3InvRotateVector(transformA.q, normal)));
            indexB[0] = -1;
            return b3Dot(b3Sub(b3TransformPoint(transformA, function.proxyA.points[indexA[0]]),
                    b3TransformPoint(transformB, function.witness2)), normal);
        }
        throw new IllegalStateException("unknown separation type");
    }

    private static float b3EvaluateSeparation(B3SeparationFunction function, int indexA, int indexB,
            float time) {
        b3Transform transformA = b3GetSweepTransform(function.sweepA, time);
        b3Transform transformB = b3GetSweepTransform(function.sweepB, time);
        if (function.type == B3_SEPARATION_VERTICES) {
            return b3Dot(b3Sub(b3TransformPoint(transformB, function.proxyB.points[indexB]),
                    b3TransformPoint(transformA, function.proxyA.points[indexA])), function.witness1);
        }
        if (function.type == B3_SEPARATION_EDGES) {
            b3Vec3 axis = b3Normalize(b3Cross(b3RotateVector(transformA.q, function.witness1),
                    b3RotateVector(transformB.q, function.witness2)));
            return b3Dot(b3Sub(b3TransformPoint(transformB, function.proxyB.points[indexB]),
                    b3TransformPoint(transformA, function.proxyA.points[indexA])), axis);
        }
        if (function.type == B3_SEPARATION_FACE_A) {
            b3Vec3 axis = b3RotateVector(transformA.q, function.witness1);
            return b3Dot(b3Sub(b3TransformPoint(transformB, function.proxyB.points[indexB]),
                    b3TransformPoint(transformA, function.witness2)), axis);
        }
        if (function.type == B3_SEPARATION_FACE_B) {
            b3Vec3 axis = b3RotateVector(transformB.q, function.witness1);
            return b3Dot(b3Sub(b3TransformPoint(transformA, function.proxyA.points[indexA]),
                    b3TransformPoint(transformB, function.witness2)), axis);
        }
        throw new IllegalStateException("unknown separation type");
    }

    private static void b3ForceFixedAxis(B3SeparationFunction function, float time) {
        b3Transform transformA = b3GetSweepTransform(function.sweepA, time);
        b3Transform transformB = b3GetSweepTransform(function.sweepB, time);
        function.witness1 = b3Normalize(b3Cross(b3RotateVector(transformA.q, function.witness1),
                b3RotateVector(transformB.q, function.witness2)));
        function.witness2 = new b3Vec3();
        function.type = B3_SEPARATION_VERTICES;
    }

    public static b3TOIOutput b3TimeOfImpact(b3TOIInput input) {
        if (input == null || input.proxyA == null || input.proxyB == null || input.sweepA == null
                || input.sweepB == null) {
            throw new IllegalArgumentException("complete TOI input is required");
        }
        b3TOIOutput output = new b3TOIOutput();
        output.state = b3_toiStateUnknown;
        output.fraction = -1.0f;
        b3Sweep sweepA = input.sweepA.copy();
        b3Sweep sweepB = input.sweepB.copy();
        b3Vec3 origin = sweepA.c1.copy();
        sweepA.c1 = new b3Vec3();
        sweepA.c2 = b3Sub(sweepA.c2, origin);
        sweepB.c1 = b3Sub(sweepB.c1, origin);
        sweepB.c2 = b3Sub(sweepB.c2, origin);
        int maxPushBackIterations = input.proxyA.count + input.proxyB.count;
        float linearSlop = B3_LINEAR_SLOP();
        float radius = input.proxyA.radius + input.proxyB.radius;
        float target = b3MaxFloat(linearSlop, input.useFullTOIRadius ? radius : radius - linearSlop);
        float tolerance = 0.25f * linearSlop;
        float time1 = 0.0f;
        int distanceIterations = 0;
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceInput distanceInput = new b3DistanceInput();
        distanceInput.proxyA = input.proxyA;
        distanceInput.proxyB = input.proxyB;
        distanceInput.useRadii = false;

        for (;;) {
            b3Transform transformA = b3GetSweepTransform(sweepA, time1);
            b3Transform transformB = b3GetSweepTransform(sweepB, time1);
            distanceInput.transform = b3InvMulTransforms(transformA, transformB);
            b3DistanceOutput distance = b3ShapeDistance(distanceInput, cache, null, 0);
            output.distance = distance.distance;
            b3Vec3 worldNormal = b3RotateVector(transformA.q, distance.normal);
            b3Vec3 worldPointA = b3TransformPoint(transformA, distance.pointA);
            b3Vec3 worldPointB = b3TransformPoint(transformA, distance.pointB);
            output.distanceIterations += 1;
            distanceIterations += 1;

            if (distance.distance <= 0.0f) {
                output.state = b3_toiStateOverlapped;
                output.fraction = 0.0f;
                b3Vec3 pointA = b3MulAdd(worldPointA, input.proxyA.radius, worldNormal);
                b3Vec3 pointB = b3MulAdd(worldPointB, -input.proxyB.radius, worldNormal);
                output.point = b3Add(b3Lerp(pointA, pointB, 0.5f), origin);
                output.normal = worldNormal;
                break;
            }
            if (distance.distance <= target + tolerance) {
                output.state = b3_toiStateHit;
                b3Vec3 pointA = b3MulAdd(worldPointA, input.proxyA.radius, worldNormal);
                b3Vec3 pointB = b3MulAdd(worldPointB, -input.proxyB.radius, worldNormal);
                output.point = b3Add(b3Lerp(pointA, pointB, 0.5f), origin);
                output.normal = worldNormal;
                output.fraction = time1;
                break;
            }
            if (distanceIterations == 25) {
                output.state = b3_toiStateFailed;
                output.fraction = time1;
                b3Vec3 pointA = b3MulAdd(worldPointA, input.proxyA.radius, worldNormal);
                b3Vec3 pointB = b3MulAdd(worldPointB, -input.proxyB.radius, worldNormal);
                output.point = b3Add(b3Lerp(pointA, pointB, 0.5f), origin);
                output.normal = worldNormal;
                break;
            }

            B3SeparationFunction function = b3MakeSeparationFunction(cache, input.proxyA, sweepA,
                    input.proxyB, sweepB, worldNormal, time1);
            boolean done = false;
            float time2 = input.maxFraction;
            int pushBackIterations = 0;
            for (;;) {
                int[] indexA = new int[1];
                int[] indexB = new int[1];
                float separation2 = b3FindMinSeparation(function, indexA, indexB, time2);
                if (separation2 - target > tolerance) {
                    output.state = b3_toiStateSeparated;
                    output.fraction = input.maxFraction;
                    done = true;
                    break;
                }
                if (separation2 >= target - tolerance) {
                    time1 = time2;
                    break;
                }
                float separation1 = b3EvaluateSeparation(function, indexA[0], indexB[0], time1);
                if (separation1 < target - tolerance) {
                    output.state = b3_toiStateFailed;
                    output.fraction = time1;
                    done = true;
                    break;
                }
                if (separation1 <= target + tolerance) {
                    output.state = b3_toiStateHit;
                    output.fraction = time1;
                    done = true;
                    break;
                }

                int rootIterationCount = 0;
                float a1 = time1;
                float a2 = time2;
                for (;;) {
                    float time = (rootIterationCount & 1) != 0
                            ? a1 + (target - separation1) * (a2 - a1) / (separation2 - separation1)
                            : 0.5f * (a1 + a2);
                    output.rootIterations += 1;
                    rootIterationCount += 1;
                    float separation = b3EvaluateSeparation(function, indexA[0], indexB[0], time);
                    if (b3AbsFloat(separation - target) <= tolerance) {
                        time2 = time;
                        break;
                    }
                    if (separation > target) {
                        a1 = time;
                        separation1 = separation;
                    } else {
                        a2 = time;
                        separation2 = separation;
                    }
                    if (rootIterationCount == 50) {
                        break;
                    }
                }
                if (rootIterationCount == 49 && function.type == B3_SEPARATION_EDGES) {
                    time2 = input.maxFraction;
                    b3ForceFixedAxis(function, time1);
                }
                output.pushBackIterations += 1;
                pushBackIterations += 1;
                if (pushBackIterations == maxPushBackIterations) {
                    break;
                }
            }
            if (done) {
                b3Vec3 pointA = b3MulAdd(worldPointA, input.proxyA.radius, worldNormal);
                b3Vec3 pointB = b3MulAdd(worldPointB, -input.proxyB.radius, worldNormal);
                output.point = b3Add(b3Lerp(pointA, pointB, 0.5f), origin);
                output.normal = worldNormal;
                break;
            }
        }
        if (output.state == b3_toiStateUnknown || output.fraction < 0.0f) {
            throw new IllegalStateException("TOI failed to produce a state");
        }
        return output;
    }

    public static boolean b3IsValidVec3(b3Vec3 a) {
        return b3IsValidFloat(a.x) && b3IsValidFloat(a.y) && b3IsValidFloat(a.z);
    }

    public static boolean b3IsValidQuat(b3Quat q) {
        return b3IsValidVec3(q.v) && b3IsValidFloat(q.s) && b3IsNormalizedQuat(q);
    }

    public static boolean b3IsValidTransform(b3Transform a) {
        return b3IsValidVec3(a.p) && b3IsValidQuat(a.q);
    }

    public static boolean b3IsValidMatrix3(b3Matrix3 a) {
        return b3IsValidVec3(a.cx) && b3IsValidVec3(a.cy) && b3IsValidVec3(a.cz);
    }

    public static boolean b3IsValidAABB(b3AABB a) {
        return b3IsValidVec3(a.lowerBound) && b3IsValidVec3(a.upperBound)
                && a.lowerBound.x <= a.upperBound.x && a.lowerBound.y <= a.upperBound.y
                && a.lowerBound.z <= a.upperBound.z;
    }

    public static boolean b3IsBoundedAABB(b3AABB a) {
        float huge = B3_HUGE();
        return a.lowerBound.x >= -huge && a.lowerBound.y >= -huge && a.lowerBound.z >= -huge
                && a.upperBound.x <= huge && a.upperBound.y <= huge && a.upperBound.z <= huge;
    }

    public static boolean b3IsSaneAABB(b3AABB a) {
        return b3IsValidAABB(a) && b3IsBoundedAABB(a);
    }

    public static boolean b3IsValidPlane(b3Plane a) {
        return b3IsValidVec3(a.normal) && b3IsNormalized(a.normal) && b3IsValidFloat(a.offset);
    }

    public static boolean b3IsValidPosition(b3Pos p) {
        return b3IsValidVec3(p);
    }

    public static boolean b3IsValidWorldTransform(b3WorldTransform t) {
        return b3IsValidPosition(t.p) && b3IsValidQuat(t.q);
    }

    public static b3Plane b3MakePlaneFromNormalAndPoint(b3Vec3 normal, b3Vec3 point) {
        return new b3Plane(normal, b3Dot(normal, point));
    }

    public static b3Plane b3MakePlaneFromPoints(b3Vec3 point1, b3Vec3 point2, b3Vec3 point3) {
        b3Vec3 normal = b3Normalize(b3Cross(b3Sub(point2, point1), b3Sub(point3, point1)));
        return new b3Plane(normal, b3Dot(normal, point1));
    }

    public static b3TrianglePoint b3ClosestPointOnTriangle(b3Vec3 a, b3Vec3 b, b3Vec3 c, b3Vec3 q) {
        b3Vec3 ab = b3Sub(b, a);
        b3Vec3 ac = b3Sub(c, a);
        b3Vec3 aq = b3Sub(q, a);
        float d1 = b3Dot(ab, aq);
        float d2 = b3Dot(ac, aq);
        if (d1 <= 0.0f && d2 <= 0.0f) {
            return new b3TrianglePoint(a, b3_featureVertex1);
        }
        b3Vec3 bq = b3Sub(q, b);
        float d3 = b3Dot(ab, bq);
        float d4 = b3Dot(ac, bq);
        if (d3 >= 0.0f && d4 <= d3) {
            return new b3TrianglePoint(b, b3_featureVertex2);
        }
        float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
            return new b3TrianglePoint(b3MulAdd(a, d1 / (d1 - d3), ab), b3_featureEdge1);
        }
        b3Vec3 cq = b3Sub(q, c);
        float d5 = b3Dot(ab, cq);
        float d6 = b3Dot(ac, cq);
        if (d6 >= 0.0f && d5 <= d6) {
            return new b3TrianglePoint(c, b3_featureVertex3);
        }
        float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
            return new b3TrianglePoint(b3MulAdd(a, d2 / (d2 - d6), ac), b3_featureEdge3);
        }
        float va = d3 * d6 - d5 * d4;
        if (va <= 0.0f && d4 >= d3 && d5 >= d6) {
            b3Vec3 bc = b3Sub(c, b);
            return new b3TrianglePoint(b3MulAdd(b, (d4 - d3) / ((d4 - d3) + (d5 - d6)), bc), b3_featureEdge2);
        }
        float t1 = vb / (va + vb + vc);
        float t2 = vc / (va + vb + vc);
        b3Vec3 point = b3MulAdd(a, t1, ab);
        return new b3TrianglePoint(b3MulAdd(point, t2, ac), b3_featureTriangleFace);
    }

    public static b3Plane b3TransformPlane(b3Transform transform, b3Plane plane) {
        b3Vec3 normal = b3RotateVector(transform.q, plane.normal);
        return new b3Plane(normal, plane.offset + b3Dot(normal, transform.p));
    }

    public static float b3PlaneSeparation(b3Plane plane, b3Vec3 point) {
        return b3Dot(plane.normal, point) - plane.offset;
    }

    /**
     * Solves a mover translation against collision planes and updates each accumulated push.
     *
     * @param targetDelta desired mover translation
     * @param planes mutable collision-plane array
     * @param count number of planes to consume
     * @return final translation and solver iteration count
     */
    public static b3PlaneSolverResult b3SolvePlanes(b3Vec3 targetDelta, b3CollisionPlane[] planes,
            int count) {
        Objects.requireNonNull(targetDelta, "targetDelta");
        Objects.requireNonNull(planes, "planes");
        if (count < 0 || count > planes.length) {
            throw new IllegalArgumentException("invalid plane count");
        }
        for (int i = 0; i < count; ++i) {
            Objects.requireNonNull(planes[i], "plane");
            planes[i].push = 0.0f;
        }

        b3Vec3 delta = targetDelta.copy();
        int iteration;
        for (iteration = 0; iteration < 20; ++iteration) {
            float totalPush = 0.0f;
            for (int planeIndex = 0; planeIndex < count; ++planeIndex) {
                b3CollisionPlane collisionPlane = planes[planeIndex];
                float separation = b3PlaneSeparation(collisionPlane.plane, delta) + B3_LINEAR_SLOP();
                float push = -separation;
                float accumulatedPush = collisionPlane.push;
                collisionPlane.push = b3ClampFloat(collisionPlane.push + push, 0.0f,
                        collisionPlane.pushLimit);
                push = collisionPlane.push - accumulatedPush;
                delta = b3MulAdd(delta, push, collisionPlane.plane.normal);
                totalPush += b3AbsFloat(push);
            }
            if (totalPush < B3_LINEAR_SLOP()) {
                break;
            }
        }

        b3PlaneSolverResult result = new b3PlaneSolverResult();
        result.delta = delta;
        result.iterationCount = iteration;
        return result;
    }

    /**
     * Clips a vector against planes that pushed the mover and opt into velocity clipping.
     *
     * @param vector input vector
     * @param planes collision planes previously passed to {@link #b3SolvePlanes}
     * @param count number of planes to consume
     * @return clipped vector
     */
    public static b3Vec3 b3ClipVector(b3Vec3 vector, b3CollisionPlane[] planes, int count) {
        Objects.requireNonNull(vector, "vector");
        Objects.requireNonNull(planes, "planes");
        if (count < 0 || count > planes.length) {
            throw new IllegalArgumentException("invalid plane count");
        }
        b3Vec3 result = vector.copy();
        for (int i = 0; i < count; ++i) {
            b3CollisionPlane plane = Objects.requireNonNull(planes[i], "plane");
            if (plane.push == 0.0f || !plane.clipVelocity) {
                continue;
            }
            result = b3MulSub(result, b3MinFloat(0.0f, b3Dot(result, plane.plane.normal)),
                    plane.plane.normal);
        }
        return result;
    }

    public static b3Matrix3 b3BoxInertia(float mass, b3Vec3 min, b3Vec3 max) {
        b3Vec3 delta = b3Sub(max, min);
        float ixx = mass * (delta.y * delta.y + delta.z * delta.z) / 12.0f;
        float iyy = mass * (delta.x * delta.x + delta.z * delta.z) / 12.0f;
        float izz = mass * (delta.x * delta.x + delta.y * delta.y) / 12.0f;
        return b3MakeDiagonalMatrix(ixx, iyy, izz);
    }

    public static b3Matrix3 b3RotateInertia(b3Quat q, b3Matrix3 centralInertia) {
        b3Matrix3 rotationMatrix = b3MakeMatrixFromQuat(q);
        return b3MulMM(rotationMatrix, b3MulMM(centralInertia, b3Transpose(rotationMatrix)));
    }

    private static b3BoxHull b3MakeBoxTemplate() {
        b3BoxHull box = new b3BoxHull();
        b3HullData hull = box.base;
        hull.version = B3_HULL_VERSION;
        hull.byteCount = 440;
        hull.vertexCount = 8;
        hull.edgeCount = 24;
        hull.faceCount = 6;
        // Analytic box edges stay perpendicular; upstream stores exact zero after rotation too.
        hull.edgeCosines = new float[12];
        hull.vertexOffset = 136;
        hull.pointOffset = 144;
        hull.edgeOffset = 240;
        hull.faceOffset = 336;
        hull.planeOffset = 344;

        int[] vertexEdges = { 8, 1, 0, 9, 13, 3, 5, 11 };
        hull.vertices = new b3HullVertex[8];
        for (int i = 0; i < hull.vertices.length; ++i) {
            hull.vertices[i] = new b3HullVertex(vertexEdges[i]);
        }
        hull.points = b3Vec3.array(8);

        int[][] edgeData = {
                { 2, 1, 2, 0 }, { 17, 0, 1, 5 }, { 4, 3, 1, 0 }, { 20, 2, 5, 3 },
                { 6, 5, 5, 0 }, { 23, 4, 6, 4 }, { 0, 7, 6, 0 }, { 18, 6, 2, 2 },
                { 10, 9, 0, 1 }, { 21, 8, 3, 5 }, { 12, 11, 3, 1 }, { 16, 10, 7, 2 },
                { 14, 13, 7, 1 }, { 19, 12, 4, 4 }, { 8, 15, 4, 1 }, { 22, 14, 0, 3 },
                { 7, 17, 3, 2 }, { 9, 16, 2, 5 }, { 11, 19, 6, 2 }, { 5, 18, 7, 4 },
                { 15, 21, 1, 3 }, { 1, 20, 0, 5 }, { 3, 23, 4, 3 }, { 13, 22, 5, 4 }
        };
        hull.edges = new b3HullHalfEdge[24];
        for (int i = 0; i < hull.edges.length; ++i) {
            int[] e = edgeData[i];
            hull.edges[i] = new b3HullHalfEdge(e[0], e[1], e[2], e[3]);
        }

        int[] faceEdges = { 0, 8, 16, 20, 19, 21 };
        hull.faces = new b3HullFace[6];
        hull.planes = new b3Plane[6];
        for (int i = 0; i < hull.faces.length; ++i) {
            hull.faces[i] = new b3HullFace(faceEdges[i]);
            hull.planes[i] = new b3Plane();
        }
        box.bindArrays();
        return box;
    }

    public static b3BoxHull b3MakeTransformedBoxHull(float hx, float hy, float hz, b3Transform transform) {
        b3BoxHull boxHull = b3MakeBoxTemplate();
        float minH = 0.2f * B3_LINEAR_SLOP();
        b3Vec3 h = b3Max(new b3Vec3(minH, minH, minH), new b3Vec3(hx, hy, hz));
        b3HullData hull = boxHull.base;

        hull.aabb = b3AABB_Transform(transform, new b3AABB(b3Neg(h), h));
        hull.surfaceArea = 8.0f * (h.x * h.y + h.x * h.z + h.y * h.z);
        hull.volume = 8.0f * h.x * h.y * h.z;
        hull.innerRadius = b3MinFloat(h.x, b3MinFloat(h.y, h.z));
        hull.center = transform.p.copy();
        hull.centralInertia = b3RotateInertia(transform.q, b3BoxInertia(hull.volume, b3Neg(h), h));

        b3Vec3 lower = b3Neg(h);
        b3Vec3 upper = h;
        hull.planes[0] = b3TransformPlane(transform,
                b3MakePlaneFromNormalAndPoint(b3Neg(b3Vec3_axisX), lower));
        hull.planes[1] = b3TransformPlane(transform, b3MakePlaneFromNormalAndPoint(b3Vec3_axisX, upper));
        hull.planes[2] = b3TransformPlane(transform,
                b3MakePlaneFromNormalAndPoint(b3Neg(b3Vec3_axisY), lower));
        hull.planes[3] = b3TransformPlane(transform, b3MakePlaneFromNormalAndPoint(b3Vec3_axisY, upper));
        hull.planes[4] = b3TransformPlane(transform,
                b3MakePlaneFromNormalAndPoint(b3Neg(b3Vec3_axisZ), lower));
        hull.planes[5] = b3TransformPlane(transform, b3MakePlaneFromNormalAndPoint(b3Vec3_axisZ, upper));

        hull.points[0] = b3TransformPoint(transform, new b3Vec3(h.x, h.y, h.z));
        hull.points[1] = b3TransformPoint(transform, new b3Vec3(-h.x, h.y, h.z));
        hull.points[2] = b3TransformPoint(transform, new b3Vec3(-h.x, -h.y, h.z));
        hull.points[3] = b3TransformPoint(transform, new b3Vec3(h.x, -h.y, h.z));
        hull.points[4] = b3TransformPoint(transform, new b3Vec3(h.x, h.y, -h.z));
        hull.points[5] = b3TransformPoint(transform, new b3Vec3(-h.x, h.y, -h.z));
        hull.points[6] = b3TransformPoint(transform, new b3Vec3(-h.x, -h.y, -h.z));
        hull.points[7] = b3TransformPoint(transform, new b3Vec3(h.x, -h.y, -h.z));

        b3UpdateHullSoa(hull);
        B3HullFormat.applyLayout(hull);
        hull.hash = b3ComputeHullHash(hull);
        boxHull.bindArrays();
        return boxHull;
    }

    public static b3BoxHull b3MakeCubeHull(float halfWidth) {
        return b3MakeBoxHull(halfWidth, halfWidth, halfWidth);
    }

    public static b3BoxHull b3MakeOffsetBoxHull(float hx, float hy, float hz, b3Vec3 offset) {
        return b3MakeTransformedBoxHull(hx, hy, hz, new b3Transform(offset, b3Quat_identity));
    }

    public static b3BoxHull b3MakeBoxHull(float hx, float hy, float hz) {
        return b3MakeTransformedBoxHull(hx, hy, hz, b3Transform_identity);
    }

    public static void b3ScaleBox(b3Vec3 halfWidths, b3Transform transform, b3Vec3 postScale,
            float minHalfWidth) {
        if (!b3IsValidFloat(minHalfWidth) || minHalfWidth <= 0.0f) {
            throw new IllegalArgumentException("minHalfWidth must be finite and positive");
        }

        b3Quat q = transform.q.copy();
        if (postScale.x < 0.0f || postScale.y < 0.0f || postScale.z < 0.0f) {
            b3Matrix3 m = b3MakeMatrixFromQuat(q);
            m.cx.x *= postScale.x;
            m.cy.x *= postScale.x;
            m.cz.x *= postScale.x;
            m.cx.y *= postScale.y;
            m.cy.y *= postScale.y;
            m.cz.y *= postScale.y;
            m.cx.z *= postScale.z;
            m.cy.z *= postScale.z;
            m.cz.z *= postScale.z;
            m.cx = b3Normalize(m.cx);
            m.cy = b3Normalize(m.cy);
            m.cz = b3Normalize(m.cz);
            m.cx = postScale.x < 0.0f ? b3Neg(m.cx) : m.cx;
            m.cy = postScale.y < 0.0f ? b3Neg(m.cy) : m.cy;
            m.cz = postScale.z < 0.0f ? b3Neg(m.cz) : m.cz;
            q = b3MakeQuatFromMatrix(m);
        }

        b3Vec3 absScale = b3Abs(postScale);
        b3Vec3 h = halfWidths.copy();
        b3Vec3 p1 = b3Mul(absScale, b3RotateVector(q, b3Neg(h)));
        b3Vec3 p2 = b3Mul(absScale, b3RotateVector(q, h));
        b3Vec3 localP1 = b3InvRotateVector(q, p1);
        b3Vec3 localP2 = b3InvRotateVector(q, p2);
        b3Vec3 lower = b3Min(localP1, localP2);
        b3Vec3 upper = b3Max(localP1, localP2);
        b3Vec3 scaledHalfWidth = b3MulSV(0.5f, b3Sub(upper, lower));
        halfWidths.set(b3Max(scaledHalfWidth, new b3Vec3(minHalfWidth, minHalfWidth, minHalfWidth)));
        transform.p = b3Mul(postScale, transform.p);
        transform.q = q;
    }

    public static b3BoxHull b3MakeScaledBoxHull(b3Vec3 halfWidths, b3Transform transform, b3Vec3 postScale) {
        b3Vec3 h = halfWidths.copy();
        b3Transform xf = transform.copy();
        b3ScaleBox(h, xf, postScale, 4.0f * B3_LINEAR_SLOP());
        return b3MakeTransformedBoxHull(h.x, h.y, h.z, xf);
    }

    public static b3HullData b3CreateComplexHull(float radius) {
        return b3CreateComplexHull(radius, false);
    }

    /**
     * Builds the deterministic 32-point hull. Select the current revision to reject
     * shapes thinner than the linear slop, including very small spheres.
     */
    public static b3HullData b3CreateComplexHull(float radius, boolean useCurrentRevision) {
        b3Vec3[] points = b3Vec3.array(32);
        int state = 42;
        for (int i = 0; i < points.length; i++) {
            b3Vec3 point = points[i];
            do {
                state = state * 2147001325 + 715136305;
                point.x = (state & 0xffff) / 65535.0f - .5f;
                state = state * 2147001325 + 715136305;
                point.y = (state & 0xffff) / 65535.0f - .5f;
                state = state * 2147001325 + 715136305;
                point.z = (state & 0xffff) / 65535.0f - .5f;
            } while (b3Dot(point, point) > .25f);
            points[i] = b3MulSV(radius, b3Normalize(point));
        }
        b3HullData hull = B3Hull.createHull(points, points.length, points.length, useCurrentRevision);
        return hull == null || hull.version == B3HullFormat.VERSION ? hull
                : B3HullFormat.read(B3HullFormat.write(hull, false));
    }

    public static b3HullData b3CreateHull(b3Vec3[] points, int pointCount, int maxVertexCount) {
        return B3Hull.createHull(points, pointCount, maxVertexCount, true);
    }

    public static b3HullVertex[] b3GetHullVertices(b3HullData hull) {
        return hull.vertices;
    }

    public static b3Vec3[] b3GetHullPoints(b3HullData hull) {
        return hull.points;
    }

    public static b3HullHalfEdge[] b3GetHullEdges(b3HullData hull) {
        return hull.edges;
    }

    public static b3HullFace[] b3GetHullFaces(b3HullData hull) {
        return hull.faces;
    }

    public static b3Plane[] b3GetHullPlanes(b3HullData hull) {
        return hull.planes;
    }

    /**
     * Packs the native read-only vertex view with padded x values followed by padded y and z values.
     *
     * @param hull convex hull to inspect
     * @return packed vertex coordinates or {@code null} when unavailable
     */
    public static float[] b3GetHullSoaVertices(b3HullData hull) {
        return hull.soaVertexOffset == 0 ? null : packHullAxes(hull.vx, hull.vy, hull.vz);
    }

    /**
     * Returns a packed snapshot of the native read-only SoA normal view.
     * Each axis is padded to a multiple of eight with zeroes.
     *
     * @param hull convex hull to inspect
     * @return packed face normals or {@code null} when unavailable
     */
    public static float[] b3GetHullSoaNormals(b3HullData hull) {
        return hull.soaNormalOffset == 0 ? null : packHullAxes(hull.nx, hull.ny, hull.nz);
    }

    /**
     * Returns the read-only cosine view for adjacent faces at each full edge.
     *
     * @param hull convex hull to inspect
     * @return shared edge cosines or {@code null} when unavailable
     */
    public static float[] b3GetHullEdgeCosines(b3HullData hull) {
        return hull.edgeCosineOffset == 0 ? null : hull.edgeCosines;
    }

    private static float[] packHullAxes(float[] x, float[] y, float[] z) {
        float[] packed = new float[x.length + y.length + z.length];
        System.arraycopy(x, 0, packed, 0, x.length);
        System.arraycopy(y, 0, packed, x.length, y.length);
        System.arraycopy(z, 0, packed, x.length + y.length, z.length);
        return packed;
    }

    /**
     * Builds a counter-clockwise hull, sorting and welding the input in place.
     * The separate output array must have room for twice the input count.
     *
     * @param points input points, modified in place
     * @param count number of input points
     * @param hull destination for the hull vertices
     * @return number of hull vertices
     */
    public static int b3Hull2D(b3Point2D[] points, int count, b3Point2D[] hull) {
        return b3Hull2D(points, count, hull, 0);
    }

    /**
     * Builds a projected contact hull with optional collinear points, exact merging and index order.
     * The default order is counterclockwise. Index order uses the original indices of the points.
     *
     * @param points input points, sorted and merged in place
     * @param count number of input points
     * @param hull separate output buffer with room for twice the input count
     * @param flags combination of {@link #b3_hull2DKeepCollinear}, {@link #b3_hull2DExactMerge}
     *         and {@link #b3_hull2DIndexOrder}
     * @return number of hull vertices
     */
    public static int b3Hull2D(b3Point2D[] points, int count, b3Point2D[] hull, int flags) {
        return B3Hull2D.hull(points, count, hull, flags);
    }

    /**
     * Reduces a counter-clockwise hull in place by removing the least-area vertices.
     *
     * @param hull vertices in counter-clockwise order
     * @param count current vertex count
     * @param target desired vertex count
     * @return remaining vertex count
     */
    public static int b3SimplifyHull2D(b3Point2D[] hull, int count, int target) {
        return B3Hull2D.simplify(hull, count, target);
    }

    public static b3HullData b3CreateCylinder(float height, float radius, float yOffset, int sides) {
        if (height <= 0.0f || radius <= 0.0f || sides < 3 || sides > 32) {
            throw new IllegalArgumentException("invalid cylinder dimensions or side count");
        }
        int pointCount = 2 * sides;
        b3Vec3[] points = new b3Vec3[pointCount];
        float alpha = 0.0f;
        float deltaAlpha = 2.0f * B3_PI / sides;
        for (int index = 0; index < sides; ++index) {
            float sinAlpha = b3Sin(alpha);
            float cosAlpha = b3Cos(alpha);
            points[2 * index] = new b3Vec3(radius * cosAlpha, yOffset, radius * sinAlpha);
            points[2 * index + 1] = new b3Vec3(radius * cosAlpha, yOffset + height, radius * sinAlpha);
            alpha += deltaAlpha;
        }
        return b3CreateHull(points, pointCount, pointCount);
    }

    public static b3HullData b3CreateCone(float height, float radius1, float radius2, int slices) {
        if (height <= 0.0f || radius1 <= 0.0f || radius2 <= 0.0f || slices < 4 || slices > 32) {
            throw new IllegalArgumentException("invalid cone dimensions or slice count");
        }
        int pointCount = 2 * slices;
        b3Vec3[] points = new b3Vec3[pointCount];
        float alpha = 0.0f;
        float deltaAlpha = 2.0f * B3_PI / slices;
        for (int index = 0; index < slices; ++index) {
            float sinAlpha = b3Sin(alpha);
            float cosAlpha = b3Cos(alpha);
            points[2 * index] = new b3Vec3(radius1 * cosAlpha, 0.0f, radius1 * sinAlpha);
            points[2 * index + 1] = new b3Vec3(radius2 * cosAlpha, height, radius2 * sinAlpha);
            alpha += deltaAlpha;
        }
        return b3CreateHull(points, pointCount, pointCount);
    }

    public static b3HullData b3CreateRock(float radius) {
        int pointCount = 10;
        float phi = (1.0f + (float) Math.sqrt(5.0f)) / 2.0f;
        float theta = 2.0f * B3_PI / phi;
        b3CosSin cs = new b3CosSin(1.0f, 0.0f);
        b3CosSin deltaCS = b3ComputeCosSin(theta);
        b3Vec3[] points = new b3Vec3[pointCount];
        for (int i = 0; i < pointCount; ++i) {
            float z = 1.0f - (2.0f * i + 1.0f) / pointCount;
            float radiusXY = (float) Math.sqrt(1.0f - z * z);
            points[i] = new b3Vec3(radius * radiusXY * cs.cosine, radius * radiusXY * cs.sine, radius * z);
            b3CosSin cs0 = cs;
            cs = new b3CosSin(deltaCS.cosine * cs0.cosine - deltaCS.sine * cs0.sine,
                    deltaCS.sine * cs0.cosine + deltaCS.cosine * cs0.sine);
        }
        return b3CreateHull(points, pointCount, pointCount);
    }

    public static int b3FindHullSupportVertex(b3HullData hull, b3Vec3 direction) {
        int bestIndex = -1;
        float bestDot = -Float.MAX_VALUE;
        for (int i = 0; i < hull.vertexCount; ++i) {
            float dot = b3Dot(direction, hull.points[i]);
            if (dot > bestDot) {
                bestIndex = i;
                bestDot = dot;
            }
        }
        return bestIndex;
    }

    public static int b3FindHullSupportFace(b3HullData hull, b3Vec3 direction) {
        int bestIndex = -1;
        float bestDot = -Float.MAX_VALUE;
        for (int i = 0; i < hull.faceCount; ++i) {
            float dot = b3Dot(hull.planes[i].normal, direction);
            if (dot > bestDot) {
                bestIndex = i;
                bestDot = dot;
            }
        }
        return bestIndex;
    }

    public static boolean b3IsValidHull(b3HullData hull) {
        if (hull == null || (hull.version != B3_HULL_VERSION && hull.version != B3HullFormat.VERSION)
                || hull.vertexCount <= 0
                || hull.vertexCount != hull.vertices.length || hull.vertexCount != hull.points.length
                || hull.edgeCount != hull.edges.length || hull.faceCount != hull.faces.length
                || hull.faceCount != hull.planes.length
                || hull.vertexCount - hull.edgeCount / 2 + hull.faceCount != 2) {
            return false;
        }
        for (int i = 0; i < hull.vertexCount; ++i) {
            int edgeIndex = hull.vertices[i].edge;
            if (edgeIndex < 0 || edgeIndex >= hull.edgeCount || hull.edges[edgeIndex].origin != i) {
                return false;
            }
        }
        for (int i = 0; i < hull.edgeCount; i += 2) {
            if (i + 1 >= hull.edgeCount || hull.edges[i].twin != i + 1 || hull.edges[i + 1].twin != i) {
                return false;
            }
        }
        for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex) {
            int start = hull.faces[faceIndex].edge;
            if (start < 0 || start >= hull.edgeCount
                    || b3PlaneSeparation(hull.planes[faceIndex], hull.center) >= 0.0f) {
                return false;
            }
            int edgeIndex = start;
            int count = 0;
            do {
                b3HullHalfEdge edge = hull.edges[edgeIndex];
                if (edge.next < 0 || edge.next >= hull.edgeCount || edge.twin < 0
                        || edge.twin >= hull.edgeCount
                        || edge.face != faceIndex || hull.edges[edge.twin].twin != edgeIndex
                        || hull.edges[edge.next].origin != hull.edges[edge.twin].origin) {
                    return false;
                }
                edgeIndex = edge.next;
                if (++count > hull.edgeCount) {
                    return false;
                }
            } while (edgeIndex != start);
        }
        return hull.volume > 0.0f && hull.surfaceArea > 0.0f && hull.innerRadius > 0.0f;
    }

    public static b3HullData b3CloneHull(b3HullData hull) {
        return b3IsValidHull(hull) ? new b3HullData(hull) : null;
    }

    public static long b3HashHullData(b3HullData hull) {
        return hull.version == B3HullFormat.VERSION ? hull.hash : hull.hash * 0x9E3779B97F4A7C15L;
    }

    public static boolean b3CompareHullData(b3HullData hull1, b3HullData hull2) {
        if (hull1 == hull2) {
            return true;
        }
        return hull1 != null && hull2 != null && hull1.byteCount == hull2.byteCount
                && java.util.Arrays.equals(b3SerializeHull(hull1, false), b3SerializeHull(hull2, false));
    }

    public static b3HullData b3CloneAndTransformHull(b3HullData original, b3Transform transform,
            b3Vec3 scale) {
        if (!b3IsValidHull(original)) {
            return null;
        }
        b3HullData hull = new b3HullData(original);
        b3Vec3 safeScale = b3SafeScale(scale);
        if (safeScale.x * safeScale.y * safeScale.z < 0.0f) {
            for (int i = 0; i < hull.faceCount; ++i) {
                int startEdgeIndex = hull.faces[i].edge;
                int currentEdgeIndex = startEdgeIndex;
                int prevEdgeIndex = 0xFF;
                do {
                    b3HullHalfEdge edge = hull.edges[currentEdgeIndex];
                    if (edge.next == startEdgeIndex) {
                        prevEdgeIndex = currentEdgeIndex;
                        break;
                    }
                    currentEdgeIndex = edge.next;
                } while (currentEdgeIndex != startEdgeIndex);

                currentEdgeIndex = startEdgeIndex;
                do {
                    b3HullHalfEdge edge = hull.edges[currentEdgeIndex];
                    int nextIndex = edge.next;
                    edge.next = prevEdgeIndex;
                    if (currentEdgeIndex < edge.twin) {
                        b3HullHalfEdge twin = hull.edges[edge.twin];
                        int origin = edge.origin;
                        edge.origin = twin.origin;
                        twin.origin = origin;
                    }
                    prevEdgeIndex = currentEdgeIndex;
                    currentEdgeIndex = nextIndex;
                } while (currentEdgeIndex != startEdgeIndex);
            }
            for (int i = 0; i < hull.vertexCount; ++i) {
                hull.vertices[i].edge = hull.edges[hull.vertices[i].edge].twin;
            }
        }

        b3Matrix3 matrix = b3MakeMatrixFromQuat(transform.q);
        for (int i = 0; i < hull.vertexCount; ++i) {
            hull.points[i] = b3Add(b3MulMV(matrix, b3Mul(safeScale, hull.points[i])), transform.p);
        }
        for (int i = 0; i < hull.faceCount; ++i) {
            int count = 0;
            b3Vec3 centroid = new b3Vec3();
            b3Vec3 normal = new b3Vec3();
            int startEdgeIndex = hull.faces[i].edge;
            int currentEdgeIndex = startEdgeIndex;
            b3Vec3 origin = hull.points[hull.edges[currentEdgeIndex].origin];
            do {
                b3HullHalfEdge edge = hull.edges[currentEdgeIndex];
                b3HullHalfEdge twin = hull.edges[edge.twin];
                b3Vec3 v1 = b3Sub(hull.points[edge.origin], origin);
                b3Vec3 v2 = b3Sub(hull.points[twin.origin], origin);
                ++count;
                centroid = b3Add(centroid, v1);
                normal.x += (v1.y - v2.y) * (v1.z + v2.z);
                normal.y += (v1.z - v2.z) * (v1.x + v2.x);
                normal.z += (v1.x - v2.x) * (v1.y + v2.y);
                currentEdgeIndex = edge.next;
            } while (currentEdgeIndex != startEdgeIndex);
            centroid = b3MulSV(1.0f / (float) count, centroid);
            centroid = b3Add(centroid, origin);
            float area = b3Length(normal);
            normal = b3MulSV(1.0f / area, normal);
            hull.planes[i] = b3MakePlaneFromNormalAndPoint(normal, centroid);
        }
        b3UpdateHullBounds(hull);
        if (!b3UpdateHullBulkProperties(hull)) {
            return null;
        }
        b3UpdateHullEdgeCosines(hull);
        b3UpdateHullSoa(hull);
        B3HullFormat.applyLayout(hull);
        hull.hash = b3ComputeHullHash(hull);
        return b3IsValidHull(hull) ? hull : null;
    }

    public static void b3DestroyHull(b3HullData hull) {
        // Native Box3D releases one contiguous allocation. Java hulls are reclaimed by the GC.
    }

    public static b3MassData b3ComputeHullMass(b3HullData shape, float density) {
        b3MassData out = new b3MassData();
        out.mass = density * shape.volume;
        out.center = shape.center.copy();
        out.inertia = b3MulSM(density, shape.centralInertia);
        return out;
    }

    public static b3AABB b3ComputeHullAABB(b3HullData shape, b3Transform transform) {
        return b3AABB_Transform(transform, shape.aabb);
    }

    public static b3AABB b3ComputeSweptHullAABB(b3HullData shape, b3Transform xf1, b3Transform xf2) {
        return b3AABB_Union(b3AABB_Transform(xf1, shape.aabb), b3AABB_Transform(xf2, shape.aabb));
    }

    public static boolean b3OverlapHull(b3HullData shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = b3HullProxy(shape);
        input.proxyB = proxy;
        input.transform = b3InvMulTransforms(shapeTransform, b3Transform_identity);
        input.useRadii = true;
        return b3ShapeDistance(input, new b3SimplexCache(), null, 0).distance < 0.1f * B3_LINEAR_SLOP();
    }

    public static b3CastOutput b3RayCastHull(b3HullData shape, b3RayCastInput input) {
        if (!b3IsValidRay(input)) {
            throw new IllegalArgumentException("invalid ray");
        }
        b3CastOutput output = new b3CastOutput();
        float lower = 0.0f;
        float upper = input.maxFraction;
        int bestFace = -1;
        for (int faceIndex = 0; faceIndex < shape.faceCount; ++faceIndex) {
            b3Plane plane = shape.planes[faceIndex];
            float distance = plane.offset - b3Dot(plane.normal, input.origin);
            float denominator = b3Dot(plane.normal, input.translation);
            if (denominator == 0.0f) {
                if (distance < 0.0f) {
                    return output;
                }
            } else {
                float fraction = distance / denominator;
                if (denominator < 0.0f) {
                    if (fraction > lower) {
                        bestFace = faceIndex;
                        lower = fraction;
                    }
                } else if (fraction < upper) {
                    upper = fraction;
                }
                if (upper < lower) {
                    return output;
                }
            }
        }
        if (bestFace >= 0) {
            output.point = b3Add(input.origin, b3MulSV(lower, input.translation));
            output.normal = shape.planes[bestFace].normal.copy();
            output.fraction = lower;
            output.hit = true;
        } else {
            output.point = input.origin.copy();
            output.hit = true;
        }
        return output;
    }

    public static b3CastOutput b3ShapeCastHull(b3HullData shape, b3ShapeCastInput input) {
        b3ShapeCastPairInput pairInput = new b3ShapeCastPairInput();
        pairInput.proxyA = b3HullProxy(shape);
        pairInput.proxyB = input.proxy;
        pairInput.transform = b3Transform_identity.copy();
        pairInput.translationB = input.translation.copy();
        pairInput.maxFraction = input.maxFraction;
        pairInput.canEncroach = input.canEncroach;
        return b3ShapeCast(pairInput);
    }

    public static int b3CollideMoverAndHull(b3PlaneResult result, b3HullData shape, b3Capsule mover) {
        b3DistanceInput distanceInput = new b3DistanceInput();
        distanceInput.proxyA = b3HullProxy(shape);
        distanceInput.proxyB = new b3ShapeProxy(new b3Vec3[] { mover.center1, mover.center2 }, 2,
                mover.radius);
        distanceInput.transform = b3Transform_identity.copy();
        distanceInput.useRadii = false;
        b3DistanceOutput distanceOutput = b3ShapeDistance(distanceInput, new b3SimplexCache(), null, 0);
        if (distanceOutput.distance == 0.0f) {
            return 0;
        }
        if (distanceOutput.distance <= mover.radius) {
            result.plane = new b3Plane(distanceOutput.normal, mover.radius - distanceOutput.distance);
            result.point = distanceOutput.pointA.copy();
            result.triangleIndex = result.childIndex = result.materialIndex = 0;
            return 1;
        }
        return 0;
    }

    public static b3ShapeExtent b3ComputeHullExtent(b3HullData hull, b3Vec3 origin) {
        b3ShapeExtent extent = new b3ShapeExtent();
        extent.minExtent = hull.innerRadius;
        for (int i = 0; i < hull.vertexCount; ++i) {
            extent.maxExtent = b3Max(extent.maxExtent, b3Abs(b3Sub(hull.points[i], origin)));
        }
        return extent;
    }

    public static float b3ComputeHullProjectedArea(b3HullData hull, b3Vec3 direction) {
        float area = 0.0f;
        for (int i = 0; i < hull.faceCount; ++i) {
            int baseEdge = hull.faces[i].edge;
            b3HullHalfEdge edge = hull.edges[baseEdge];
            b3Vec3 p1 = hull.points[edge.origin];
            int edgeIndex = edge.next;
            edge = hull.edges[edgeIndex];
            b3Vec3 p2 = hull.points[edge.origin];
            edgeIndex = edge.next;
            do {
                edge = hull.edges[edgeIndex];
                b3Vec3 p3 = hull.points[edge.origin];
                b3Vec3 n = b3Cross(b3Sub(p2, p1), b3Sub(p3, p1));
                area += b3MaxFloat(b3Dot(n, direction), 0.0f);
                p2 = p3;
                edgeIndex = edge.next;
            } while (edgeIndex != baseEdge);
        }
        return 0.5f * area;
    }

    private static b3ShapeProxy b3HullProxy(b3HullData hull) {
        b3ShapeProxy proxy = new b3ShapeProxy();
        proxy.points = hull.points;
        proxy.count = hull.vertexCount;
        proxy.radius = 0.0f;
        return proxy;
    }

    private static final class b3ClipVertex {
        b3Vec3 position = new b3Vec3();
        float separation;
        b3FeaturePair pair = new b3FeaturePair();

        b3ClipVertex() {
        }

        b3ClipVertex(b3ClipVertex other) {
            position = other.position.copy();
            separation = other.separation;
            pair = new b3FeaturePair(other.pair);
        }
    }

    public static b3FeaturePair b3MakeFeaturePair(int owner1, int index1, int owner2, int index2) {
        return new b3FeaturePair(owner1, index1, owner2, index2);
    }

    public static b3FeaturePair b3FlipPair(b3FeaturePair pair) {
        return new b3FeaturePair(pair.owner2 == b3_featureShapeA ? b3_featureShapeB : b3_featureShapeA,
                pair.index2, pair.owner1 == b3_featureShapeA ? b3_featureShapeB : b3_featureShapeA,
                pair.index1);
    }

    public static int b3MakeFeatureId(b3FeaturePair pair) {
        return (pair.owner1 & 0xFF) << 24 | (pair.index1 & 0xFF) << 16
                | (pair.owner2 & 0xFF) << 8 | pair.index2 & 0xFF;
    }

    private static int b3ClipSegment(b3ClipVertex[] segment, b3Plane plane) {
        int vertexCount = 0;
        b3ClipVertex vertex1 = new b3ClipVertex(segment[0]);
        b3ClipVertex vertex2 = new b3ClipVertex(segment[1]);
        float distance1 = b3PlaneSeparation(plane, vertex1.position);
        float distance2 = b3PlaneSeparation(plane, vertex2.position);
        if (distance1 <= 0.0f) {
            segment[vertexCount++] = vertex1;
        }
        if (distance2 <= 0.0f) {
            segment[vertexCount++] = vertex2;
        }
        if (distance1 * distance2 < 0.0f) {
            float t = distance1 / (distance1 - distance2);
            b3ClipVertex intersection = new b3ClipVertex();
            intersection.position = b3Add(b3MulSV(1.0f - t, vertex1.position), b3MulSV(t, vertex2.position));
            intersection.pair = new b3FeaturePair(distance1 > 0.0f ? vertex1.pair : vertex2.pair);
            segment[vertexCount++] = intersection;
        }
        return vertexCount;
    }

    public static void b3CollideSpheres(b3LocalManifold manifold, int capacity, b3Sphere sphereA,
            b3Sphere sphereB,
            b3Transform transformBtoA) {
        if (capacity == 0) {
            return;
        }
        b3Vec3 center1 = sphereA.center;
        b3Vec3 center2 = b3TransformPoint(transformBtoA, sphereB.center);
        float totalRadius = sphereA.radius + sphereB.radius;
        b3Vec3 offset = b3Sub(center2, center1);
        float distanceSq = b3LengthSquared(offset);
        float maxDistance = totalRadius + 4.0f * B3_LINEAR_SLOP();
        if (distanceSq > maxDistance * maxDistance) {
            return;
        }
        b3Vec3 normal = new b3Vec3(0.0f, 1.0f, 0.0f);
        float distance = (float) Math.sqrt(distanceSq);
        if (distance * distance > 1000.0f * Float.MIN_NORMAL) {
            normal = b3MulSV(1.0f / distance, offset);
        }
        b3Vec3 point = b3MulSV(0.5f,
                b3MulSub(b3Add(b3MulAdd(center1, sphereA.radius, normal), center2), sphereB.radius, normal));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.points[0].point = point;
        manifold.points[0].separation = distance - totalRadius;
        manifold.points[0].pair = new b3FeaturePair();
    }

    public static void b3CollideCapsuleAndSphere(b3LocalManifold manifold, int capacity, b3Capsule capsuleA,
            b3Sphere sphereB, b3Transform transformBtoA) {
        manifold.pointCount = 0;
        if (capacity < 1) {
            return;
        }
        b3Vec3 center = b3TransformPoint(transformBtoA, sphereB.center);
        float totalRadius = sphereB.radius + capsuleA.radius;
        b3Vec3 closestPoint = b3PointToSegmentDistance(capsuleA.center1, capsuleA.center2, center);
        b3Vec3 offset = b3Sub(center, closestPoint);
        float distanceSq = b3LengthSquared(offset);
        float maxDistance = totalRadius + 4.0f * B3_LINEAR_SLOP();
        if (distanceSq > maxDistance * maxDistance) {
            return;
        }
        b3Vec3 normal = new b3Vec3(0.0f, 1.0f, 0.0f);
        float distance = (float) Math.sqrt(distanceSq);
        if (distance * distance > 1000.0f * Float.MIN_NORMAL) {
            normal = b3MulSV(1.0f / distance, offset);
        }
        b3Vec3 point = b3MulSV(0.5f,
                b3MulAdd(b3Add(b3MulSub(center, sphereB.radius, normal), closestPoint), capsuleA.radius,
                        normal));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.points[0].point = point;
        manifold.points[0].separation = distance - totalRadius;
        manifold.points[0].pair = new b3FeaturePair();
    }

    public static void b3CollideHullAndSphere(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3Sphere sphereB, b3Transform transformBtoA, b3SimplexCache cache) {
        manifold.pointCount = 0;
        if (capacity == 0) {
            return;
        }
        b3Vec3 center = b3TransformPoint(transformBtoA, sphereB.center);
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = b3HullProxy(hullA);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { center }, 1, 0.0f);
        input.transform = b3Transform_identity.copy();
        input.useRadii = false;
        float radius = sphereB.radius;
        b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
        if (output.distance > radius + 4.0f * B3_LINEAR_SLOP()) {
            cache.metric = 0.0f;
            cache.count = 0;
            java.util.Arrays.fill(cache.indexA, 0);
            java.util.Arrays.fill(cache.indexB, 0);
            return;
        }
        b3Vec3 normal;
        b3Vec3 cA;
        float separation;
        if (output.distance > 100.0f * Math.ulp(1.0f)) {
            normal = b3Normalize(b3Sub(output.pointB, output.pointA));
            cA = b3MulAdd(center, -b3Dot(b3Sub(center, output.pointA), normal), normal);
            separation = output.distance - radius;
        } else {
            int bestIndex = -1;
            float bestDistance = -Float.MAX_VALUE;
            for (int i = 0; i < hullA.faceCount; ++i) {
                float distance = b3PlaneSeparation(hullA.planes[i], center);
                if (distance > bestDistance) {
                    bestIndex = i;
                    bestDistance = distance;
                }
            }
            normal = hullA.planes[bestIndex].normal.copy();
            cA = b3MulAdd(center, -b3Dot(b3Sub(center, output.pointA), normal), normal);
            separation = bestDistance - radius;
        }
        b3Vec3 cB = b3MulSub(center, radius, normal);
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.points[0].point = b3Lerp(cA, cB, 0.5f);
        manifold.points[0].separation = separation;
        manifold.points[0].pair = new b3FeaturePair();
    }

    public static void b3CollideCapsules(b3LocalManifold manifold, int capacity, b3Capsule capsuleA,
            b3Capsule capsuleB, b3Transform transformBtoA) {
        manifold.pointCount = 0;
        if (capacity < 2) {
            return;
        }
        b3Vec3 centerA1 = capsuleA.center1;
        b3Vec3 centerA2 = capsuleA.center2;
        b3Vec3 centerB1 = b3TransformPoint(transformBtoA, capsuleB.center1);
        b3Vec3 centerB2 = b3TransformPoint(transformBtoA, capsuleB.center2);
        float radius = capsuleA.radius + capsuleB.radius;
        float maxDistance = radius + 4.0f * B3_LINEAR_SLOP();
        b3SegmentDistanceResult result = b3SegmentDistance(centerA1, centerA2, centerB1, centerB2);
        b3Vec3 offset = b3Sub(result.point2, result.point1);
        float distanceSquared = b3LengthSquared(offset);
        float minDistance = 0.01f * B3_LINEAR_SLOP();
        if (distanceSquared > maxDistance * maxDistance || distanceSquared < minDistance * minDistance) {
            return;
        }
        float[] lengthA = new float[1];
        b3Vec3 edgeA = b3GetLengthAndNormalize(lengthA, b3Sub(centerA2, centerA1));
        if (lengthA[0] < B3_LINEAR_SLOP()) {
            return;
        }
        float[] lengthB = new float[1];
        b3Vec3 edgeB = b3GetLengthAndNormalize(lengthB, b3Sub(centerB2, centerB1));
        if (lengthB[0] < B3_LINEAR_SLOP()) {
            return;
        }
        b3Vec3 axis = b3Cross(edgeA, edgeB);
        if (b3LengthSquared(axis) < 0.05f * 0.05f) {
            b3Plane[] planesA = {
                    new b3Plane(b3Neg(edgeA), -b3Dot(edgeA, capsuleA.center1)),
                    new b3Plane(edgeA, b3Dot(edgeA, capsuleA.center2))
            };
            b3ClipVertex[] verticesB = { new b3ClipVertex(), new b3ClipVertex() };
            verticesB[0].position = centerB1.copy();
            verticesB[0].pair = b3MakeFeaturePair(b3_featureShapeA, 0, b3_featureShapeA, 0);
            verticesB[1].position = centerB2.copy();
            verticesB[1].pair = b3MakeFeaturePair(b3_featureShapeA, 1, b3_featureShapeA, 1);
            int pointCount = b3ClipSegment(verticesB, planesA[0]);
            if (pointCount == 2) {
                pointCount = b3ClipSegment(verticesB, planesA[1]);
            }
            if (pointCount == 2) {
                b3Vec3 closestPoint1 = b3PointToSegmentDistance(centerA1, centerA2, verticesB[0].position);
                b3Vec3 closestPoint2 = b3PointToSegmentDistance(centerA1, centerA2, verticesB[1].position);
                float distance1 = b3Distance(closestPoint1, verticesB[0].position);
                float distance2 = b3Distance(closestPoint2, verticesB[1].position);
                if (distance1 <= radius && distance2 <= radius) {
                    if (distance1 < minDistance || distance2 < minDistance) {
                        return;
                    }
                    b3Vec3 normal1 = b3MulSV(1.0f / distance1, b3Sub(verticesB[0].position, closestPoint1));
                    b3Vec3 normal2 = b3MulSV(1.0f / distance2, b3Sub(verticesB[1].position, closestPoint2));
                    b3Vec3 normal = b3Normalize(b3Add(normal1, normal2));
                    b3Vec3 point1 = b3MulSV(0.5f, b3MulSub(
                            b3Add(b3MulAdd(verticesB[0].position, capsuleA.radius, normal1), closestPoint1),
                            capsuleB.radius, normal));
                    b3Vec3 point2 = b3MulSV(0.5f, b3MulSub(
                            b3Add(b3MulAdd(verticesB[1].position, capsuleA.radius, normal2), closestPoint2),
                            capsuleB.radius, normal));
                    manifold.normal = normal;
                    manifold.pointCount = 2;
                    manifold.points[0].point = point1;
                    manifold.points[0].separation = distance1 - radius;
                    manifold.points[0].pair = new b3FeaturePair(verticesB[0].pair);
                    manifold.points[1].point = point2;
                    manifold.points[1].separation = distance2 - radius;
                    manifold.points[1].pair = new b3FeaturePair(verticesB[1].pair);
                    return;
                }
            }
        }
        float[] distance = new float[1];
        b3Vec3 normal = b3GetLengthAndNormalize(distance, offset);
        b3Vec3 point = b3MulSV(0.5f, b3MulSub(
                b3Add(b3MulAdd(result.point1, capsuleA.radius, normal), result.point2), capsuleB.radius,
                normal));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.points[0].point = point;
        manifold.points[0].separation = distance[0] - radius;
        manifold.points[0].pair = new b3FeaturePair();
    }

    public static void b3CollideHullAndCapsule(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3Capsule capsuleB, b3Transform transformBtoA, b3SimplexCache cache) {
        B3ConvexManifold.collideHullAndCapsule(manifold, capacity, hullA, capsuleB, transformBtoA, cache);
    }

    public static void b3CollideHulls(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3HullData hullB,
            b3Transform transformBtoA, b3SATCache cache) {
        B3ConvexManifold.collideHulls(manifold, capacity, hullA, hullB, transformBtoA, cache);
    }

    /**
     * Collides a triangle and sphere. The normal points from the triangle to the sphere.
     *
     * @param manifold destination for the contact points
     * @param capacity maximum number of contact points
     * @param triangleA three triangle vertices
     * @param sphereB sphere in the same frame
     */
    public static void b3CollideTriangleAndSphere(b3LocalManifold manifold, int capacity,
            b3Vec3[] triangleA, b3Sphere sphereB) {
        B3TriangleManifold.collideSphereAndTriangle(manifold, capacity, sphereB, triangleA);
    }

    /**
     * Collides a triangle and capsule. The normal points from the triangle to the capsule.
     *
     * @param manifold destination for the contact points
     * @param capacity maximum number of contact points
     * @param triangleA three triangle vertices
     * @param capsuleB capsule in the same frame
     * @param cache simplex cache for repeated queries
     */
    public static void b3CollideTriangleAndCapsule(b3LocalManifold manifold, int capacity,
            b3Vec3[] triangleA, b3Capsule capsuleB, b3SimplexCache cache) {
        B3TriangleManifold.collideTriangleAndCapsule(manifold, capacity, triangleA, capsuleB, cache);
    }

    /**
     * Collides a triangle and hull, with triangle vertices expressed in the hull frame.
     * The normal points from the triangle to the hull.
     *
     * @param manifold destination for the contact points
     * @param capacity maximum number of contact points
     * @param v1 first vertex
     * @param v2 second vertex
     * @param v3 third vertex
     * @param triangleFlags retained for compatibility with the earlier native signature
     * @param hullB convex hull
     * @param cache separating axis cache
     * @param enableSpeculative whether to include speculative contacts
     */
    public static void b3CollideTriangleAndHull(b3LocalManifold manifold, int capacity,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, int triangleFlags,
            b3HullData hullB, b3SATCache cache, boolean enableSpeculative) {
        B3TriangleManifold.collideTriangleAndHull(manifold, capacity, v1, v2, v3, hullB, cache,
                enableSpeculative, false);
    }

    /**
     * Collides a triangle with a convex hull using the Box3D 804557e mesh rest offset and edge test.
     * Supply all three vertices in the local frame of the hull.
     *
     * @param manifold destination for contact points
     * @param capacity available point slots, at least four
     * @param v1 first vertex
     * @param v2 second vertex
     * @param v3 third vertex
     * @param hullB convex hull
     * @param cache separating axis cache
     * @param enableSpeculative whether to include contacts beyond the mesh rest offset
     */
    public static void b3CollideTriangleAndHull(b3LocalManifold manifold, int capacity,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, b3HullData hullB, b3SATCache cache, boolean enableSpeculative) {
        B3TriangleManifold.collideTriangleAndHull(manifold, capacity, v1, v2, v3, hullB, cache,
                enableSpeculative, true);
    }

    /**
     * Computes up to eight mesh manifolds in mesh space. The transform maps the hull
     * into the mesh frame. Enable ghost filtering to account for neighboring triangles.
     */
    public static int b3CollideMeshAndHull(b3Manifold[] manifolds, int capacity, b3Mesh mesh,
            b3HullData hull, b3Transform transformBtoA, boolean enableSpeculative, boolean handleGhosts) {
        return B3MeshContacts.collide(manifolds, capacity, mesh, hull, null, transformBtoA,
                enableSpeculative, handleGhosts);
    }

    /**
     * Computes sphere contacts with a mesh. The transform maps the sphere into the mesh frame.
     * Entries beyond the returned count are left unchanged.
     */
    public static int b3CollideMeshAndSphere(b3Manifold[] manifolds, int capacity, b3Mesh mesh,
            b3Sphere sphere, b3Transform transformBtoA, boolean enableSpeculative, boolean handleGhosts) {
        return B3MeshContacts.collide(manifolds, capacity, mesh, null, sphere, transformBtoA,
                enableSpeculative, handleGhosts);
    }

    public static void b3CollideSphereAndTriangle(b3LocalManifold manifold, int capacity,
            b3Sphere sphereA, b3Vec3[] triangleB) {
        B3TriangleManifold.collideSphereAndTriangle(manifold, capacity, sphereA, triangleB);
    }

    public static void b3CollideCapsuleAndTriangle(b3LocalManifold manifold, int capacity,
            b3Capsule capsuleA, b3Vec3[] triangleB, b3SimplexCache cache) {
        B3TriangleManifold.collideCapsuleAndTriangle(manifold, capacity, capsuleA, triangleB, cache);
    }

    public static void b3CollideHullAndTriangle(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3,
            int triangleFlags, b3SATCache cache) {
        b3CollideHullAndTriangle(manifold, capacity, hullA, v1, v2, v3, triangleFlags, cache, true);
    }

    public static void b3CollideHullAndTriangle(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3,
            int triangleFlags, b3SATCache cache,
            boolean enableSpeculative) {
        B3TriangleManifold.collideHullAndTriangle(manifold, capacity, hullA, v1, v2, v3, cache,
                enableSpeculative);
    }

    static void b3UpdateHullBounds(b3HullData hull) {
        b3Vec3 lower = hull.points[0].copy();
        b3Vec3 upper = hull.points[0].copy();
        for (int i = 1; i < hull.vertexCount; ++i) {
            lower = b3Min(lower, hull.points[i]);
            upper = b3Max(upper, hull.points[i]);
        }
        hull.aabb = new b3AABB(lower, upper);
    }

    static void b3UpdateHullSoa(b3HullData hull) {
        int vertices = (hull.vertexCount + 7) & ~7;
        int normals = (hull.faceCount + 7) & ~7;
        if (hull.vx.length != vertices) {
            hull.vx = new float[vertices];
            hull.vy = new float[vertices];
            hull.vz = new float[vertices];
        }
        if (hull.nx.length != normals) {
            hull.nx = new float[normals];
            hull.ny = new float[normals];
            hull.nz = new float[normals];
        }
        for (int i = 0; i < vertices; i++) {
            b3Vec3 point = hull.points[i < hull.vertexCount ? i : 0];
            hull.vx[i] = point.x;
            hull.vy[i] = point.y;
            hull.vz[i] = point.z;
        }
        for (int i = 0; i < normals; i++) {
            if (i < hull.faceCount) {
                b3Vec3 normal = hull.planes[i].normal;
                hull.nx[i] = normal.x;
                hull.ny[i] = normal.y;
                hull.nz[i] = normal.z;
            } else {
                hull.nx[i] = hull.ny[i] = hull.nz[i] = 0;
            }
        }
    }

    static void b3UpdateHullEdgeCosines(b3HullData hull) {
        int count = hull.edgeCount / 2;
        if (hull.edgeCosines.length != count) {
            hull.edgeCosines = new float[count];
        }
        for (int i = 0; i < count; i++) {
            hull.edgeCosines[i] = b3Dot(hull.planes[hull.edges[2 * i].face].normal,
                    hull.planes[hull.edges[2 * i + 1].face].normal);
        }
    }

    static boolean b3UpdateHullBulkProperties(b3HullData hull) {
        float area = 0.0f;
        float volume = 0.0f;
        b3Vec3 center = new b3Vec3();
        b3Vec3 origin = hull.points[0];
        float xx = 0.0f;
        float xy = 0.0f;
        float yy = 0.0f;
        float xz = 0.0f;
        float zz = 0.0f;
        float yz = 0.0f;

        for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex) {
            b3HullHalfEdge edge1 = hull.edges[hull.faces[faceIndex].edge];
            b3HullHalfEdge edge2 = hull.edges[edge1.next];
            b3HullHalfEdge edge3 = hull.edges[edge2.next];
            b3Vec3 v1 = b3Sub(hull.points[edge1.origin], origin);
            do {
                b3Vec3 v2 = b3Sub(hull.points[edge2.origin], origin);
                b3Vec3 v3 = b3Sub(hull.points[edge3.origin], origin);
                area += b3Length(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)));
                float det = b3ScalarTripleProduct(v1, v2, v3);
                volume += det;
                b3Vec3 v4 = b3Add(v1, b3Add(v2, v3));
                center = b3Add(center, b3MulSV(det, v4));
                xx += det * (v1.x * v1.x + v2.x * v2.x + v3.x * v3.x + v4.x * v4.x);
                yy += det * (v1.y * v1.y + v2.y * v2.y + v3.y * v3.y + v4.y * v4.y);
                zz += det * (v1.z * v1.z + v2.z * v2.z + v3.z * v3.z + v4.z * v4.z);
                xy += det * (v1.x * v1.y + v2.x * v2.y + v3.x * v3.y + v4.x * v4.y);
                xz += det * (v1.x * v1.z + v2.x * v2.z + v3.x * v3.z + v4.x * v4.z);
                yz += det * (v1.y * v1.z + v2.y * v2.z + v3.y * v3.z + v4.y * v4.z);
                edge2 = edge3;
                edge3 = hull.edges[edge3.next];
            } while (edge1 != edge3);
        }

        b3Vec3 localCenter = volume > 0.0f ? b3MulSV(0.25f / volume, center) : new b3Vec3();
        center = b3Add(localCenter, origin);
        float radius = Float.MAX_VALUE;
        for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex) {
            radius = b3MinFloat(radius, -b3PlaneSeparation(hull.planes[faceIndex], center));
        }
        b3Matrix3 inertia = new b3Matrix3(
                new b3Vec3(yy + zz, -xy, -xz),
                new b3Vec3(-xy, xx + zz, -yz),
                new b3Vec3(-xz, -yz, xx + yy));
        float mass = volume / 6.0f;
        hull.center = center;
        hull.centralInertia = b3SubMM(b3MulSM(1.0f / 120.0f, inertia), b3Steiner(mass, localCenter));
        hull.volume = mass;
        hull.surfaceArea = 0.5f * area;
        hull.innerRadius = radius;
        return mass > 0.0f && volume > 0.0f && area > 0.0f && radius > 0.0f;
    }

    static long b3ComputeHullHash(b3HullData hull) {
        byte[] bytes = b3SerializeHull(hull, true);
        if (hull.version == B3HullFormat.VERSION) {
            return b3Hash64NonZero(bytes, bytes.length);
        }
        int hash = b3Hash(B3_HASH_INIT, bytes, bytes.length);
        return Integer.toUnsignedLong(hash != 0 ? hash : 1);
    }

    static byte[] b3SerializeHull(b3HullData hull, boolean clearHash) {
        if (hull.version == B3HullFormat.VERSION) {
            return B3HullFormat.write(hull, clearHash);
        }
        ByteBuffer bytes = ByteBuffer.allocate(hull.byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, hull.version);
        bytes.putInt(8, hull.byteCount);
        bytes.putInt(12, clearHash ? 0 : (int) hull.hash);
        b3PutVec3(bytes, 16, hull.aabb.lowerBound);
        b3PutVec3(bytes, 28, hull.aabb.upperBound);
        bytes.putFloat(40, hull.surfaceArea);
        bytes.putFloat(44, hull.volume);
        bytes.putFloat(48, hull.innerRadius);
        b3PutVec3(bytes, 52, hull.center);
        b3PutMatrix3(bytes, 64, hull.centralInertia);
        bytes.putInt(100, hull.vertexCount);
        bytes.putInt(104, hull.vertexOffset);
        bytes.putInt(108, hull.pointOffset);
        bytes.putInt(112, hull.edgeCount);
        bytes.putInt(116, hull.edgeOffset);
        bytes.putInt(120, hull.faceCount);
        bytes.putInt(124, hull.faceOffset);
        bytes.putInt(128, hull.planeOffset);
        bytes.putInt(132, hull.padding);
        for (int i = 0; i < hull.vertexCount; ++i) {
            bytes.put(hull.vertexOffset + i, (byte) hull.vertices[i].edge);
            b3PutVec3(bytes, hull.pointOffset + 12 * i, hull.points[i]);
        }
        for (int i = 0; i < hull.edgeCount; ++i) {
            int offset = hull.edgeOffset + 4 * i;
            b3HullHalfEdge edge = hull.edges[i];
            bytes.put(offset, (byte) edge.next);
            bytes.put(offset + 1, (byte) edge.twin);
            bytes.put(offset + 2, (byte) edge.origin);
            bytes.put(offset + 3, (byte) edge.face);
        }
        for (int i = 0; i < hull.faceCount; ++i) {
            bytes.put(hull.faceOffset + i, (byte) hull.faces[i].edge);
            b3PutVec3(bytes, hull.planeOffset + 16 * i, hull.planes[i].normal);
            bytes.putFloat(hull.planeOffset + 16 * i + 12, hull.planes[i].offset);
        }
        return bytes.array();
    }

    private static void b3PutVec3(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static void b3PutMatrix3(ByteBuffer bytes, int offset, b3Matrix3 value) {
        b3PutVec3(bytes, offset, value.cx);
        b3PutVec3(bytes, offset + 12, value.cy);
        b3PutVec3(bytes, offset + 24, value.cz);
    }

    public static b3Vec3 b3ArbitraryPerp(b3Vec3 v) {
        b3Vec3 p;
        if (v.x < -0.5f || 0.5f < v.x) {
            float a = 0.67f;
            float b = -0.42f;
            p = new b3Vec3(a * v.y + b * v.z, -a * v.x, -b * v.x);
        } else if (v.y < -0.5f || 0.5f < v.y) {
            float a = 0.67f;
            float c = -0.42f;
            p = new b3Vec3(a * v.y, -a * v.x + c * v.z, -c * v.y);
        } else {
            float a = 0.67f;
            float b = -0.42f;
            p = new b3Vec3(a * v.z, b * v.z, -a * v.x - b * v.y);
        }
        return b3Normalize(p);
    }

    public static float b3ScalarTripleProduct(b3Vec3 a, b3Vec3 b, b3Vec3 c) {
        return b3Dot(a, b3Cross(b, c));
    }

    public static float b3Dot2(b3Vec2 a, b3Vec2 b) {
        return a.x * b.x + a.y * b.y;
    }

    public static b3Vec2 b3MulMV2(b3Matrix2 m, b3Vec2 a) {
        return new b3Vec2(m.cx.x * a.x + m.cy.x * a.y, m.cx.y * a.x + m.cy.y * a.y);
    }

    public static b3Matrix2 b3MulMM2(b3Matrix2 a, b3Matrix2 b) {
        return new b3Matrix2(b3MulMV2(a, b.cx), b3MulMV2(a, b.cy));
    }

    public static float b3Det2(b3Matrix2 m) {
        return m.cx.x * m.cy.y - m.cx.y * m.cy.x;
    }

    public static b3Matrix2 b3Invert2(b3Matrix2 m) {
        float det = b3Det2(m);
        if (b3AbsFloat(det) > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            return new b3Matrix2(new b3Vec2(invDet * m.cy.y, -invDet * m.cx.y),
                    new b3Vec2(-invDet * m.cy.x, invDet * m.cx.x));
        }
        return new b3Matrix2();
    }

    public static b3Vec2 b3Solve2(b3Matrix2 m, b3Vec2 b) {
        float det = b3Det2(m);
        if (det > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            return new b3Vec2(invDet * m.cy.y * b.x - invDet * m.cy.x * b.y,
                    -invDet * m.cx.y * b.x + invDet * m.cx.x * b.y);
        }
        return new b3Vec2();
    }
}
