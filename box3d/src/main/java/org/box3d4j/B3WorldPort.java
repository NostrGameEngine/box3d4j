package org.box3d4j;

import static org.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.box3d4j.B3.B3_HUGE;
import static org.box3d4j.B3.B3_IS_NULL;
import static org.box3d4j.B3.B3_LINEAR_SLOP;
import static org.box3d4j.B3.B3_MAX_CHILD_SHAPES;
import static org.box3d4j.B3.B3_MAX_MANIFOLD_POINTS;
import static org.box3d4j.B3.B3_MAX_MESH_CONTACT_TRIANGLES;
import static org.box3d4j.B3.B3_MAX_RESTITUTION_ITERATIONS;
import static org.box3d4j.B3.B3_MAX_SHAPES;
import static org.box3d4j.B3.B3_MAX_TASKS;
import static org.box3d4j.B3.B3_MAX_WORKERS;
import static org.box3d4j.B3.B3_MAX_WORLDS;
import static org.box3d4j.B3.B3_MAX_WORLD_IDS;
import static org.box3d4j.B3.B3_NULL_INDEX;
import static org.box3d4j.B3.B3_PI;
import static org.box3d4j.B3.B3_PROXY_ID;
import static org.box3d4j.B3.B3_PROXY_KEY;
import static org.box3d4j.B3.B3_PROXY_TYPE;
import static org.box3d4j.B3.B3_SECRET_COOKIE;
import static org.box3d4j.B3.B3_SHAPE_POWER;
import static org.box3d4j.B3.b3AABB_Center;
import static org.box3d4j.B3.b3AABB_Contains;
import static org.box3d4j.B3.b3AABB_Overlaps;
import static org.box3d4j.B3.b3AABB_Transform;
import static org.box3d4j.B3.b3AABB_Union;
import static org.box3d4j.B3.b3Abs;
import static org.box3d4j.B3.b3AbsFloat;
import static org.box3d4j.B3.b3Add;
import static org.box3d4j.B3.b3AddKey;
import static org.box3d4j.B3.b3AddMM;
import static org.box3d4j.B3.b3Alloc;
import static org.box3d4j.B3.b3AllocId;
import static org.box3d4j.B3.b3Atan2;
import static org.box3d4j.B3.b3Blend2;
import static org.box3d4j.B3.b3Blend3;
import static org.box3d4j.B3.b3BroadPhase_CreateProxy;
import static org.box3d4j.B3.b3BroadPhase_DestroyProxy;
import static org.box3d4j.B3.b3BroadPhase_EnlargeProxy;
import static org.box3d4j.B3.b3BroadPhase_MoveProxy;
import static org.box3d4j.B3.b3ClampFloat;
import static org.box3d4j.B3.b3ClampInt;
import static org.box3d4j.B3.b3ClearBit;
import static org.box3d4j.B3.b3CloneAndTransformHull;
import static org.box3d4j.B3.b3CloneHull;
import static org.box3d4j.B3.b3CollideCapsuleAndSphere;
import static org.box3d4j.B3.b3CollideCapsuleAndTriangle;
import static org.box3d4j.B3.b3CollideCapsules;
import static org.box3d4j.B3.b3CollideHullAndCapsule;
import static org.box3d4j.B3.b3CollideHullAndSphere;
import static org.box3d4j.B3.b3CollideHullAndTriangle;
import static org.box3d4j.B3.b3CollideHulls;
import static org.box3d4j.B3.b3CollideMoverAndCapsule;
import static org.box3d4j.B3.b3CollideMoverAndCompound;
import static org.box3d4j.B3.b3CollideMoverAndHeightField;
import static org.box3d4j.B3.b3CollideMoverAndHull;
import static org.box3d4j.B3.b3CollideMoverAndMesh;
import static org.box3d4j.B3.b3CollideMoverAndSphere;
import static org.box3d4j.B3.b3CollideSphereAndTriangle;
import static org.box3d4j.B3.b3CollideSpheres;
import static org.box3d4j.B3.b3CollideTriangleAndCapsule;
import static org.box3d4j.B3.b3CollideTriangleAndHull;
import static org.box3d4j.B3.b3CollideTriangleAndSphere;
import static org.box3d4j.B3.b3CompareHullData;
import static org.box3d4j.B3.b3ComputeCapsuleAABB;
import static org.box3d4j.B3.b3ComputeCapsuleMass;
import static org.box3d4j.B3.b3ComputeCompoundAABB;
import static org.box3d4j.B3.b3ComputeCosSin;
import static org.box3d4j.B3.b3ComputeHeightFieldAABB;
import static org.box3d4j.B3.b3ComputeHullAABB;
import static org.box3d4j.B3.b3ComputeHullExtent;
import static org.box3d4j.B3.b3ComputeHullMass;
import static org.box3d4j.B3.b3ComputeHullProjectedArea;
import static org.box3d4j.B3.b3ComputeMeshAABB;
import static org.box3d4j.B3.b3ComputeSphereAABB;
import static org.box3d4j.B3.b3ComputeSphereMass;
import static org.box3d4j.B3.b3ComputeSweptHullAABB;
import static org.box3d4j.B3.b3Conjugate;
import static org.box3d4j.B3.b3ContainsKey;
import static org.box3d4j.B3.b3Cos;
import static org.box3d4j.B3.b3CreateBroadPhase;
import static org.box3d4j.B3.b3CreateIdPool;
import static org.box3d4j.B3.b3Cross;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultFilterJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DeltaQuatToRotation;
import static org.box3d4j.B3.b3DestroyBroadPhase;
import static org.box3d4j.B3.b3DestroyIdPool;
import static org.box3d4j.B3.b3Det;
import static org.box3d4j.B3.b3Distance;
import static org.box3d4j.B3.b3DistanceSquared;
import static org.box3d4j.B3.b3Dot;
import static org.box3d4j.B3.b3DotQuat;
import static org.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.box3d4j.B3.b3DynamicTree_GetAABB;
import static org.box3d4j.B3.b3DynamicTree_GetHeight;
import static org.box3d4j.B3.b3DynamicTree_GetRootBounds;
import static org.box3d4j.B3.b3DynamicTree_GetUserData;
import static org.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.box3d4j.B3.b3DynamicTree_Query;
import static org.box3d4j.B3.b3DynamicTree_RayCast;
import static org.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.box3d4j.B3.b3Free;
import static org.box3d4j.B3.b3FreeId;
import static org.box3d4j.B3.b3GetBit;
import static org.box3d4j.B3.b3GetByteCount;
import static org.box3d4j.B3.b3GetCompoundChild;
import static org.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.box3d4j.B3.b3GetHullPoints;
import static org.box3d4j.B3.b3GetIdCount;
import static org.box3d4j.B3.b3GetLengthAndNormalize;
import static org.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3GetMeshTriangle;
import static org.box3d4j.B3.b3GetMilliseconds;
import static org.box3d4j.B3.b3GetQuatAngle;
import static org.box3d4j.B3.b3GetSweepTransform;
import static org.box3d4j.B3.b3GetSwingAngle;
import static org.box3d4j.B3.b3GetTicks;
import static org.box3d4j.B3.b3GetTwistAngle;
import static org.box3d4j.B3.b3InvMulQuat;
import static org.box3d4j.B3.b3InvMulTransforms;
import static org.box3d4j.B3.b3InvMulWorldTransforms;
import static org.box3d4j.B3.b3InvRotateVector;
import static org.box3d4j.B3.b3InvTransformPoint;
import static org.box3d4j.B3.b3InvTransformWorldPoint;
import static org.box3d4j.B3.b3InvertMatrix;
import static org.box3d4j.B3.b3InvertT;
import static org.box3d4j.B3.b3InvertTransform;
import static org.box3d4j.B3.b3IsNormalizedQuat;
import static org.box3d4j.B3.b3IsValidAABB;
import static org.box3d4j.B3.b3IsValidFloat;
import static org.box3d4j.B3.b3IsValidHull;
import static org.box3d4j.B3.b3IsValidMatrix3;
import static org.box3d4j.B3.b3IsValidPosition;
import static org.box3d4j.B3.b3IsValidQuat;
import static org.box3d4j.B3.b3IsValidTransform;
import static org.box3d4j.B3.b3IsValidVec3;
import static org.box3d4j.B3.b3IsValidWorldTransform;
import static org.box3d4j.B3.b3Length;
import static org.box3d4j.B3.b3LengthSquared;
import static org.box3d4j.B3.b3Lerp;
import static org.box3d4j.B3.b3LerpPosition;
import static org.box3d4j.B3.b3Log;
import static org.box3d4j.B3.b3MakeAABB;
import static org.box3d4j.B3.b3MakeCompoundChildSweep;
import static org.box3d4j.B3.b3MakeDebugColor;
import static org.box3d4j.B3.b3MakeFeatureId;
import static org.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.box3d4j.B3.b3Max;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3MaxInt;
import static org.box3d4j.B3.b3Min;
import static org.box3d4j.B3.b3MinFloat;
import static org.box3d4j.B3.b3MinInt;
import static org.box3d4j.B3.b3Mul;
import static org.box3d4j.B3.b3MulAdd;
import static org.box3d4j.B3.b3MulMM;
import static org.box3d4j.B3.b3MulMV;
import static org.box3d4j.B3.b3MulQuat;
import static org.box3d4j.B3.b3MulSV;
import static org.box3d4j.B3.b3MulSub;
import static org.box3d4j.B3.b3MulTransforms;
import static org.box3d4j.B3.b3MulWorldTransforms;
import static org.box3d4j.B3.b3NLerp;
import static org.box3d4j.B3.b3Neg;
import static org.box3d4j.B3.b3NegateMat3;
import static org.box3d4j.B3.b3NegateQuat;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3OffsetAABB;
import static org.box3d4j.B3.b3OffsetPos;
import static org.box3d4j.B3.b3OverlapCapsule;
import static org.box3d4j.B3.b3OverlapCompound;
import static org.box3d4j.B3.b3OverlapHeightField;
import static org.box3d4j.B3.b3OverlapHull;
import static org.box3d4j.B3.b3OverlapMesh;
import static org.box3d4j.B3.b3OverlapSphere;
import static org.box3d4j.B3.b3Perp;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3QueryCompound;
import static org.box3d4j.B3.b3QueryHeightField;
import static org.box3d4j.B3.b3QueryMesh;
import static org.box3d4j.B3.b3RayCastCapsule;
import static org.box3d4j.B3.b3RayCastCompound;
import static org.box3d4j.B3.b3RayCastHeightField;
import static org.box3d4j.B3.b3RayCastHull;
import static org.box3d4j.B3.b3RayCastMesh;
import static org.box3d4j.B3.b3RayCastSphere;
import static org.box3d4j.B3.b3RemoveKey;
import static org.box3d4j.B3.b3RotateVector;
import static org.box3d4j.B3.b3SafeScale;
import static org.box3d4j.B3.b3SetBitGrow;
import static org.box3d4j.B3.b3ShapeCastCapsule;
import static org.box3d4j.B3.b3ShapeCastCompound;
import static org.box3d4j.B3.b3ShapeCastHeightField;
import static org.box3d4j.B3.b3ShapeCastHull;
import static org.box3d4j.B3.b3ShapeCastMesh;
import static org.box3d4j.B3.b3ShapeCastSphere;
import static org.box3d4j.B3.b3ShapeDistance;
import static org.box3d4j.B3.b3ShapePairKey;
import static org.box3d4j.B3.b3Sin;
import static org.box3d4j.B3.b3Skew;
import static org.box3d4j.B3.b3Solve2;
import static org.box3d4j.B3.b3Solve3;
import static org.box3d4j.B3.b3Steiner;
import static org.box3d4j.B3.b3Sub;
import static org.box3d4j.B3.b3TimeOfImpact;
import static org.box3d4j.B3.b3ToRelativeTransform;
import static org.box3d4j.B3.b3TransformPoint;
import static org.box3d4j.B3.b3TransformWorldPoint;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3Transpose;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3Vec3_axisZ;
import static org.box3d4j.B3.b3Vec3_zero;
import static org.box3d4j.B3.b3_allFlatEdges;
import static org.box3d4j.B3.b3_bodyTypeCount;
import static org.box3d4j.B3.b3_capsuleShape;
import static org.box3d4j.B3.b3_colorAqua;
import static org.box3d4j.B3.b3_colorAzure;
import static org.box3d4j.B3.b3_colorBlack;
import static org.box3d4j.B3.b3_colorBlue;
import static org.box3d4j.B3.b3_colorChocolate;
import static org.box3d4j.B3.b3_colorCoral;
import static org.box3d4j.B3.b3_colorCyan;
import static org.box3d4j.B3.b3_colorDarkBlue;
import static org.box3d4j.B3.b3_colorDarkCyan;
import static org.box3d4j.B3.b3_colorDarkGray;
import static org.box3d4j.B3.b3_colorDarkOrange;
import static org.box3d4j.B3.b3_colorDimGray;
import static org.box3d4j.B3.b3_colorGold;
import static org.box3d4j.B3.b3_colorGoldenRod;
import static org.box3d4j.B3.b3_colorGray;
import static org.box3d4j.B3.b3_colorGreen;
import static org.box3d4j.B3.b3_colorHoneyDew;
import static org.box3d4j.B3.b3_colorKhaki;
import static org.box3d4j.B3.b3_colorLightBlue;
import static org.box3d4j.B3.b3_colorLightGray;
import static org.box3d4j.B3.b3_colorLightGreen;
import static org.box3d4j.B3.b3_colorLightSlateGray;
import static org.box3d4j.B3.b3_colorLightSteelBlue;
import static org.box3d4j.B3.b3_colorLime;
import static org.box3d4j.B3.b3_colorLimeGreen;
import static org.box3d4j.B3.b3_colorMagenta;
import static org.box3d4j.B3.b3_colorOrange;
import static org.box3d4j.B3.b3_colorPeachPuff;
import static org.box3d4j.B3.b3_colorPeru;
import static org.box3d4j.B3.b3_colorPink;
import static org.box3d4j.B3.b3_colorPlum;
import static org.box3d4j.B3.b3_colorRed;
import static org.box3d4j.B3.b3_colorRosyBrown;
import static org.box3d4j.B3.b3_colorSalmon;
import static org.box3d4j.B3.b3_colorSkyBlue;
import static org.box3d4j.B3.b3_colorSlateGray;
import static org.box3d4j.B3.b3_colorSnow;
import static org.box3d4j.B3.b3_colorSteelBlue;
import static org.box3d4j.B3.b3_colorTan;
import static org.box3d4j.B3.b3_colorTeal;
import static org.box3d4j.B3.b3_colorTurquoise;
import static org.box3d4j.B3.b3_colorViolet;
import static org.box3d4j.B3.b3_colorWheat;
import static org.box3d4j.B3.b3_colorWhite;
import static org.box3d4j.B3.b3_colorYellow;
import static org.box3d4j.B3.b3_colorYellowGreen;
import static org.box3d4j.B3.b3_compoundShape;
import static org.box3d4j.B3.b3_debugMaterialDead;
import static org.box3d4j.B3.b3_debugMaterialMatte;
import static org.box3d4j.B3.b3_debugMaterialMetallic;
import static org.box3d4j.B3.b3_debugMaterialSoft;
import static org.box3d4j.B3.b3_distanceJoint;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_edgePairAxis;
import static org.box3d4j.B3.b3_featureEdge1;
import static org.box3d4j.B3.b3_featureEdge2;
import static org.box3d4j.B3.b3_featureEdge3;
import static org.box3d4j.B3.b3_featureHullFace;
import static org.box3d4j.B3.b3_featureTriangleFace;
import static org.box3d4j.B3.b3_featureVertex1;
import static org.box3d4j.B3.b3_featureVertex2;
import static org.box3d4j.B3.b3_featureVertex3;
import static org.box3d4j.B3.b3_filterJoint;
import static org.box3d4j.B3.b3_flatEdge1;
import static org.box3d4j.B3.b3_flatEdge2;
import static org.box3d4j.B3.b3_flatEdge3;
import static org.box3d4j.B3.b3_heightShape;
import static org.box3d4j.B3.b3_hullShape;
import static org.box3d4j.B3.b3_kinematicBody;
import static org.box3d4j.B3.b3_meshShape;
import static org.box3d4j.B3.b3_motorJoint;
import static org.box3d4j.B3.b3_parallelJoint;
import static org.box3d4j.B3.b3_prismaticJoint;
import static org.box3d4j.B3.b3_revoluteJoint;
import static org.box3d4j.B3.b3_sphereShape;
import static org.box3d4j.B3.b3_sphericalJoint;
import static org.box3d4j.B3.b3_staticBody;
import static org.box3d4j.B3.b3_weldJoint;
import static org.box3d4j.B3.b3_wheelJoint;

/**
 * Java ownership layer for Box3D's lazy, unsigned-16-bit-bounded world registry.
 */
final class B3WorldPort {
    private static final B3SolverBackend SOLVER_BACKEND = B3SolverBackends.load();
    static final int B3_BODY_SKIP_GYRO = 1 << 8;
    private static final int B3_BODY_NAME_LENGTH = 18;
    private static final int B3_STATIC_SET = 0;
    private static final int B3_DISABLED_SET = 1;
    private static final int B3_AWAKE_SET = 2;
    private static final int B3_FIRST_SLEEPING_SET = 3;
    private static final int B3_IS_FAST = 0x00000040;
    private static final int B3_IS_SPEED_CAPPED = 0x00000100;
    private static final int B3_HAD_TIME_OF_IMPACT = 0x00000200;
    private static final int B3_BODY_TRANSIENT_FLAGS = B3_IS_FAST | B3_IS_SPEED_CAPPED
            | B3_HAD_TIME_OF_IMPACT;
    private static final b3Vec3 SOLVER_ZERO = new b3Vec3();
    private static final b3Matrix3 SOLVER_ZERO_MATRIX = new b3Matrix3();
    private static final ThreadLocal<SolverScratch> SOLVER_SCRATCH = ThreadLocal
            .withInitial(SolverScratch::new);
    private static final ThreadLocal<PairQueryContext> PAIR_QUERY_CONTEXT = ThreadLocal
            .withInitial(PairQueryContext::new);
    private static final b3TreeQueryCallbackFcn PAIR_QUERY_CALLBACK = B3WorldPort::queryPairCallback;
    private static final b3TreeQueryCallbackFcn COMPOUND_PAIR_QUERY_CALLBACK =
            B3WorldPort::queryCompoundPairCallback;
    private static final B3WorldRegistry<WorldSlot> WORLDS = new B3WorldRegistry<>(B3_MAX_WORLDS,
            B3_MAX_WORLD_IDS);
    private static int worldCount;
    private static int maxWorldCount;

    private B3WorldPort() {
    }

    static String solverBackendId() {
        return SOLVER_BACKEND.id();
    }

    static String solverBackendMode() {
        return SOLVER_BACKEND.implementationMode();
    }

    static boolean usedPersistentBodyStoreForTest(b3WorldId worldId) {
        return requireWorld(worldId).lastSolverUsedPersistentBodyStore;
    }

    static int solverBodyStoreGenerationForTest(b3WorldId worldId) {
        return requireWorld(worldId).solverBodyStore.generation;
    }

    static synchronized b3WorldId createWorld(b3WorldDef source) {
        return createWorld(source, true);
    }

    static synchronized b3WorldId createWorldForCurrentReference(b3WorldDef source) {
        return createWorld(source, true);
    }

    private static b3WorldId createWorld(b3WorldDef source, boolean currentReference) {
        if (source == null || source.internalValue != B3_SECRET_COOKIE) {
            throw new IllegalArgumentException("world definition must come from b3DefaultWorldDef");
        }
        b3WorldDef def = copyWorldDef(source);
        WorldSlot world = WORLDS
                .create((Integer index, Integer generation) -> new WorldSlot(index, generation, def,
                        currentReference));
        worldCount += 1;
        maxWorldCount = b3MaxInt(maxWorldCount, worldCount);
        return new b3WorldId(world.index + 1, world.generation);
    }

    static synchronized void destroyWorld(b3WorldId worldId) {
        WorldSlot world = getWorldUnsafe(worldId);
        if (world == null) {
            return;
        }
        checkStepIdle(world);
        disposeWorld(worldId, world);
        WORLDS.remove(world.index, world);
        worldCount -= 1;
    }

    static synchronized DebugShapeRestore resetWorldForReplay(b3WorldId worldId, b3WorldDef source) {
        WorldSlot world = getWorldUnsafe(worldId);
        if (world == null || source == null || source.internalValue != B3_SECRET_COOKIE) {
            throw new IllegalArgumentException("invalid replay world reset");
        }
        DebugShapeRestore debugShapes = detachDebugShapes(world);
        int index = world.index;
        int generation = world.generation;
        try {
            disposeWorld(worldId, world);
            WORLDS.replace(index, world,
                    new WorldSlot(index, generation, copyWorldDef(source), world.currentCrossSeeds != null));
            return debugShapes;
        } catch (RuntimeException failure) {
            releaseDetachedDebugShapes(debugShapes);
            throw failure;
        }
    }

    static synchronized void finishWorldReplayReset(b3WorldId worldId, DebugShapeRestore debugShapes,
            boolean restored) {
        if (debugShapes == null || debugShapes.finished) {
            return;
        }
        WorldSlot world = getWorldUnsafe(worldId);
        for (int i = 0; i < debugShapes.handles.length; ++i) {
            Object handle = debugShapes.handles[i];
            if (handle == null) {
                continue;
            }
            ShapeSlot shape = restored && world != null && i < world.shapes.size() ? world.shapes.get(i)
                    : null;
            if (shape != null && shape.alive && shape.generation == debugShapes.generations[i]
                    && shape.userShape == null) {
                shape.userShape = handle;
            } else if (debugShapes.destroy != null) {
                debugShapes.destroy.invoke(handle, debugShapes.context);
            }
        }
        debugShapes.finished = true;
    }

    private static DebugShapeRestore detachDebugShapes(WorldSlot world) {
        DebugShapeRestore restore = new DebugShapeRestore(world.shapes.size(), world.destroyDebugShape,
                world.userDebugShapeContext);
        for (int i = 0; i < world.shapes.size(); ++i) {
            ShapeSlot shape = world.shapes.get(i);
            if (shape == null || !shape.alive || shape.userShape == null) {
                continue;
            }
            restore.handles[i] = shape.userShape;
            restore.generations[i] = shape.generation;
            shape.userShape = null;
        }
        return restore;
    }

    private static void releaseDetachedDebugShapes(DebugShapeRestore restore) {
        if (restore == null || restore.finished) {
            return;
        }
        if (restore.destroy != null) {
            for (Object handle : restore.handles) {
                if (handle != null) {
                    restore.destroy.invoke(handle, restore.context);
                }
            }
        }
        restore.finished = true;
    }

    private static void disposeWorld(b3WorldId worldId, WorldSlot world) {
        finishCurrentTreeTask(world);
        if (world.recording != null) {
            stopRecording(worldId);
        }
        if (world.destroyDebugShape != null) {
            for (ShapeSlot shape : world.shapes) {
                if (shape != null && shape.alive && shape.userShape != null) {
                    world.destroyDebugShape.invoke(shape.userShape, world.userDebugShapeContext);
                }
            }
        }
        for (ShapeSlot shape : world.shapes) {
            if (shape != null && shape.alive && shape.type == b3_hullShape) {
                releaseHull(world, shape.hull);
                shape.hull = null;
            }
        }
        if (!world.hullDatabase.isEmpty() || !world.hullDatabaseByIdentity.isEmpty()) {
            throw new IllegalStateException("hull database reference leak");
        }
        b3DestroyBroadPhase(world.broadPhase);
        b3DestroyIdPool(world.bodyIdPool);
        b3DestroyIdPool(world.shapeIdPool);
        b3DestroyIdPool(world.contactIdPool);
        b3DestroyIdPool(world.jointIdPool);
        b3DestroyIdPool(world.islandIdPool);
        b3DestroyIdPool(world.solverSetIdPool);
        if (world.ownedScheduler != null) {
            world.ownedScheduler.close();
        }
    }

    static synchronized int getWorldCount() {
        return worldCount;
    }

    static synchronized int getMaxWorldCount() {
        return maxWorldCount;
    }

    static synchronized boolean isValid(b3WorldId worldId) {
        return getWorldUnsafe(worldId) != null;
    }

    static synchronized void enableSleeping(b3WorldId worldId, boolean flag) {
        WorldSlot world = requireWorld(worldId);
        if (world.enableSleep == flag) {
            return;
        }
        if (world.recording != null) {
            B3RecordingPort.recordWorldEnableSleeping(world.recording, worldId, flag);
        }
        world.enableSleep = flag;
        if (!flag) {
            for (BodySlot body : world.bodies) {
                if (body != null && body.alive && body.enabled && body.type != b3_staticBody) {
                    wakeConnected(world, body);
                }
            }
        }
    }

    static synchronized boolean isSleepingEnabled(b3WorldId worldId) {
        return requireWorld(worldId).enableSleep;
    }

    static synchronized void enableContinuous(b3WorldId worldId, boolean flag) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldEnableContinuous(world.recording, worldId, flag);
        }
        world.enableContinuous = flag;
    }

    static synchronized boolean isContinuousEnabled(b3WorldId worldId) {
        return requireWorld(worldId).enableContinuous;
    }

    static synchronized void enableWarmStarting(b3WorldId worldId, boolean flag) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldEnableWarmStarting(world.recording, worldId, flag);
        }
        world.enableWarmStarting = flag;
    }

    static synchronized boolean isWarmStartingEnabled(b3WorldId worldId) {
        return requireWorld(worldId).enableWarmStarting;
    }

    static synchronized int getAwakeBodyCount(b3WorldId worldId) {
        WorldSlot world = requireWorld(worldId);
        int count = 0;
        for (BodySlot body : world.bodies) {
            if (body != null && body.alive && body.enabled && body.type != b3_staticBody && body.awake) {
                count++;
            }
        }
        return count;
    }

    static synchronized void setRestitutionThreshold(b3WorldId worldId, float value) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetRestitutionThreshold(world.recording, worldId, value);
        }
        world.restitutionThreshold = b3ClampFloat(value, 0.0f, Float.MAX_VALUE);
    }

    static synchronized void setRestitutionIterations(b3WorldId id, int iterations) {
        WorldSlot world = requireWorld(id);
        iterations = b3ClampInt(iterations, 0, B3_MAX_RESTITUTION_ITERATIONS);
        if (iterations == world.restitutionIterations) {
            return;
        }
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetRestitutionIterations(world.recording, id, iterations);
        }
        world.restitutionIterations = iterations;
    }

    static synchronized int getRestitutionIterations(b3WorldId id) {
        return requireWorld(id).restitutionIterations;
    }

    static synchronized void enableRestitutionPropagation(b3WorldId id, boolean enabled) {
        WorldSlot world = requireWorld(id);
        if (enabled == world.enableRestitutionPropagation) {
            return;
        }
        if (world.recording != null) {
            B3RecordingPort.recordWorldEnableRestitutionPropagation(world.recording, id, enabled);
        }
        world.enableRestitutionPropagation = enabled;
    }

    static synchronized boolean isRestitutionPropagationEnabled(b3WorldId id) {
        return requireWorld(id).enableRestitutionPropagation;
    }

    static synchronized void setIsotropicInertiaTolerance(b3WorldId id, float tolerance) {
        if (!b3IsValidFloat(tolerance)) {
            throw new IllegalArgumentException("isotropic inertia tolerance must be finite");
        }
        WorldSlot world = requireWorld(id);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetIsotropicInertiaTolerance(world.recording, id, tolerance);
        }
        world.isotropicInertiaTolerance = b3ClampFloat(tolerance, 0, 1);
    }

    static synchronized float getIsotropicInertiaTolerance(b3WorldId id) {
        return requireWorld(id).isotropicInertiaTolerance;
    }

    static synchronized float getRestitutionThreshold(b3WorldId worldId) {
        return requireWorld(worldId).restitutionThreshold;
    }

    static synchronized void setHitEventThreshold(b3WorldId worldId, float value) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetHitEventThreshold(world.recording, worldId, value);
        }
        world.hitEventThreshold = b3ClampFloat(value, 0.0f, Float.MAX_VALUE);
    }

    static synchronized float getHitEventThreshold(b3WorldId worldId) {
        return requireWorld(worldId).hitEventThreshold;
    }

    static synchronized void setContactTuning(b3WorldId worldId, float hertz,
            float dampingRatio, float contactSpeed) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetContactTuning(world.recording, worldId, hertz, dampingRatio,
                    contactSpeed);
        }
        world.contactHertz = b3ClampFloat(hertz, 0.0f, Float.MAX_VALUE);
        world.contactDampingRatio = b3ClampFloat(dampingRatio, 0.0f, Float.MAX_VALUE);
        world.contactSpeed = b3ClampFloat(contactSpeed, 0.0f, Float.MAX_VALUE);
    }

    static synchronized void setContactRecycleDistance(b3WorldId worldId, float value) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetContactRecycleDistance(world.recording, worldId, value);
        }
        world.contactRecycleDistance = b3ClampFloat(value, 0.0f, Float.MAX_VALUE);
    }

    static synchronized float getContactRecycleDistance(b3WorldId worldId) {
        return requireWorld(worldId).contactRecycleDistance;
    }

    static synchronized void setMaximumLinearSpeed(b3WorldId worldId, float value) {
        if (!b3IsValidFloat(value) || value <= 0.0f) {
            throw new IllegalArgumentException("maximumLinearSpeed must be finite and positive");
        }
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetMaximumLinearSpeed(world.recording, worldId, value);
        }
        world.maximumLinearSpeed = value;
    }

    static synchronized float getMaximumLinearSpeed(b3WorldId worldId) {
        return requireWorld(worldId).maximumLinearSpeed;
    }

    static synchronized void setGravity(b3WorldId worldId, b3Vec3 gravity) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldSetGravity(world.recording, worldId, gravity);
        }
        world.gravity = gravity.copy();
    }

    static synchronized b3Vec3 getGravity(b3WorldId worldId) {
        return requireWorld(worldId).gravity.copy();
    }

    static synchronized void explode(b3WorldId worldId, b3ExplosionDef def) {
        if (def == null || def.position == null || !b3IsValidPosition(def.position)
                || !b3IsValidFloat(def.radius) || def.radius < 0.0f
                || !b3IsValidFloat(def.falloff) || def.falloff < 0.0f
                || !b3IsValidFloat(def.impulsePerArea)) {
            throw new IllegalArgumentException("invalid explosion definition");
        }
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldExplode(world.recording, worldId, def);
        }
        float extent = def.radius + def.falloff;
        b3AABB localBox = new b3AABB(new b3Vec3(-extent, -extent, -extent),
                new b3Vec3(extent, extent, extent));
        b3AABB aabb = b3OffsetAABB(localBox, def.position);
        ExplosionContext context = new ExplosionContext(world, def);
        b3DynamicTree_Query(world.broadPhase.trees[b3_dynamicBody], aabb, def.maskBits, false,
                (int proxyId, long userData, Object ignored) -> explosionCallback((int) userData, context),
                context);
    }

    static synchronized void rebuildStaticTree(b3WorldId worldId) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldRebuildStaticTree(world.recording, worldId);
        }
        b3DynamicTree_Rebuild(world.broadPhase.trees[b3_staticBody], true);
    }

    static synchronized void enableSpeculative(b3WorldId worldId, boolean flag) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording != null) {
            B3RecordingPort.recordWorldEnableSpeculative(world.recording, worldId, flag);
        }
        world.enableSpeculative = flag;
    }

    private static boolean explosionCallback(int shapeIndex, ExplosionContext context) {
        WorldSlot world = context.world;
        if (shapeIndex < 0 || shapeIndex >= world.shapes.size()) {
            return true;
        }
        ShapeSlot shape = world.shapes.get(shapeIndex);
        if (shape == null || !shape.alive || shape.explosionScale == 0.0f
                || shape.type != b3_sphereShape && shape.type != b3_capsuleShape
                        && shape.type != b3_hullShape) {
            return true;
        }
        BodySlot body = world.bodies.get(shape.bodyIndex);
        b3WorldTransform xf = new b3WorldTransform(body.position, body.rotation);
        b3Vec3 localPosition = b3InvTransformWorldPoint(xf, context.position);
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = shapeProxy(shape);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { localPosition }, 1, 0.0f);
        input.transform = b3Transform_identity.copy();
        input.useRadii = true;
        b3DistanceOutput output = b3ShapeDistance(input, new b3SimplexCache(), null, 0);
        if (output.distance > context.radius + context.falloff) {
            return true;
        }
        wakeConnected(world, body);
        if (!body.awake) {
            return true;
        }
        b3Vec3 closestPoint = output.distance == 0.0f ? shapeCentroid(shape) : output.pointA;
        b3Vec3 direction = b3Sub(closestPoint, localPosition);
        float epsilon = Math.ulp(1.0f);
        if (b3LengthSquared(direction) > 100.0f * epsilon * epsilon) {
            direction = b3Normalize(direction);
        } else {
            direction = b3Vec3_axisX.copy();
        }
        float area = shapeProjectedArea(shape, direction);
        float scale = 1.0f;
        if (output.distance > context.radius && context.falloff > 0.0f) {
            scale = b3ClampFloat((context.radius + context.falloff - output.distance) / context.falloff, 0.0f,
                    1.0f);
        }
        float magnitude = context.impulsePerArea * area * scale * shape.explosionScale;
        b3Vec3 impulse = b3MulSV(magnitude, b3RotateVector(xf.q, direction));
        body.linearVelocity = b3MulAdd(body.linearVelocity, body.inverseMass, impulse);
        b3Vec3 r = b3RotateVector(xf.q, b3Sub(closestPoint, body.localCenter));
        body.angularVelocity = b3Add(body.angularVelocity,
                b3MulMV(body.worldInverseInertia, b3Cross(r, impulse)));
        return true;
    }

    private static float shapeProjectedArea(ShapeSlot shape, b3Vec3 direction) {
        if (shape.type == b3_sphereShape) {
            return B3_PI * shape.sphere.radius * shape.sphere.radius;
        }
        if (shape.type == b3_capsuleShape) {
            float radius = shape.capsule.radius;
            float projectedLength = b3Length(
                    b3Cross(b3Sub(shape.capsule.center2, shape.capsule.center1), direction));
            return B3_PI * radius * radius + 2.0f * radius * projectedLength;
        }
        return b3ComputeHullProjectedArea(shape.hull, direction);
    }

    static synchronized void setUserData(b3WorldId worldId, Object userData) {
        requireWorld(worldId).userData = userData;
    }

    static synchronized Object getUserData(b3WorldId worldId) {
        return requireWorld(worldId).userData;
    }

    static synchronized void setFrictionCallback(b3WorldId worldId, b3FrictionCallback callback) {
        requireWorld(worldId).frictionCallback = callback != null ? callback : B3WorldPort::defaultFriction;
    }

    static synchronized void setRestitutionCallback(b3WorldId worldId, b3RestitutionCallback callback) {
        requireWorld(worldId).restitutionCallback = callback != null ? callback
                : B3WorldPort::defaultRestitution;
    }

    static synchronized void setCustomFilterCallback(b3WorldId worldId, b3CustomFilterFcn callback,
            Object context) {
        WorldSlot world = requireWorld(worldId);
        world.customFilterCallback = callback;
        world.customFilterContext = context;
    }

    static synchronized void setPreSolveCallback(b3WorldId worldId, b3PreSolveFcn callback, Object context) {
        WorldSlot world = requireWorld(worldId);
        world.preSolveCallback = callback;
        world.preSolveContext = context;
    }

    static synchronized void setWorkerCount(b3WorldId worldId, int count) {
        WorldSlot world = requireWorld(worldId);
        int clamped = b3ClampInt(count, 1, B3_MAX_WORKERS);
        if (clamped == world.workerCount) {
            return;
        }
        if (world.ownedScheduler != null) {
            world.ownedScheduler.close();
            world.ownedScheduler = null;
        }
        world.workerCount = clamped;
        if (!world.userProvidedScheduler && clamped > 1) {
            world.installBuiltInScheduler(clamped);
        } else if (!world.userProvidedScheduler) {
            world.installSerialScheduler();
        }
    }

    static synchronized int getWorkerCount(b3WorldId worldId) {
        return requireWorld(worldId).workerCount;
    }

    static synchronized void startRecording(b3WorldId worldId, b3Recording recording) {
        WorldSlot world = requireWorld(worldId);
        if (recording == null) {
            throw new NullPointerException("recording");
        }
        if (world.recording != null) {
            throw new IllegalStateException("world is already recording");
        }
        for (JointSlot joint : world.joints) {
            if (!world.revised && joint != null && joint.alive && (joint.extension != null
                    || joint.sphericalMotorInFrameA
                    || joint.type == b3_revoluteJoint && joint.revoluteMaxSpringTorque != Float.MAX_VALUE)) {
                throw new IllegalStateException("Recording 6.9 cannot store this joint configuration");
            }
        }
        recording.revised = world.revised;
        B3RecordingPort.prepareCapture(recording);
        byte[] snapshot = writeSupportedSnapshot(world, recording);
        world.recording = recording;
        B3RecordingPort.startEmptyWorld(recording, snapshot, b3GetLengthUnitsPerMeter(), worldId,
                getWorldStateHashForTest(worldId));
    }

    static synchronized void stopRecording(b3WorldId worldId) {
        WorldSlot world = requireWorld(worldId);
        if (world.recording == null) {
            return;
        }
        b3Recording recording = world.recording;
        world.recording = null;
        B3RecordingPort.stopWorld(recording, worldId);
    }

    static synchronized b3BodyId createBody(b3WorldId worldId, b3BodyDef def) {
        WorldSlot world = requireWorld(worldId);
        validateBodyDef(def);
        checkLocks(world, def.motionLocks);
        int index = b3AllocId(world.bodyIdPool);
        BodySlot previous = index < world.bodies.size() ? world.bodies.get(index) : null;
        int generation = previous == null ? 1 : (previous.generation + 1) & 0xFFFF;
        BodySlot body = new BodySlot(index, generation, world.index, def);
        body.nameId = addName(world, body.name);
        body.name = findName(world, body.nameId);
        if (index == world.bodies.size()) {
            world.bodies.add(body);
        } else {
            world.bodies.set(index, body);
        }
        if (body.enabled && body.type != b3_staticBody) {
            createIslandForBody(world, body);
        }
        b3BodyId id = new b3BodyId(index + 1, world.index, generation);
        if (world.recording != null) {
            B3RecordingPort.recordCreateBody(world.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized void destroyBody(b3BodyId bodyId) {
        BodySlot body = getBodyUnsafe(bodyId);
        if (body == null) {
            return;
        }
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordDestroyBody(world.recording, bodyId);
        }
        while (!body.jointIndices.isEmpty()) {
            destroyJointInternal(world, body.jointIndices.get(0), true);
        }
        while (!body.contactIndices.isEmpty()) {
            destroyContact(world, body.contactIndices.get(0), true);
        }
        removeBodyFromIsland(world, body);
        while (!body.shapeIndices.isEmpty()) {
            destroyShapeInternal(world, body, body.shapeIndices.get(0));
        }
        body.alive = false;
        body.awake = false;
        b3FreeId(world.bodyIdPool, body.index);
    }

    static synchronized boolean isBodyValid(b3BodyId bodyId) {
        return getBodyUnsafe(bodyId) != null;
    }

    static synchronized int getBodyType(b3BodyId bodyId) {
        return requireBody(bodyId).type;
    }

    static synchronized void setBodyType(b3BodyId bodyId, int type) {
        requireBodyType(type);
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetType(world.recording, bodyId, type);
        }
        if (body.type == type) {
            return;
        }
        while (!body.contactIndices.isEmpty()) {
            destroyContact(world, body.contactIndices.get(0));
        }
        for (int jointIndex : body.jointIndices) {
            unlinkJoint(world, world.joints.get(jointIndex));
        }
        removeBodyFromIsland(world, body);
        for (int shapeIndex : body.shapeIndices) {
            destroyShapeProxy(world, world.shapes.get(shapeIndex));
        }
        body.type = type;
        if (!body.enabled || type == b3_staticBody) {
            body.awake = false;
            body.linearVelocity.set(0.0f, 0.0f, 0.0f);
            body.angularVelocity.set(0.0f, 0.0f, 0.0f);
        } else {
            body.awake = true;
            body.sleepTime = 0.0f;
        }
        if (body.enabled) {
            if (body.type != b3_staticBody) {
                createIslandForBody(world, body);
            }
            for (int jointIndex : body.jointIndices) {
                linkJoint(world, world.joints.get(jointIndex));
            }
            for (int shapeIndex : body.shapeIndices) {
                createShapeProxy(world, body, world.shapes.get(shapeIndex), true);
            }
        }
        body.setIndex = !body.enabled ? B3_DISABLED_SET
                : body.type == b3_staticBody ? B3_STATIC_SET : B3_AWAKE_SET;
        updateBodyMass(world, body);
    }

    static synchronized void setBodyName(b3BodyId bodyId, String name) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetName(world.recording, bodyId, name);
        }
        body.nameId = addName(world, name);
        body.name = findName(world, body.nameId);
    }

    static synchronized String getBodyName(b3BodyId bodyId) {
        return requireBody(bodyId).name;
    }

    static synchronized void setBodyUserData(b3BodyId bodyId, Object userData) {
        requireBody(bodyId).userData = userData;
    }

    static synchronized Object getBodyUserData(b3BodyId bodyId) {
        return requireBody(bodyId).userData;
    }

    static synchronized b3Pos getBodyPosition(b3BodyId bodyId) {
        return requireBody(bodyId).position.copy();
    }

    static synchronized void getBodyPosition(b3BodyId bodyId, b3Pos output) {
        if (output == null) {
            throw new IllegalArgumentException("position output is required");
        }
        output.set(requireBody(bodyId).position);
    }

    static synchronized b3Quat getBodyRotation(b3BodyId bodyId) {
        return requireBody(bodyId).rotation.copy();
    }

    static synchronized void getBodyRotation(b3BodyId bodyId, b3Quat output) {
        if (output == null) {
            throw new IllegalArgumentException("rotation output is required");
        }
        b3Quat rotation = requireBody(bodyId).rotation;
        output.v.set(rotation.v);
        output.s = rotation.s;
    }

    static synchronized b3WorldTransform getBodyTransform(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        return new b3WorldTransform(body.position, body.rotation);
    }

    static synchronized void setBodyTransform(b3BodyId bodyId, b3Pos position, b3Quat rotation) {
        if (!b3IsValidPosition(position) || !b3IsValidQuat(rotation)) {
            throw new IllegalArgumentException("invalid body transform");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetTransform(world.recording, bodyId, position, rotation);
        }
        body.position = position.copy();
        body.rotation = rotation.copy();
        body.worldCenter = b3TransformWorldPoint(new b3WorldTransform(body.position, body.rotation),
                body.localCenter);
        body.worldInverseInertia = rotateBodyInverseInertia(body.rotation, body.localInverseInertia);
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            moveShapeProxyForBodyTransform(world, body, shape);
        }
    }

    static synchronized void setBodyTargetTransform(b3BodyId bodyId, b3WorldTransform target, float timeStep,
            boolean wake) {
        if (target == null || !b3IsValidWorldTransform(target)) {
            throw new IllegalArgumentException("invalid target transform");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetTargetTransform(world.recording, bodyId, target, timeStep, wake);
        }
        if (!body.enabled || body.type == b3_staticBody || timeStep <= 0.0f || !body.awake && !wake) {
            return;
        }
        b3Pos center1 = body.worldCenter;
        b3Pos center2 = b3TransformWorldPoint(target, body.localCenter);
        float invTimeStep = 1.0f / timeStep;
        b3Vec3 linearVelocity = b3MulSV(invTimeStep, b3Sub(center2, center1));
        b3Quat q1 = body.rotation;
        b3Quat q2 = target.q;
        if (b3DotQuat(q1, q2) < 0.0f) {
            q2 = b3NegateQuat(q2);
        }
        b3Quat dq = new b3Quat(b3Sub(q2.v, q1.v), q2.s - q1.s);
        b3Quat omega = b3MulQuat(dq, b3Conjugate(q1));
        b3Vec3 angularVelocity = b3MulSV(2.0f * invTimeStep, omega.v);
        if (!body.awake) {
            float maxVelocity = b3Length(linearVelocity) + b3Length(b3Mul(angularVelocity, body.maxExtent));
            if (maxVelocity < body.sleepThreshold) {
                return;
            }
            wakeConnected(world, body);
        }
        body.linearVelocity = linearVelocity;
        body.angularVelocity = angularVelocity;
    }

    static synchronized b3Vec3 getBodyLocalPoint(b3BodyId bodyId, b3Pos worldPoint) {
        return b3InvTransformWorldPoint(getBodyTransform(bodyId), worldPoint);
    }

    static synchronized b3Pos getBodyWorldPoint(b3BodyId bodyId, b3Vec3 localPoint) {
        return b3TransformWorldPoint(getBodyTransform(bodyId), localPoint);
    }

    static synchronized b3Vec3 getBodyLocalVector(b3BodyId bodyId, b3Vec3 worldVector) {
        return b3InvRotateVector(requireBody(bodyId).rotation, worldVector);
    }

    static synchronized b3Vec3 getBodyWorldVector(b3BodyId bodyId, b3Vec3 localVector) {
        return b3RotateVector(requireBody(bodyId).rotation, localVector);
    }

    static synchronized b3Vec3 getBodyLinearVelocity(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        return body.awake ? body.linearVelocity.copy() : new b3Vec3();
    }

    static synchronized void getBodyLinearVelocity(b3BodyId bodyId, b3Vec3 output) {
        if (output == null) {
            throw new IllegalArgumentException("linear velocity output is required");
        }
        BodySlot body = requireBody(bodyId);
        if (body.awake) {
            output.set(body.linearVelocity);
        } else {
            output.set(0, 0, 0);
        }
    }

    static synchronized b3Vec3 getBodyAngularVelocity(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        return body.awake ? body.angularVelocity.copy() : new b3Vec3();
    }

    static synchronized void getBodyAngularVelocity(b3BodyId bodyId, b3Vec3 output) {
        if (output == null) {
            throw new IllegalArgumentException("angular velocity output is required");
        }
        BodySlot body = requireBody(bodyId);
        if (body.awake) {
            output.set(body.angularVelocity);
        } else {
            output.set(0, 0, 0);
        }
    }

    static synchronized void setBodyLinearVelocity(b3BodyId bodyId, b3Vec3 velocity) {
        if (!b3IsValidVec3(velocity)) {
            throw new IllegalArgumentException("invalid linear velocity");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetLinearVelocity(world.recording, bodyId, velocity);
        }
        if (body.type == b3_staticBody || !body.enabled) {
            return;
        }
        if (b3LengthSquared(velocity) > 0.0f) {
            wakeConnected(world, body);
        }
        if (body.awake) {
            body.linearVelocity = velocity.copy();
        }
    }

    static synchronized void setBodyAngularVelocity(b3BodyId bodyId, b3Vec3 velocity) {
        if (!b3IsValidVec3(velocity)) {
            throw new IllegalArgumentException("invalid angular velocity");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetAngularVelocity(world.recording, bodyId, velocity);
        }
        if (body.type == b3_staticBody || !body.enabled) {
            return;
        }
        b3Vec3 locked = velocity.copy();
        if (body.motionLocks.angularX) {
            locked.x = 0.0f;
        }
        if (body.motionLocks.angularY) {
            locked.y = 0.0f;
        }
        if (body.motionLocks.angularZ) {
            locked.z = 0.0f;
        }
        if (b3LengthSquared(locked) > 0.0f) {
            wakeConnected(world, body);
        }
        if (body.awake) {
            body.angularVelocity = locked;
        }
    }

    static synchronized b3Vec3 getBodyLocalPointVelocity(b3BodyId id, b3Vec3 localPoint) {
        BodySlot b = requireBody(id);
        b3Pos p = b3TransformWorldPoint(new b3WorldTransform(b.position, b.rotation), localPoint);
        return b3Add(getBodyLinearVelocity(id), b3Cross(getBodyAngularVelocity(id), b3Sub(p, b.worldCenter)));
    }

    static synchronized b3Vec3 getBodyWorldPointVelocity(b3BodyId id, b3Pos point) {
        BodySlot b = requireBody(id);
        return b3Add(getBodyLinearVelocity(id),
                b3Cross(getBodyAngularVelocity(id), b3Sub(point, b.worldCenter)));
    }

    static synchronized void applyBodyForce(b3BodyId id, b3Vec3 force, b3Pos point, boolean wake) {
        if (!b3IsValidVec3(force) || !b3IsValidPosition(point)) {
            throw new IllegalArgumentException("invalid force");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyForce(world.recording, id, force, point, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.force = b3Add(b.force, force);
            b.torque = b3Add(b.torque, b3Cross(b3Sub(point, b.worldCenter), force));
        }
    }

    static synchronized void applyBodyForceToCenter(b3BodyId id, b3Vec3 force, boolean wake) {
        if (!b3IsValidVec3(force)) {
            throw new IllegalArgumentException("invalid force");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyForceToCenter(world.recording, id, force, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.force.x += force.x;
            b.force.y += force.y;
            b.force.z += force.z;
        }
    }

    static synchronized void applyBodyTorque(b3BodyId id, b3Vec3 torque, boolean wake) {
        if (!b3IsValidVec3(torque)) {
            throw new IllegalArgumentException("invalid torque");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyTorque(world.recording, id, torque, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.torque.x += torque.x;
            b.torque.y += torque.y;
            b.torque.z += torque.z;
        }
    }

    static synchronized void applyBodyLinearImpulse(b3BodyId id, b3Vec3 impulse, b3Pos point, boolean wake) {
        if (!b3IsValidVec3(impulse) || !b3IsValidPosition(point)) {
            throw new IllegalArgumentException("invalid impulse");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyLinearImpulse(world.recording, id, impulse, point, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.linearVelocity = b3MulAdd(b.linearVelocity, b.inverseMass, impulse);
            clampBodyLinearVelocity(world, b);
            b.angularVelocity = b3Add(b.angularVelocity,
                    b3MulMV(b.worldInverseInertia, b3Cross(b3Sub(point, b.worldCenter), impulse)));
        }
    }

    static synchronized void applyBodyLinearImpulseToCenter(b3BodyId id, b3Vec3 impulse, boolean wake) {
        if (!b3IsValidVec3(impulse)) {
            throw new IllegalArgumentException("invalid impulse");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyLinearImpulseToCenter(world.recording, id, impulse, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.linearVelocity = b3MulAdd(b.linearVelocity, b.inverseMass, impulse);
            clampBodyLinearVelocity(world, b);
        }
    }

    static synchronized void applyBodyAngularImpulse(b3BodyId id, b3Vec3 impulse, boolean wake) {
        if (!b3IsValidVec3(impulse)) {
            throw new IllegalArgumentException("invalid impulse");
        }
        BodySlot b = requireBody(id);
        WorldSlot world = WORLDS.get(b.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyAngularImpulse(world.recording, id, impulse, wake);
        }
        wakeBody(b, wake);
        if (b.awake) {
            b.angularVelocity = b3Add(b.angularVelocity, b3MulMV(b.worldInverseInertia, impulse));
        }
    }

    private static void wakeBody(BodySlot b, boolean wake) {
        if (wake && b.enabled && b.type != b3_staticBody) {
            wakeConnected(WORLDS.get(b.worldIndex), b);
        }
    }

    private static void wakeConnected(WorldSlot world, BodySlot start) {
        if (start.setIndex >= B3_FIRST_SLEEPING_SET) {
            wakeSolverSet(world, start.setIndex);
        }
        for (BodySlot body : connectedBodies(world, start)) {
            body.awake = true;
            body.setIndex = B3_AWAKE_SET;
            body.sleepTime = 0.0f;
        }
    }

    private static void sleepConnected(WorldSlot world, BodySlot start) {
        java.util.ArrayList<BodySlot> bodies = connectedBodies(world, start);
        if (bodies.isEmpty()) {
            return;
        }
        IslandSlot island = world.islands.get(bodies.get(0).islandId);
        if (island.constraintRemoveCount > 0 && island.bodies.size() > 1) {
            return;
        }
        if (world.splitIslandId == island.id) {
            world.splitIslandId = B3_NULL_INDEX;
        }
        int setIndex = island.setIndex >= B3_FIRST_SLEEPING_SET ? island.setIndex : allocateSolverSet(world);
        moveIslandToSet(world, island, setIndex);
        for (BodySlot body : bodies) {
            body.awake = false;
            body.setIndex = setIndex;
            body.linearVelocity.set(0, 0, 0);
            body.angularVelocity.set(0, 0, 0);
        }
        for (int contactId : island.contacts) {
            ContactSlot contact = world.contacts.get(contactId);
            removeContactFromGraph(world, contact);
            contact.setIndex = setIndex;
        }
        for (int jointId : island.joints) {
            JointSlot joint = world.joints.get(jointId);
            removeJointFromGraph(world, joint);
            joint.setIndex = setIndex;
        }
    }

    private static java.util.ArrayList<BodySlot> connectedBodies(WorldSlot world, BodySlot start) {
        java.util.ArrayList<BodySlot> result = new java.util.ArrayList<>();
        if (start == null || !start.alive || !start.enabled || start.type == b3_staticBody) {
            return result;
        }
        if (start.islandId == B3_NULL_INDEX) {
            createIslandForBody(world, start);
        }
        IslandSlot island = world.islands.get(start.islandId);
        if (island == null || !island.alive) {
            result.add(start);
            return result;
        }
        for (int bodyId : island.bodies) {
            BodySlot body = world.bodies.get(bodyId);
            if (body.alive && body.enabled) {
                result.add(body);
            }
        }
        return result;
    }

    private static int allocateSolverSet(WorldSlot world) {
        int id = b3AllocId(world.solverSetIdPool);
        SolverSetSlot set;
        if (id == world.solverSets.size()) {
            set = new SolverSetSlot(id);
            world.solverSets.add(set);
        } else {
            set = world.solverSets.get(id);
            set.clear();
        }
        set.active = true;
        return id;
    }

    private static void destroySolverSet(WorldSlot world, int setIndex) {
        if (setIndex < B3_FIRST_SLEEPING_SET) {
            return;
        }
        SolverSetSlot set = world.solverSets.get(setIndex);
        if (!set.active) {
            return;
        }
        set.clear();
        b3FreeId(world.solverSetIdPool, setIndex);
    }

    private static boolean solverSetHasLiveIsland(WorldSlot world, int setIndex) {
        for (IslandSlot island : world.islands) {
            if (island != null && island.alive && island.setIndex == setIndex) {
                return true;
            }
        }
        return false;
    }

    private static void wakeSolverSet(WorldSlot world, int setIndex) {
        if (setIndex < B3_FIRST_SLEEPING_SET) {
            return;
        }
        SolverSetSlot sleeping = world.solverSets.get(setIndex);
        for (BodySlot body : world.bodies) {
            if (body != null && body.alive && body.setIndex == setIndex) {
                body.awake = true;
                body.setIndex = B3_AWAKE_SET;
                body.sleepTime = 0;
            }
        }
        for (ContactSlot contact : world.contacts) {
            if (contact != null && contact.alive && contact.setIndex == setIndex) {
                contact.setIndex = B3_AWAKE_SET;
            }
        }
        for (JointSlot joint : world.joints) {
            if (joint != null && joint.alive && joint.setIndex == setIndex) {
                joint.setIndex = B3_AWAKE_SET;
            }
        }
        SnapshotGraph graph = existingConstraintGraph(world);
        // Sleeping contact indices are stored in island order. Native reinserts all contacts
        // before joints, assigning fresh colors against the bodies that are already awake.
        for (int islandId : sleeping.islands) {
            for (int contactId : world.islands.get(islandId).contacts) {
                ContactSlot contact = world.contacts.get(contactId);
                if (contact.graphColor != B3_NULL_INDEX) {
                    continue;
                }
                contact.graphOrder = world.nextGraphOrder++;
                BodySlot a = world.bodies.get(world.shapes.get(contact.shapeA).bodyIndex);
                BodySlot b = world.bodies.get(world.shapes.get(contact.shapeB).bodyIndex);
                addSnapshotConstraint(world, graph,
                        new SnapshotConstraintRef(false, contactId, contact.graphOrder),
                        assignSnapshotColor(graph, a, b));
            }
        }
        for (int islandId : sleeping.islands) {
            for (int jointId : world.islands.get(islandId).joints) {
                JointSlot joint = world.joints.get(jointId);
                if (joint.graphColor != B3_NULL_INDEX) {
                    continue;
                }
                joint.graphOrder = world.nextGraphOrder++;
                addSnapshotConstraint(world, graph,
                        new SnapshotConstraintRef(true, jointId, joint.graphOrder),
                        assignSnapshotColor(graph, world.bodies.get(joint.bodyA),
                                world.bodies.get(joint.bodyB)));
            }
        }
        for (int islandId : sleeping.islands) {
            IslandSlot island = world.islands.get(islandId);
            island.setIndex = B3_AWAKE_SET;
            appendIslandToSet(world.solverSets.get(B3_AWAKE_SET), island);
        }
        destroySolverSet(world, setIndex);
    }

    private static int mergeSolverSets(WorldSlot world, int setA, int setB) {
        if (setA == setB) {
            return setA;
        }
        int countA = 0;
        int countB = 0;
        for (BodySlot body : world.bodies) {
            if (body != null && body.alive) {
                if (body.setIndex == setA) {
                    countA++;
                } else if (body.setIndex == setB) {
                    countB++;
                }
            }
        }
        int big = countA >= countB ? setA : setB;
        int small = big == setA ? setB : setA;
        for (BodySlot body : world.bodies) {
            if (body != null && body.alive && body.setIndex == small) {
                body.setIndex = big;
            }
        }
        for (ContactSlot contact : world.contacts) {
            if (contact != null && contact.alive && contact.setIndex == small) {
                contact.setIndex = big;
            }
        }
        for (JointSlot joint : world.joints) {
            if (joint != null && joint.alive && joint.setIndex == small) {
                joint.setIndex = big;
            }
        }
        for (int islandId : world.solverSets.get(small).islands) {
            IslandSlot island = world.islands.get(islandId);
            island.setIndex = big;
            appendIslandToSet(world.solverSets.get(big), island);
        }
        destroySolverSet(world, small);
        return big;
    }

    private static void appendIslandToSet(SolverSetSlot set, IslandSlot island) {
        island.localIndex = set.islands.size();
        set.islands.add(island.id);
    }

    private static void removeIslandFromSet(WorldSlot world, IslandSlot island) {
        SolverSetSlot set = world.solverSets.get(island.setIndex);
        int localIndex = island.localIndex;
        int lastIndex = --set.islands.size;
        int moved = set.islands.values[lastIndex];
        set.islands.values[localIndex] = moved;
        if (localIndex < lastIndex) {
            world.islands.get(moved).localIndex = localIndex;
        }
        island.localIndex = B3_NULL_INDEX;
    }

    private static void moveIslandToSet(WorldSlot world, IslandSlot island, int target) {
        if (island.setIndex == target) {
            return;
        }
        removeIslandFromSet(world, island);
        island.setIndex = target;
        appendIslandToSet(world.solverSets.get(target), island);
    }

    private static IslandSlot createIslandForBody(WorldSlot world, BodySlot body) {
        int setIndex;
        if (body.awake) {
            setIndex = B3_AWAKE_SET;
        } else if (body.setIndex >= B3_FIRST_SLEEPING_SET && body.setIndex < world.solverSets.size()
                && world.solverSets.get(body.setIndex).active) {
            setIndex = body.setIndex;
        } else {
            setIndex = allocateSolverSet(world);
        }
        int id = b3AllocId(world.islandIdPool);
        IslandSlot island = new IslandSlot(id, setIndex);
        if (id == world.islands.size()) {
            world.islands.add(island);
        } else {
            world.islands.set(id, island);
        }
        body.islandId = id;
        body.islandIndex = 0;
        body.setIndex = setIndex;
        island.bodies.add(body.index);
        appendIslandToSet(world.solverSets.get(setIndex), island);
        return island;
    }

    private static void destroyIsland(WorldSlot world, IslandSlot island) {
        int setIndex = island.setIndex;
        removeIslandFromSet(world, island);
        if (world.splitIslandId == island.id) {
            world.splitIslandId = B3_NULL_INDEX;
        }
        island.alive = false;
        island.setIndex = B3_NULL_INDEX;
        island.localIndex = B3_NULL_INDEX;
        island.bodies.clear();
        island.contacts.clear();
        island.joints.clear();
        b3FreeId(world.islandIdPool, island.id);
        if (setIndex >= B3_FIRST_SLEEPING_SET && !solverSetHasLiveIsland(world, setIndex)) {
            destroySolverSet(world, setIndex);
        }
    }

    private static int mergeIslands(WorldSlot world, int idA, int idB) {
        if (idA == idB) {
            return idA;
        }
        if (idA == B3_NULL_INDEX) {
            return idB;
        }
        if (idB == B3_NULL_INDEX) {
            return idA;
        }
        IslandSlot a = world.islands.get(idA);
        IslandSlot b = world.islands.get(idB);
        if (a.setIndex != b.setIndex) {
            if (a.setIndex == B3_AWAKE_SET) {
                wakeSolverSet(world, b.setIndex);
            } else if (b.setIndex == B3_AWAKE_SET) {
                wakeSolverSet(world, a.setIndex);
            } else {
                mergeSolverSets(world, a.setIndex, b.setIndex);
            }
        }
        a = world.islands.get(idA);
        b = world.islands.get(idB);
        IslandSlot big = a.bodies.size() >= b.bodies.size() ? a : b;
        IslandSlot small = big == a ? b : a;
        for (int bodyId : small.bodies) {
            BodySlot body = world.bodies.get(bodyId);
            body.islandId = big.id;
            body.islandIndex = big.bodies.size();
            big.bodies.add(bodyId);
        }
        for (int contactId : small.contacts) {
            ContactSlot contact = world.contacts.get(contactId);
            contact.islandId = big.id;
            contact.islandIndex = big.contacts.size();
            big.contacts.add(contactId);
        }
        for (int jointId : small.joints) {
            JointSlot joint = world.joints.get(jointId);
            joint.islandId = big.id;
            joint.islandIndex = big.joints.size();
            big.joints.add(jointId);
        }
        big.setIndex = small.setIndex;
        big.constraintRemoveCount += small.constraintRemoveCount;
        destroyIsland(world, small);
        return big.id;
    }

    private static void linkContact(WorldSlot world, ContactSlot contact) {
        if (contact.islandId != B3_NULL_INDEX) {
            return;
        }
        ShapeSlot sa = world.shapes.get(contact.shapeA);
        ShapeSlot sb = world.shapes.get(contact.shapeB);
        BodySlot a = world.bodies.get(sa.bodyIndex);
        BodySlot b = world.bodies.get(sb.bodyIndex);
        if (a.type != b3_staticBody && a.islandId == B3_NULL_INDEX) {
            createIslandForBody(world, a);
        }
        if (b.type != b3_staticBody && b.islandId == B3_NULL_INDEX) {
            createIslandForBody(world, b);
        }
        int id = mergeIslands(world, a.islandId, b.islandId);
        IslandSlot island = world.islands.get(id);
        contact.islandId = id;
        contact.islandIndex = island.contacts.size();
        contact.setIndex = island.setIndex;
        island.contacts.add(contact.index);
        contact.graphOrder = world.nextGraphOrder++;
        if (world.stepIndex > 0) {
            assignNewContactGraphColor(world, contact);
        }
    }

    private static void linkJoint(WorldSlot world, JointSlot joint) {
        if (joint.islandId != B3_NULL_INDEX) {
            return;
        }
        BodySlot a = world.bodies.get(joint.bodyA);
        BodySlot b = world.bodies.get(joint.bodyB);
        if (!a.enabled || !b.enabled) {
            return;
        }
        if (a.type != b3_staticBody && a.islandId == B3_NULL_INDEX) {
            createIslandForBody(world, a);
        }
        if (b.type != b3_staticBody && b.islandId == B3_NULL_INDEX) {
            createIslandForBody(world, b);
        }
        int id = mergeIslands(world, a.islandId, b.islandId);
        if (id == B3_NULL_INDEX) {
            return;
        }
        IslandSlot island = world.islands.get(id);
        joint.islandId = id;
        joint.islandIndex = island.joints.size();
        island.joints.add(joint.index);
        if ((a.type == b3_dynamicBody && a.awake) || (b.type == b3_dynamicBody && b.awake)) {
            joint.graphOrder = world.nextGraphOrder++;
        }
    }

    private static int removeSwap(java.util.ArrayList<Integer> list, int index) {
        int last = list.size() - 1;
        int moved = list.get(last);
        list.set(index, moved);
        list.remove(last);
        return index < last ? moved : B3_NULL_INDEX;
    }

    private static boolean convexGraphContact(WorldSlot world, ContactSlot contact) {
        ShapeSlot a = world.shapes.get(contact.shapeA);
        ShapeSlot b = world.shapes.get(contact.shapeB);
        return isConvex(b) && (isConvex(a) || a.type == b3_compoundShape
                && b3GetCompoundChild(a.compound, contact.childIndex).type != b3_meshShape);
    }

    private static void removeContactFromGraph(WorldSlot world, ContactSlot contact) {
        int color = contact.graphColor;
        if (color == B3_NULL_INDEX) {
            return;
        }
        boolean convex = color < B3_GRAPH_COLOR_COUNT - 1 && convexGraphContact(world, contact);
        ContactSlot last = contact;
        for (ContactSlot candidate : world.contacts) {
            if (candidate == null || !candidate.alive || candidate.graphColor != color) {
                continue;
            }
            if (color < B3_GRAPH_COLOR_COUNT - 1 && convexGraphContact(world, candidate) != convex) {
                continue;
            }
            if (candidate.graphOrder > last.graphOrder) {
                last = candidate;
            }
        }
        // Native graph arrays use remove-swap independently for each color and contact kind.
        last.graphOrder = contact.graphOrder;
        contact.graphOrder = B3_NULL_INDEX;
        contact.graphColor = B3_NULL_INDEX;
    }

    private static void unlinkContact(WorldSlot world, ContactSlot contact) {
        removeContactFromGraph(world, contact);
        if (contact.islandId == B3_NULL_INDEX) {
            return;
        }
        IslandSlot island = world.islands.get(contact.islandId);
        int moved = removeSwap(island.contacts, contact.islandIndex);
        if (moved != B3_NULL_INDEX) {
            world.contacts.get(moved).islandIndex = contact.islandIndex;
        }
        contact.islandId = contact.islandIndex = B3_NULL_INDEX;
        contact.graphOrder = B3_NULL_INDEX;
        contact.graphColor = B3_NULL_INDEX;
        island.constraintRemoveCount++;
    }

    private static void removeJointFromGraph(WorldSlot world, JointSlot joint) {
        if (joint.graphColor == B3_NULL_INDEX) {
            return;
        }
        JointSlot last = joint;
        for (JointSlot candidate : world.joints) {
            if (candidate != null && candidate.alive
                    && candidate.graphColor == joint.graphColor && candidate.graphOrder > last.graphOrder) {
                last = candidate;
            }
        }
        last.graphOrder = joint.graphOrder;
        joint.graphOrder = B3_NULL_INDEX;
        joint.graphColor = B3_NULL_INDEX;
    }

    private static void unlinkJoint(WorldSlot world, JointSlot joint) {
        removeJointFromGraph(world, joint);
        if (joint.islandId == B3_NULL_INDEX) {
            return;
        }
        IslandSlot island = world.islands.get(joint.islandId);
        int moved = removeSwap(island.joints, joint.islandIndex);
        if (moved != B3_NULL_INDEX) {
            world.joints.get(moved).islandIndex = joint.islandIndex;
        }
        joint.islandId = joint.islandIndex = B3_NULL_INDEX;
        joint.graphOrder = B3_NULL_INDEX;
        joint.graphColor = B3_NULL_INDEX;
        island.constraintRemoveCount++;
    }

    private static void removeBodyFromIsland(WorldSlot world, BodySlot body) {
        if (body.islandId == B3_NULL_INDEX) {
            return;
        }
        IslandSlot island = world.islands.get(body.islandId);
        int moved = removeSwap(island.bodies, body.islandIndex);
        if (moved != B3_NULL_INDEX) {
            world.bodies.get(moved).islandIndex = body.islandIndex;
        }
        body.islandId = body.islandIndex = B3_NULL_INDEX;
        if (island.bodies.isEmpty()) {
            destroyIsland(world, island);
        } else {
            island.constraintRemoveCount++;
        }
    }

    private static int islandFind(int[] parents, int node) {
        while (parents[node] != node) {
            parents[node] = parents[parents[node]];
            node = parents[node];
        }
        return node;
    }

    private static void islandUnion(int[] parents, int[] ranks, int a, int b) {
        int ra = islandFind(parents, a);
        int rb = islandFind(parents, b);
        if (ra == rb) {
            return;
        }
        if (ranks[ra] < ranks[rb]) {
            parents[ra] = rb;
        } else if (ranks[ra] > ranks[rb]) {
            parents[rb] = ra;
        } else {
            parents[rb] = ra;
            ranks[ra]++;
        }
    }

    private static Object startPendingIslandSplit(WorldSlot world) {
        int islandId = world.splitIslandId;
        if (islandId < 0 || islandId >= world.islands.size()) {
            world.splitIslandId = B3_NULL_INDEX;
            return null;
        }
        IslandSlot island = world.islands.get(islandId);
        if (island == null || !island.alive || island.constraintRemoveCount <= 0) {
            world.splitIslandId = B3_NULL_INDEX;
            return null;
        }
        SplitIslandTaskContext context = new SplitIslandTaskContext(world, islandId);
        if (world.stagedStep != null) {
            world.stagedStep.add(B3.b3_taskIslandSplit, B3WorldPort::runSplitIslandTask, context);
            return null;
        }
        if (world.taskCount < B3_MAX_TASKS) {
            Object handle = world.enqueueTask.invoke(B3WorldPort::runSplitIslandTask, context,
                    world.userTaskContext, "split");
            world.taskCount++;
            return handle;
        }
        runSplitIslandTask(context);
        return null;
    }

    private static void runSplitIslandTask(Object taskContext) {
        SplitIslandTaskContext context = (SplitIslandTaskContext) taskContext;
        long ticks = b3GetTicks();
        try {
            WorldSlot world = context.world;
            if (context.islandId >= 0 && context.islandId < world.islands.size()) {
                IslandSlot island = world.islands.get(context.islandId);
                if (island != null && island.alive && island.constraintRemoveCount > 0) {
                    splitIsland(world, island);
                }
            }
        } finally {
            if (context.world.splitIslandId == context.islandId) {
                context.world.splitIslandId = B3_NULL_INDEX;
            }
            context.world.splitIslandMilliseconds += b3GetMilliseconds(ticks);
        }
    }

    private static void splitIsland(WorldSlot world, IslandSlot base) {
        int n = base.bodies.size();
        if (n <= 1) {
            base.constraintRemoveCount = 0;
            return;
        }
        int[] parents = new int[n];
        int[] ranks = new int[n];
        java.util.HashMap<Integer, Integer> local = new java.util.HashMap<>();
        for (int i = 0; i < n; ++i) {
            parents[i] = i;
            local.put(base.bodies.get(i), i);
        }
        for (int contactId : base.contacts) {
            ContactSlot c = world.contacts.get(contactId);
            ShapeSlot sa = world.shapes.get(c.shapeA);
            ShapeSlot sb = world.shapes.get(c.shapeB);
            Integer a = local.get(sa.bodyIndex);
            Integer b = local.get(sb.bodyIndex);
            if (a != null && b != null) {
                islandUnion(parents, ranks, a, b);
            }
        }
        for (int jointId : base.joints) {
            JointSlot j = world.joints.get(jointId);
            Integer a = local.get(j.bodyA);
            Integer b = local.get(j.bodyB);
            if (a != null && b != null) {
                islandUnion(parents, ranks, a, b);
            }
        }
        java.util.LinkedHashMap<Integer, java.util.ArrayList<Integer>> components =
                new java.util.LinkedHashMap<>();
        for (int i = 0; i < n; ++i) {
            components.computeIfAbsent(islandFind(parents, i), (Integer k) -> new java.util.ArrayList<>())
                    .add(base.bodies.get(i));
        }
        if (components.size() == 1) {
            base.constraintRemoveCount = 0;
            return;
        }
        java.util.ArrayList<Integer> contacts = new java.util.ArrayList<>(base.contacts);
        java.util.ArrayList<Integer> joints = new java.util.ArrayList<>(base.joints);
        java.util.ArrayList<Integer> bodies = new java.util.ArrayList<>(base.bodies);
        for (int bodyId : bodies) {
            BodySlot body = world.bodies.get(bodyId);
            body.islandId = body.islandIndex = B3_NULL_INDEX;
        }
        for (java.util.ArrayList<Integer> ids : components.values()) {
            BodySlot first = world.bodies.get(ids.get(0));
            IslandSlot island = createIslandForBody(world, first);
            for (int i = 1; i < ids.size(); ++i) {
                BodySlot body = world.bodies.get(ids.get(i));
                body.islandId = island.id;
                body.islandIndex = island.bodies.size();
                island.bodies.add(body.index);
            }
        }
        for (int contactId : contacts) {
            ContactSlot c = world.contacts.get(contactId);
            ShapeSlot sa = world.shapes.get(c.shapeA);
            ShapeSlot sb = world.shapes.get(c.shapeB);
            BodySlot a = world.bodies.get(sa.bodyIndex);
            BodySlot b = world.bodies.get(sb.bodyIndex);
            int id = a.islandId != B3_NULL_INDEX ? a.islandId : b.islandId;
            IslandSlot island = world.islands.get(id);
            c.islandId = id;
            c.islandIndex = island.contacts.size();
            island.contacts.add(contactId);
        }
        for (int jointId : joints) {
            JointSlot j = world.joints.get(jointId);
            BodySlot a = world.bodies.get(j.bodyA);
            BodySlot b = world.bodies.get(j.bodyB);
            int id = a.islandId != B3_NULL_INDEX ? a.islandId : b.islandId;
            IslandSlot island = world.islands.get(id);
            j.islandId = id;
            j.islandIndex = island.joints.size();
            island.joints.add(jointId);
        }
        destroyIsland(world, base);
    }

    /**
     * Rebuilds the dense membership views used by the solver sets. The island graph is
     * persistent; these arrays are its cache-friendly, upstream-shaped storage view.
     */
    private static void rebuildSolverSets(WorldSlot world) {
        for (int setIndex = B3_FIRST_SLEEPING_SET; setIndex < world.solverSets.size(); ++setIndex) {
            SolverSetSlot set = world.solverSets.get(setIndex);
            if (set.active && !solverSetHasLiveIsland(world, setIndex)) {
                destroySolverSet(world, setIndex);
            }
        }

        // Normalize set ownership from the authoritative body awake state.
        for (IslandSlot island : world.islands) {
            if (island == null || !island.alive) {
                continue;
            }
            boolean awake = false;
            for (int bodyId : island.bodies) {
                BodySlot body = world.bodies.get(bodyId);
                if (body.alive && body.enabled && body.awake) {
                    awake = true;
                    break;
                }
            }
            if (awake && island.setIndex >= B3_FIRST_SLEEPING_SET) {
                wakeSolverSet(world, island.setIndex);
            } else if (!awake && island.setIndex == B3_AWAKE_SET) {
                int sleepingSet = allocateSolverSet(world);
                moveIslandToSet(world, island, sleepingSet);
                for (int bodyId : island.bodies) {
                    world.bodies.get(bodyId).setIndex = sleepingSet;
                }
                for (int contactId : island.contacts) {
                    world.contacts.get(contactId).setIndex = sleepingSet;
                }
                for (int jointId : island.joints) {
                    world.joints.get(jointId).setIndex = sleepingSet;
                }
            }
        }

        for (SolverSetSlot set : world.solverSets) {
            set.beginMembership();
        }
        world.solverSets.get(B3_STATIC_SET).active = true;
        world.solverSets.get(B3_DISABLED_SET).active = true;
        world.solverSets.get(B3_AWAKE_SET).active = true;

        for (IslandSlot island : world.islands) {
            if (island == null || !island.alive) {
                continue;
            }
            SolverSetSlot set = world.solverSets.get(island.setIndex);
            set.active = true;
            if (island.localIndex < 0 || island.localIndex >= set.islands.size()
                    || set.islands.values[island.localIndex] != island.id) {
                throw new IllegalStateException("island solver-set membership is inconsistent");
            }
        }

        for (BodySlot body : world.bodies) {
            if (body == null || !body.alive) {
                continue;
            }
            if (!body.enabled) {
                body.setIndex = B3_DISABLED_SET;
            } else if (body.type == b3_staticBody) {
                body.setIndex = B3_STATIC_SET;
            } else if (body.islandId != B3_NULL_INDEX) {
                body.setIndex = world.islands.get(body.islandId).setIndex;
            } else {
                body.setIndex = body.awake ? B3_AWAKE_SET : B3_DISABLED_SET;
            }
            body.localIndex = B3_NULL_INDEX;
        }

        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive) {
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            if (!bodyA.enabled || !bodyB.enabled) {
                contact.setIndex = B3_DISABLED_SET;
            } else if (contact.touching && contact.islandId != B3_NULL_INDEX) {
                contact.setIndex = world.islands.get(contact.islandId).setIndex;
            } else if (bodyA.setIndex == B3_AWAKE_SET || bodyB.setIndex == B3_AWAKE_SET) {
                contact.setIndex = B3_AWAKE_SET;
            } else {
                // As upstream, non-touching contacts between sleeping bodies are disabled.
                contact.setIndex = B3_DISABLED_SET;
            }
            contact.localIndex = B3_NULL_INDEX;
        }

        for (JointSlot joint : world.joints) {
            if (joint == null || !joint.alive) {
                continue;
            }
            BodySlot bodyA = world.bodies.get(joint.bodyA);
            BodySlot bodyB = world.bodies.get(joint.bodyB);
            if (!bodyA.enabled || !bodyB.enabled) {
                joint.setIndex = B3_DISABLED_SET;
            } else if (bodyA.type != b3_dynamicBody && bodyB.type != b3_dynamicBody) {
                joint.setIndex = B3_STATIC_SET;
            } else if (joint.islandId != B3_NULL_INDEX) {
                joint.setIndex = world.islands.get(joint.islandId).setIndex;
            } else if (bodyA.setIndex == B3_AWAKE_SET || bodyB.setIndex == B3_AWAKE_SET) {
                joint.setIndex = B3_AWAKE_SET;
            } else {
                joint.setIndex = b3MaxInt(bodyA.setIndex, bodyB.setIndex);
            }
            joint.localIndex = B3_NULL_INDEX;
        }
        for (SolverSetSlot set : world.solverSets) {
            for (int id : set.previousBodies) {
                BodySlot body = world.bodies.get(id);
                if (body.alive && body.setIndex == set.setIndex && body.localIndex == B3_NULL_INDEX) {
                    body.localIndex = set.bodies.size();
                    set.bodies.add(id);
                }
            }
            for (int id : set.previousContacts) {
                ContactSlot contact = world.contacts.get(id);
                if (contact.alive && contact.setIndex == set.setIndex
                        && contact.localIndex == B3_NULL_INDEX) {
                    contact.localIndex = set.contacts.size();
                    set.contacts.add(id);
                }
            }
            for (int id : set.previousJoints) {
                JointSlot joint = world.joints.get(id);
                if (joint.alive && joint.setIndex == set.setIndex && joint.localIndex == B3_NULL_INDEX) {
                    joint.localIndex = set.joints.size();
                    set.joints.add(id);
                }
            }
        }
        for (BodySlot body : world.bodies) {
            if (body.alive && body.localIndex == B3_NULL_INDEX) {
                SolverSetSlot set = world.solverSets.get(body.setIndex);
                body.localIndex = set.bodies.size();
                set.bodies.add(body.index);
            }
        }
        for (ContactSlot contact : world.contacts) {
            if (contact.alive && contact.localIndex == B3_NULL_INDEX) {
                SolverSetSlot set = world.solverSets.get(contact.setIndex);
                contact.localIndex = set.contacts.size();
                set.contacts.add(contact.index);
            }
        }
        for (JointSlot joint : world.joints) {
            if (joint.alive && joint.localIndex == B3_NULL_INDEX) {
                SolverSetSlot set = world.solverSets.get(joint.setIndex);
                joint.localIndex = set.joints.size();
                set.joints.add(joint.index);
            }
        }
        int local = 0;
        for (int id : world.solverSets.get(B3_AWAKE_SET).contacts) {
            ContactSlot contact = world.contacts.get(id);
            if (!contact.touching) {
                contact.localIndex = local++;
            }
        }
    }

    private static void clampBodyLinearVelocity(WorldSlot w, BodySlot b) {
        float max = w.maximumLinearSpeed;
        if (b3LengthSquared(b.linearVelocity) > max * max) {
            b.linearVelocity = b3MulSV(max, b3Normalize(b.linearVelocity));
        }
    }

    static synchronized float getBodyMass(b3BodyId bodyId) {
        return requireBody(bodyId).mass;
    }

    static synchronized float getBodyInverseMass(b3BodyId bodyId) {
        return requireBody(bodyId).inverseMass;
    }

    static synchronized b3Matrix3 getBodyLocalInertia(b3BodyId bodyId) {
        return requireBody(bodyId).inertia.copy();
    }

    static synchronized b3Matrix3 getBodyWorldInverseInertia(b3BodyId bodyId) {
        return requireBody(bodyId).worldInverseInertia.copy();
    }

    static synchronized b3Vec3 getBodyLocalCenter(b3BodyId bodyId) {
        return requireBody(bodyId).localCenter.copy();
    }

    static synchronized b3Pos getBodyWorldCenter(b3BodyId bodyId) {
        return requireBody(bodyId).worldCenter.copy();
    }

    static synchronized void setBodyMassData(b3BodyId bodyId, b3MassData data) {
        if (data == null || !b3IsValidFloat(data.mass) || data.mass < 0.0f
                || !b3IsValidVec3(data.center) || !b3IsValidMatrix3(data.inertia)) {
            throw new IllegalArgumentException("invalid mass data");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetMassData(world.recording, bodyId, data);
        }
        body.dirtyMass = false;
        b3Pos oldWorldCenter = body.worldCenter.copy();
        body.mass = data.mass;
        body.inverseMass = data.mass > 0.0f ? 1.0f / data.mass : 0.0f;
        body.localCenter = data.center.copy();
        body.inertia = data.inertia.copy();
        body.worldCenter = b3TransformWorldPoint(new b3WorldTransform(body.position, body.rotation),
                body.localCenter);
        if (body.awake) {
            body.linearVelocity = b3Add(body.linearVelocity,
                    b3Cross(body.angularVelocity, b3Sub(body.worldCenter, oldWorldCenter)));
        }
        float determinant = b3Det(data.inertia);
        if (determinant > 0.0f) {
            body.localInverseInertia = b3InvertT(data.inertia);
            body.worldInverseInertia = rotateBodyInverseInertia(body.rotation, body.localInverseInertia);
        } else {
            body.localInverseInertia = new b3Matrix3();
            body.worldInverseInertia = new b3Matrix3();
        }
        if (body.motionLocks.angularX && body.motionLocks.angularY && body.motionLocks.angularZ) {
            if (!world.revised) {
                body.inertia = new b3Matrix3();
            }
            body.localInverseInertia = new b3Matrix3();
            body.worldInverseInertia = new b3Matrix3();
        }
        updateGyroInertia(body);
        updateBodyExtents(world, body);
        invalidateBodyContactTransforms(world, body);
    }

    static synchronized void applyBodyMassFromShapes(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyApplyMassFromShapes(world.recording, bodyId);
        }
        updateBodyMass(world, body);
    }

    static synchronized b3MassData getBodyMassData(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        b3MassData result = new b3MassData();
        result.mass = body.mass;
        result.center = body.localCenter.copy();
        result.inertia = body.inertia.copy();
        return result;
    }

    static synchronized void setBodyLinearDamping(b3BodyId bodyId, float value) {
        if (!b3IsValidFloat(value) || value < 0.0f) {
            throw new IllegalArgumentException("invalid linear damping");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetLinearDamping(world.recording, bodyId, value);
        }
        body.linearDamping = value;
    }

    static synchronized float getBodyLinearDamping(b3BodyId bodyId) {
        return requireBody(bodyId).linearDamping;
    }

    static synchronized void setBodyAngularDamping(b3BodyId bodyId, float value) {
        if (!b3IsValidFloat(value) || value < 0.0f) {
            throw new IllegalArgumentException("invalid angular damping");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetAngularDamping(world.recording, bodyId, value);
        }
        body.angularDamping = value;
    }

    static synchronized float getBodyAngularDamping(b3BodyId bodyId) {
        return requireBody(bodyId).angularDamping;
    }

    static synchronized void setBodyGravityScale(b3BodyId bodyId, float value) {
        if (!b3IsValidFloat(value)) {
            throw new IllegalArgumentException("invalid gravity scale");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetGravityScale(world.recording, bodyId, value);
        }
        body.gravityScale = value;
    }

    static synchronized float getBodyGravityScale(b3BodyId bodyId) {
        return requireBody(bodyId).gravityScale;
    }

    static synchronized boolean isBodyAwake(b3BodyId bodyId) {
        return requireBody(bodyId).awake;
    }

    static synchronized void setBodyAwake(b3BodyId bodyId, boolean awake) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetAwake(world.recording, bodyId, awake);
        }
        if (!body.enabled || body.type == b3_staticBody) {
            return;
        }
        if (awake) {
            wakeConnected(world, body);
        } else {
            if (body.islandId != B3_NULL_INDEX) {
                IslandSlot island = world.islands.get(body.islandId);
                if (island.constraintRemoveCount > 0) {
                    splitIsland(world, island);
                }
            }
            sleepConnected(world, body);
        }
    }

    static synchronized boolean isBodyEnabled(b3BodyId bodyId) {
        return requireBody(bodyId).enabled;
    }

    static synchronized void disableBody(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyDisable(world.recording, bodyId);
        }
        while (!body.contactIndices.isEmpty()) {
            destroyContact(world, body.contactIndices.get(0));
        }
        for (int jointIndex : body.jointIndices) {
            unlinkJoint(world, world.joints.get(jointIndex));
        }
        removeBodyFromIsland(world, body);
        for (int shapeIndex : body.shapeIndices) {
            destroyShapeProxy(world, world.shapes.get(shapeIndex));
        }
        body.enabled = false;
        body.awake = false;
        body.setIndex = B3_DISABLED_SET;
        body.linearVelocity.set(0.0f, 0.0f, 0.0f);
        body.angularVelocity.set(0.0f, 0.0f, 0.0f);
    }

    static synchronized void enableBody(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyEnable(world.recording, bodyId);
        }
        if (body.enabled) {
            return;
        }
        body.enabled = true;
        body.awake = body.type != b3_staticBody;
        body.setIndex = body.type == b3_staticBody ? B3_STATIC_SET : B3_AWAKE_SET;
        if (body.type != b3_staticBody) {
            createIslandForBody(world, body);
        }
        for (int jointIndex : body.jointIndices) {
            linkJoint(world, world.joints.get(jointIndex));
        }
        for (int shapeIndex : body.shapeIndices) {
            createShapeProxy(world, body, world.shapes.get(shapeIndex), true);
        }
    }

    static synchronized boolean isBodySleepEnabled(b3BodyId bodyId) {
        return requireBody(bodyId).enableSleep;
    }

    static synchronized void enableBodySleep(b3BodyId bodyId, boolean enabled) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyEnableSleep(world.recording, bodyId, enabled);
        }
        body.enableSleep = enabled;
        if (!enabled && body.enabled && body.type != b3_staticBody) {
            wakeConnected(world, body);
        }
    }

    static synchronized void setBodySleepThreshold(b3BodyId bodyId, float value) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetSleepThreshold(world.recording, bodyId, value);
        }
        body.sleepThreshold = value;
    }

    static synchronized float getBodySleepThreshold(b3BodyId bodyId) {
        return requireBody(bodyId).sleepThreshold;
    }

    static synchronized boolean isFixedRotation(b3BodyId id) {
        b3MotionLocks locks = requireBody(id).motionLocks;
        return locks.angularX && locks.angularY && locks.angularZ;
    }

    static synchronized void setFixedRotation(b3BodyId id, boolean fixed) {
        if (isFixedRotation(id) == fixed) {
            WorldSlot world = WORLDS.get(id.world0);
            if (world.revised && world.recording != null) {
                B3RecordingPort.recordBodySetMotionLocks(world.recording, id, getBodyMotionLocks(id));
            }
            return;
        }
        b3MotionLocks locks = getBodyMotionLocks(id);
        locks.angularX = fixed;
        locks.angularY = fixed;
        locks.angularZ = fixed;
        setBodyMotionLocks(id, locks);
    }

    private static void checkLocks(WorldSlot world, b3MotionLocks locks) {
        if (world.revised && (locks.linearX || locks.linearY || locks.linearZ
                || locks.angularX != locks.angularY || locks.angularY != locks.angularZ)) {
            throw new IllegalArgumentException("Use a motion lock joint for individual axes");
        }
    }

    static synchronized void setBodyMotionLocks(b3BodyId bodyId, b3MotionLocks locks) {
        if (locks == null) {
            throw new NullPointerException("locks");
        }
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        checkLocks(world, locks);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetMotionLocks(world.recording, bodyId, locks);
        }
        boolean wasFixedRotation = body.motionLocks.angularX && body.motionLocks.angularY
                && body.motionLocks.angularZ;
        body.motionLocks = locks.copy();
        if (locks.linearX) {
            body.linearVelocity.x = 0.0f;
        }
        if (locks.linearY) {
            body.linearVelocity.y = 0.0f;
        }
        if (locks.linearZ) {
            body.linearVelocity.z = 0.0f;
        }
        if (locks.angularX) {
            body.angularVelocity.x = 0.0f;
        }
        if (locks.angularY) {
            body.angularVelocity.y = 0.0f;
        }
        if (locks.angularZ) {
            body.angularVelocity.z = 0.0f;
        }
        // Match b3Body_SetMotionLocks: entering or leaving fixed rotation
        // rebuilds mass data, including the cached inverse inertia tensor.
        if (wasFixedRotation != (locks.angularX && locks.angularY && locks.angularZ)) {
            updateBodyMass(world, body);
        }
    }

    static synchronized b3MotionLocks getBodyMotionLocks(b3BodyId bodyId) {
        return requireBody(bodyId).motionLocks.copy();
    }

    static synchronized void setBodyBullet(b3BodyId bodyId, boolean flag) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetBullet(world.recording, bodyId, flag);
        }
        body.bullet = flag;
    }

    static synchronized boolean isBodyBullet(b3BodyId bodyId) {
        return requireBody(bodyId).bullet;
    }

    static synchronized void enableBodyContactRecycling(b3BodyId bodyId, boolean flag) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyEnableContactRecycling(world.recording, bodyId, flag);
        }
        body.contactRecycling = flag;
    }

    static synchronized boolean isBodyContactRecyclingEnabled(b3BodyId bodyId) {
        return requireBody(bodyId).contactRecycling;
    }

    static synchronized void enableBodyHitEvents(b3BodyId bodyId, boolean flag) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyEnableHitEvents(world.recording, bodyId, flag);
        }
        for (int shapeIndex : body.shapeIndices) {
            world.shapes.get(shapeIndex).enableHitEvents = flag;
        }
    }

    static synchronized b3WorldId getBodyWorld(b3BodyId bodyId) {
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        return new b3WorldId(world.index + 1, world.generation);
    }

    static synchronized int getBodyShapeCount(b3BodyId bodyId) {
        return requireBody(bodyId).shapeIndices.size();
    }

    static synchronized int getBodyShapes(b3BodyId bodyId, b3ShapeId[] output, int capacity) {
        BodySlot body = requireBody(bodyId);
        if (output == null) {
            throw new NullPointerException("output");
        }
        int count = b3MinInt(b3MinInt(capacity, output.length), body.shapeIndices.size());
        for (int i = 0; i < count; ++i) {
            ShapeSlot s = WORLDS.get(body.worldIndex).shapes.get(body.shapeIndices.get(i));
            output[i] = new b3ShapeId(s.index + 1, s.worldIndex, s.generation);
        }
        return count;
    }

    static synchronized int getBodyJointCount(b3BodyId bodyId) {
        return requireBody(bodyId).jointIndices.size();
    }

    static synchronized int getBodyJoints(b3BodyId bodyId, b3JointId[] output, int capacity) {
        BodySlot body = requireBody(bodyId);
        if (output == null) {
            throw new NullPointerException("output");
        }
        WorldSlot world = WORLDS.get(body.worldIndex);
        int count = b3MinInt(b3MinInt(capacity, output.length), body.jointIndices.size());
        for (int i = 0; i < count; ++i) {
            JointSlot j = world.joints.get(body.jointIndices.get(i));
            output[i] = new b3JointId(j.index + 1, world.index, j.generation);
        }
        return count;
    }

    static synchronized b3JointId createDistanceJoint(b3WorldId worldId, b3DistanceJointDef def) {
        WorldSlot world = requireWorld(worldId);
        validateDistanceJointDef(def);
        BodySlot bodyA = requireBody(def.base.bodyIdA);
        BodySlot bodyB = requireBody(def.base.bodyIdB);
        if (bodyA.worldIndex != world.index || bodyB.worldIndex != world.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int index = b3AllocId(world.jointIdPool);
        JointSlot old = index < world.joints.size() ? world.joints.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot joint = new JointSlot(index, generation, world.index, bodyA.index, bodyB.index,
                b3_distanceJoint, def);
        if (index == world.joints.size()) {
            world.joints.add(joint);
        } else {
            world.joints.set(index, joint);
        }
        bodyA.jointIndices.add(0, index);
        bodyB.jointIndices.add(0, index);
        linkJoint(world, joint);
        if (bodyA.enabled && bodyB.enabled && ((bodyA.type != b3_staticBody && bodyA.awake)
                || (bodyB.type != b3_staticBody && bodyB.awake))) {
            if (bodyA.type != b3_staticBody) {
                wakeConnected(world, bodyA);
            }
            if (bodyB.type != b3_staticBody) {
                wakeConnected(world, bodyB);
            }
        }
        if (!joint.collideConnected) {
            destroyContactsBetweenBodies(world, bodyA.index, bodyB.index);
        }
        b3JointId id = new b3JointId(index + 1, world.index, generation);
        if (world.recording != null) {
            B3RecordingPort.recordCreateDistanceJoint(world.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createFilterJoint(b3WorldId worldId, b3FilterJointDef def) {
        if (def == null) {
            throw new IllegalArgumentException("null filter joint definition");
        }
        WorldSlot world = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot bodyA = requireBody(def.base.bodyIdA);
        BodySlot bodyB = requireBody(def.base.bodyIdB);
        if (bodyA.worldIndex != world.index || bodyB.worldIndex != world.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int index = b3AllocId(world.jointIdPool);
        JointSlot old = index < world.joints.size() ? world.joints.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot joint = new JointSlot(index, generation, world.index, bodyA.index, bodyB.index,
                b3_filterJoint, def.base);
        if (index == world.joints.size()) {
            world.joints.add(joint);
        } else {
            world.joints.set(index, joint);
        }
        bodyA.jointIndices.add(0, index);
        bodyB.jointIndices.add(0, index);
        linkJoint(world, joint);
        if (bodyA.enabled && bodyB.enabled && ((bodyA.type != b3_staticBody && bodyA.awake)
                || (bodyB.type != b3_staticBody && bodyB.awake))) {
            if (bodyA.type != b3_staticBody) {
                wakeConnected(world, bodyA);
            }
            if (bodyB.type != b3_staticBody) {
                wakeConnected(world, bodyB);
            }
        }
        if (!joint.collideConnected) {
            destroyContactsBetweenBodies(world, bodyA.index, bodyB.index);
        }
        b3JointId id = new b3JointId(index + 1, world.index, generation);
        if (world.recording != null) {
            B3RecordingPort.recordCreateFilterJoint(world.recording, worldId, def, id);
        }
        return id;
    }

    private static b3JointId createExtendedJoint(b3WorldId worldId, b3JointDef base, int type,
            B3JointSolver extension) {
        WorldSlot world = requireWorld(worldId);
        if (!world.revised && world.recording != null) {
            throw new IllegalStateException("Recording 6.9 cannot store this joint type");
        }
        validateJointDef(base);
        BodySlot bodyA = requireBody(base.bodyIdA);
        BodySlot bodyB = requireBody(base.bodyIdB);
        if (bodyA.worldIndex != world.index || bodyB.worldIndex != world.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int index = b3AllocId(world.jointIdPool);
        JointSlot old = index < world.joints.size() ? world.joints.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot joint = new JointSlot(index, generation, world.index, bodyA.index, bodyB.index,
                type, base);
        joint.extension = extension;
        if (index == world.joints.size()) {
            world.joints.add(joint);
        } else {
            world.joints.set(index, joint);
        }
        bodyA.jointIndices.add(0, index);
        bodyB.jointIndices.add(0, index);
        linkJoint(world, joint);
        if (bodyA.enabled && bodyB.enabled && ((bodyA.type != b3_staticBody && bodyA.awake)
                || (bodyB.type != b3_staticBody && bodyB.awake))) {
            if (bodyA.type != b3_staticBody) {
                wakeConnected(world, bodyA);
            }
            if (bodyB.type != b3_staticBody) {
                wakeConnected(world, bodyB);
            }
        }
        if (!joint.collideConnected) {
            destroyContactsBetweenBodies(world, bodyA.index, bodyB.index);
        }
        b3JointId id = new b3JointId(index + 1, world.index, generation);
        return id;
    }

    static synchronized b3JointId createTireJoint(b3WorldId worldId, b3TireJointDef def) {
        if (def == null || def.base == null) {
            throw new IllegalArgumentException("missing tire joint definition");
        }
        B3TireJoint tire = new B3TireJoint(def, requireBody(def.base.bodyIdA), requireBody(def.base.bodyIdB));
        b3JointId id = createExtendedJoint(worldId, def.base, B3.b3_tireJoint, tire);
        JointSlot joint = requireJoint(id);
        tire.localA = joint.localFrameA;
        tire.localB = joint.localFrameB;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null) {
            B3RecordingPort.recordCreateTireJoint(recording, worldId, def, id);
        }
        return id;
    }

    private static B3TireJoint requireTireJoint(b3JointId id) {
        JointSlot joint = requireJoint(id);
        if (joint.type != B3.b3_tireJoint) {
            throw new IllegalArgumentException("expected a tire joint");
        }
        return (B3TireJoint) joint.extension;
    }

    static synchronized void setTireContact(b3JointId id, b3Vec3 localPointA, b3Vec3 normal) {
        if (!requireTireJoint(id).setContact(localPointA, normal)) {
            return;
        }
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordTireJointSetContact(recording, id, localPointA, normal);
        }
    }

    static synchronized void setTireBrakeForce(b3JointId id, float force) {
        checkJointParameter(force);
        B3TireJoint joint = requireTireJoint(id);
        if (joint.brakeForce == force) {
            return;
        }
        joint.brakeForce = force;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordTireJointSetBrakeForce(recording, id, force);
        }
    }

    static synchronized b3Vec3 getTireNormal(b3JointId id) {
        return requireTireJoint(id).normal();
    }

    static synchronized float getTireBrakeForce(b3JointId id) {
        return requireTireJoint(id).brakeForce;
    }

    static synchronized float getTireSuspensionLength(b3JointId id) {
        return requireTireJoint(id).length();
    }

    static synchronized float getTireNormalForce(b3JointId id) {
        B3TireJoint tire = requireTireJoint(id);
        float invH = WORLDS.get(tire.bodyA.worldIndex).lastInvH;
        return invH * (tire.suspensionImpulse + tire.stopImpulse);
    }

    static synchronized float getTireLateralForce(b3JointId id) {
        B3TireJoint tire = requireTireJoint(id);
        float invH = WORLDS.get(tire.bodyA.worldIndex).lastInvH;
        return invH * tire.lateralImpulse;
    }

    static synchronized float getTireRollingForce(b3JointId id) {
        B3TireJoint tire = requireTireJoint(id);
        float invH = WORLDS.get(tire.bodyA.worldIndex).lastInvH;
        return invH * tire.rollingImpulse;
    }

    static synchronized boolean isTireSaturated(b3JointId id) {
        return requireTireJoint(id).saturated;
    }

    static synchronized float getTireSuspensionImpulse(b3JointId id) {
        return requireTireJoint(id).suspensionImpulse;
    }

    static synchronized float getTireStopImpulse(b3JointId id) {
        return requireTireJoint(id).stopImpulse;
    }

    static synchronized float getTireLateralImpulse(b3JointId id) {
        return requireTireJoint(id).lateralImpulse;
    }

    static synchronized float getTireRollingImpulse(b3JointId id) {
        return requireTireJoint(id).rollingImpulse;
    }

    static synchronized b3JointId createMotionLockJoint(b3WorldId worldId, b3MotionLockJointDef def) {
        if (def == null) {
            throw new IllegalArgumentException("missing motion lock joint definition");
        }
        b3JointId id = createExtendedJoint(worldId, def.base, B3.b3_motionLockJoint,
                new B3MotionLockJoint(def));
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null) {
            B3RecordingPort.recordCreateMotionLockJoint(recording, worldId, def, id);
        }
        return id;
    }

    private static B3MotionLockJoint requireMotionLockJoint(b3JointId id) {
        JointSlot joint = requireJoint(id);
        if (joint.type != B3.b3_motionLockJoint) {
            throw new IllegalArgumentException("expected a motion lock joint");
        }
        return (B3MotionLockJoint) joint.extension;
    }

    static synchronized void enableLinearLock(b3JointId id, int axis, boolean flag) {
        requireMotionLockJoint(id).enableLinear(axis, flag);
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordMotionLockJointEnableLinearLock(recording, id, axis, flag);
        }
    }

    static synchronized boolean isLinearLockEnabled(b3JointId id, int axis) {
        return requireMotionLockJoint(id).linearEnabled(axis);
    }

    static synchronized void enableAngularLock(b3JointId id, boolean flag) {
        requireMotionLockJoint(id).enableAngular(flag);
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordMotionLockJointEnableAngularLock(recording, id, flag);
        }
    }

    static synchronized boolean isAngularLockEnabled(b3JointId id) {
        return requireMotionLockJoint(id).lockAngular;
    }

    static synchronized b3JointId createMoverJoint(b3WorldId worldId, b3MoverJointDef def) {
        if (def == null) {
            throw new IllegalArgumentException("missing mover joint definition");
        }
        b3JointId id = createExtendedJoint(worldId, def.base, B3.b3_moverJoint, new B3MoverJoint(def));
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null) {
            B3RecordingPort.recordCreateMoverJoint(recording, worldId, def, id);
        }
        return id;
    }

    private static B3MoverJoint requireMoverJoint(b3JointId id) {
        JointSlot joint = requireJoint(id);
        if (joint.type != B3.b3_moverJoint) {
            throw new IllegalArgumentException("expected a mover joint");
        }
        return (B3MoverJoint) joint.extension;
    }

    static synchronized void setMoverLinearVelocity(b3JointId id, b3Vec3 value) {
        B3JointSolver.checkVector(value);
        requireMoverJoint(id).linearVelocity = value.copy();
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordMoverJointSetLinearVelocity(recording, id, value);
        }
    }

    static synchronized b3Vec3 getMoverLinearVelocity(b3JointId id) {
        return requireMoverJoint(id).linearVelocity.copy();
    }

    static synchronized void setMoverMaxVelocityForce(b3JointId id, float value) {
        checkJointParameter(value);
        requireMoverJoint(id).maxForce = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordMoverJointSetMaxVelocityForce(recording, id, value);
        }
    }

    static synchronized float getMoverMaxVelocityForce(b3JointId id) {
        return requireMoverJoint(id).maxForce;
    }

    static synchronized b3JointId createPogoJoint(b3WorldId worldId, b3PogoJointDef def) {
        if (def == null) {
            throw new IllegalArgumentException("missing pogo joint definition");
        }
        b3JointId id = createExtendedJoint(worldId, def.base, B3.b3_pogoJoint, new B3PogoJoint(def));
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null) {
            B3RecordingPort.recordCreatePogoJoint(recording, worldId, def, id);
        }
        return id;
    }

    private static B3PogoJoint requirePogoJoint(b3JointId id) {
        JointSlot joint = requireJoint(id);
        if (joint.type != B3.b3_pogoJoint) {
            throw new IllegalArgumentException("expected a pogo joint");
        }
        return (B3PogoJoint) joint.extension;
    }

    static synchronized void setPogoNormal(b3JointId id, b3Vec3 value) {
        B3JointSolver.checkNormal(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.normal.x == value.x && joint.normal.y == value.y && joint.normal.z == value.z) {
            return;
        }
        joint.normal = value.copy();
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetNormal(recording, id, value);
        }
    }

    static synchronized b3Vec3 getPogoNormal(b3JointId id) {
        return requirePogoJoint(id).normal.copy();
    }

    static synchronized void setPogoRestLength(b3JointId id, float value) {
        checkJointParameter(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.restLength == value) {
            return;
        }
        joint.restLength = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetRestLength(recording, id, value);
        }
    }

    static synchronized float getPogoRestLength(b3JointId id) {
        return requirePogoJoint(id).restLength;
    }

    static synchronized void setPogoSpringHertz(b3JointId id, float value) {
        checkJointParameter(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.hertz == value) {
            return;
        }
        joint.hertz = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetSpringHertz(recording, id, value);
        }
    }

    static synchronized float getPogoSpringHertz(b3JointId id) {
        return requirePogoJoint(id).hertz;
    }

    static synchronized void setPogoSpringDampingRatio(b3JointId id, float value) {
        checkJointParameter(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.dampingRatio == value) {
            return;
        }
        joint.dampingRatio = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetSpringDampingRatio(recording, id, value);
        }
    }

    static synchronized float getPogoSpringDampingRatio(b3JointId id) {
        return requirePogoJoint(id).dampingRatio;
    }

    static synchronized void setPogoMaxTensionForce(b3JointId id, float value) {
        checkJointParameter(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.maxTensionForce == value) {
            return;
        }
        joint.maxTensionForce = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetMaxTensionForce(recording, id, value);
        }
    }

    static synchronized float getPogoMaxTensionForce(b3JointId id) {
        return requirePogoJoint(id).maxTensionForce;
    }

    static synchronized void setPogoMaxCompressionForce(b3JointId id, float value) {
        checkJointParameter(value);
        B3PogoJoint joint = requirePogoJoint(id);
        if (joint.maxCompressionForce == value) {
            return;
        }
        joint.maxCompressionForce = value;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordPogoJointSetMaxCompressionForce(recording, id, value);
        }
    }

    static synchronized float getPogoMaxCompressionForce(b3JointId id) {
        return requirePogoJoint(id).maxCompressionForce;
    }

    static synchronized float getPogoCurrentSpeed(b3JointId id) {
        return requirePogoJoint(id).velocity;
    }

    static synchronized float getPogoImpulse(b3JointId id) {
        return requirePogoJoint(id).impulse;
    }

    static synchronized float getPogoCurrentLength(b3JointId id) {
        requirePogoJoint(id);
        JointSlot joint = requireJoint(id);
        WorldSlot world = WORLDS.get(joint.worldIndex);
        BodySlot a = world.bodies.get(joint.bodyA);
        BodySlot b = world.bodies.get(joint.bodyB);
        b3Vec3 axis = b3RotateVector(b3MulQuat(b.rotation, joint.localFrameB.q), b3Vec3_axisY);
        b3Vec3 pA = b3RotateVector(a.rotation, joint.localFrameA.p);
        b3Vec3 pB = b3Add(B3.b3SubPos(b.position, a.position),
                b3RotateVector(b.rotation, joint.localFrameB.p));
        return b3Dot(b3Sub(pB, pA), axis);
    }

    static synchronized b3JointId createMotorJoint(b3WorldId worldId, b3MotorJointDef def) {
        if (def == null || def.linearVelocity == null || def.angularVelocity == null) {
            throw new IllegalArgumentException("invalid motor joint definition");
        }
        WorldSlot world = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot bodyA = requireBody(def.base.bodyIdA);
        BodySlot bodyB = requireBody(def.base.bodyIdB);
        if (bodyA.worldIndex != world.index || bodyB.worldIndex != world.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int index = b3AllocId(world.jointIdPool);
        JointSlot old = index < world.joints.size() ? world.joints.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot joint = new JointSlot(index, generation, world.index, bodyA.index, bodyB.index,
                b3_motorJoint, def);
        if (index == world.joints.size()) {
            world.joints.add(joint);
        } else {
            world.joints.set(index, joint);
        }
        bodyA.jointIndices.add(0, index);
        bodyB.jointIndices.add(0, index);
        linkJoint(world, joint);
        if (bodyA.enabled && bodyB.enabled && ((bodyA.type != b3_staticBody && bodyA.awake)
                || (bodyB.type != b3_staticBody && bodyB.awake))) {
            if (bodyA.type != b3_staticBody) {
                wakeConnected(world, bodyA);
            }
            if (bodyB.type != b3_staticBody) {
                wakeConnected(world, bodyB);
            }
        }
        if (!joint.collideConnected) {
            destroyContactsBetweenBodies(world, bodyA.index, bodyB.index);
        }
        b3JointId id = new b3JointId(index + 1, world.index, generation);
        if (world.recording != null) {
            B3RecordingPort.recordCreateMotorJoint(world.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createParallelJoint(b3WorldId worldId, b3ParallelJointDef def) {
        if (def == null || !b3IsValidFloat(def.hertz) || def.hertz < 0 || !b3IsValidFloat(def.dampingRatio)
                || def.dampingRatio < 0 || !b3IsValidFloat(def.maxTorque) || def.maxTorque < 0) {
            throw new IllegalArgumentException("invalid parallel joint definition");
        }
        WorldSlot world = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != world.index || b.worldIndex != world.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int index = b3AllocId(world.jointIdPool);
        JointSlot old = index < world.joints.size() ? world.joints.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot joint = new JointSlot(index, generation, world.index, a.index, b.index, b3_parallelJoint,
                def);
        if (index == world.joints.size()) {
            world.joints.add(joint);
        } else {
            world.joints.set(index, joint);
        }
        a.jointIndices.add(0, index);
        b.jointIndices.add(0, index);
        linkJoint(world, joint);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(world, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(world, b);
            }
        }
        if (!joint.collideConnected) {
            destroyContactsBetweenBodies(world, a.index, b.index);
        }
        b3JointId id = new b3JointId(index + 1, world.index, generation);
        if (world.recording != null) {
            B3RecordingPort.recordCreateParallelJoint(world.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createWeldJoint(b3WorldId worldId, b3WeldJointDef def) {
        if (def == null || !validNonNegative(def.linearHertz) || !validNonNegative(def.angularHertz)
                || !validNonNegative(def.linearDampingRatio) || !validNonNegative(def.angularDampingRatio)) {
            throw new IllegalArgumentException("invalid weld joint definition");
        }
        WorldSlot w = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != w.index || b.worldIndex != w.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int i = b3AllocId(w.jointIdPool);
        JointSlot old = i < w.joints.size() ? w.joints.get(i) : null;
        int g = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot j = new JointSlot(i, g, w.index, a.index, b.index, b3_weldJoint, def);
        if (i == w.joints.size()) {
            w.joints.add(j);
        } else {
            w.joints.set(i, j);
        }
        a.jointIndices.add(0, i);
        b.jointIndices.add(0, i);
        linkJoint(w, j);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(w, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(w, b);
            }
        }
        if (!j.collideConnected) {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
        b3JointId id = new b3JointId(i + 1, w.index, g);
        if (w.recording != null) {
            B3RecordingPort.recordCreateWeldJoint(w.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createSphericalJoint(b3WorldId worldId, b3SphericalJointDef def) {
        if (def == null || def.targetRotation == null || def.motorVelocity == null
                || !b3IsValidQuat(def.targetRotation) || def.coneAngle < 0 || def.coneAngle > .99f * B3_PI) {
            throw new IllegalArgumentException("invalid spherical joint definition");
        }
        WorldSlot w = requireWorld(worldId);
        if (!w.revised && w.recording != null && def.motorInFrameA) {
            throw new IllegalStateException("Recording 6.9 requires world-space spherical motor velocity");
        }
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != w.index || b.worldIndex != w.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int i = b3AllocId(w.jointIdPool);
        JointSlot old = i < w.joints.size() ? w.joints.get(i) : null;
        int g = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot j = new JointSlot(i, g, w.index, a.index, b.index, b3_sphericalJoint, def);
        if (i == w.joints.size()) {
            w.joints.add(j);
        } else {
            w.joints.set(i, j);
        }
        a.jointIndices.add(0, i);
        b.jointIndices.add(0, i);
        linkJoint(w, j);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(w, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(w, b);
            }
        }
        if (!j.collideConnected) {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
        b3JointId id = new b3JointId(i + 1, w.index, g);
        if (w.recording != null) {
            B3RecordingPort.recordCreateSphericalJoint(w.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createRevoluteJoint(b3WorldId worldId, b3RevoluteJointDef def) {
        if (def == null || !Float.isFinite(def.maxSpringTorque)) {
            throw new IllegalArgumentException("invalid revolute joint definition");
        }
        WorldSlot w = requireWorld(worldId);
        checkSpringRecording(w, def.maxSpringTorque);
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != w.index || b.worldIndex != w.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int i = b3AllocId(w.jointIdPool);
        JointSlot old = i < w.joints.size() ? w.joints.get(i) : null;
        int g = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot j = new JointSlot(i, g, w.index, a.index, b.index, b3_revoluteJoint, def);
        if (i == w.joints.size()) {
            w.joints.add(j);
        } else {
            w.joints.set(i, j);
        }
        a.jointIndices.add(0, i);
        b.jointIndices.add(0, i);
        linkJoint(w, j);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(w, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(w, b);
            }
        }
        if (!j.collideConnected) {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
        b3JointId id = new b3JointId(i + 1, w.index, g);
        if (w.recording != null) {
            B3RecordingPort.recordCreateRevoluteJoint(w.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createPrismaticJoint(b3WorldId worldId, b3PrismaticJointDef def) {
        if (def == null || def.lowerTranslation > def.upperTranslation) {
            throw new IllegalArgumentException("invalid prismatic joint definition");
        }
        WorldSlot w = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != w.index || b.worldIndex != w.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int i = b3AllocId(w.jointIdPool);
        JointSlot old = i < w.joints.size() ? w.joints.get(i) : null;
        int g = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot j = new JointSlot(i, g, w.index, a.index, b.index, b3_prismaticJoint, def);
        if (i == w.joints.size()) {
            w.joints.add(j);
        } else {
            w.joints.set(i, j);
        }
        a.jointIndices.add(0, i);
        b.jointIndices.add(0, i);
        linkJoint(w, j);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(w, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(w, b);
            }
        }
        if (!j.collideConnected) {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
        b3JointId id = new b3JointId(i + 1, w.index, g);
        if (w.recording != null) {
            B3RecordingPort.recordCreatePrismaticJoint(w.recording, worldId, def, id);
        }
        return id;
    }

    static synchronized b3JointId createWheelJoint(b3WorldId worldId, b3WheelJointDef def) {
        if (def == null || def.lowerSuspensionLimit > def.upperSuspensionLimit
                || def.lowerSteeringLimit > def.upperSteeringLimit) {
            throw new IllegalArgumentException("invalid wheel joint definition");
        }
        WorldSlot w = requireWorld(worldId);
        validateJointDef(def.base);
        BodySlot a = requireBody(def.base.bodyIdA);
        BodySlot b = requireBody(def.base.bodyIdB);
        if (a.worldIndex != w.index || b.worldIndex != w.index) {
            throw new IllegalArgumentException("joint bodies must belong to the world");
        }
        int i = b3AllocId(w.jointIdPool);
        JointSlot old = i < w.joints.size() ? w.joints.get(i) : null;
        int g = old == null ? 1 : (old.generation + 1) & 0xffff;
        JointSlot j = new JointSlot(i, g, w.index, a.index, b.index, b3_wheelJoint, def);
        if (i == w.joints.size()) {
            w.joints.add(j);
        } else {
            w.joints.set(i, j);
        }
        a.jointIndices.add(0, i);
        b.jointIndices.add(0, i);
        linkJoint(w, j);
        if (a.enabled && b.enabled
                && ((a.type != b3_staticBody && a.awake) || (b.type != b3_staticBody && b.awake))) {
            if (a.type != b3_staticBody) {
                wakeConnected(w, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(w, b);
            }
        }
        if (!j.collideConnected) {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
        b3JointId id = new b3JointId(i + 1, w.index, g);
        if (w.recording != null) {
            B3RecordingPort.recordCreateWheelJoint(w.recording, worldId, def, id);
        }
        return id;
    }

    private static boolean validNonNegative(float v) {
        return b3IsValidFloat(v) && v >= 0;
    }

    static synchronized void destroyJoint(b3JointId id, boolean wakeAttached) {
        JointSlot joint = getJointUnsafe(id);
        if (joint != null) {
            WorldSlot world = WORLDS.get(joint.worldIndex);
            if (world.recording != null) {
                B3RecordingPort.recordDestroyJoint(world.recording, id, wakeAttached);
            }
            destroyJointInternal(world, joint.index, wakeAttached);
        }
    }

    private static void destroyJointInternal(WorldSlot world, int index, boolean wakeAttached) {
        if (index < 0 || index >= world.joints.size()) {
            return;
        }
        JointSlot joint = world.joints.get(index);
        if (joint == null || !joint.alive) {
            return;
        }
        BodySlot a = world.bodies.get(joint.bodyA);
        BodySlot b = world.bodies.get(joint.bodyB);
        if (wakeAttached) {
            if (a.type != b3_staticBody) {
                wakeConnected(world, a);
            }
            if (b.type != b3_staticBody) {
                wakeConnected(world, b);
            }
        }
        unlinkJoint(world, joint);
        a.jointIndices.remove(Integer.valueOf(index));
        b.jointIndices.remove(Integer.valueOf(index));
        joint.alive = false;
        b3FreeId(world.jointIdPool, index);
    }

    static synchronized boolean isJointAwake(b3JointId id) {
        return requireJoint(id).setIndex == B3_AWAKE_SET;
    }

    static synchronized boolean isJointValid(b3JointId id) {
        return getJointUnsafe(id) != null;
    }

    static synchronized int getJointType(b3JointId id) {
        return requireJoint(id).type;
    }

    static synchronized b3BodyId getJointBodyA(b3JointId id) {
        JointSlot j = requireJoint(id);
        BodySlot b = WORLDS.get(j.worldIndex).bodies.get(j.bodyA);
        return new b3BodyId(b.index + 1, j.worldIndex, b.generation);
    }

    static synchronized b3BodyId getJointBodyB(b3JointId id) {
        JointSlot j = requireJoint(id);
        BodySlot b = WORLDS.get(j.worldIndex).bodies.get(j.bodyB);
        return new b3BodyId(b.index + 1, j.worldIndex, b.generation);
    }

    static synchronized b3WorldId getJointWorld(b3JointId id) {
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        return new b3WorldId(w.index + 1, w.generation);
    }

    static synchronized void setJointLocalFrameA(b3JointId id, b3Transform frame) {
        if (frame == null || !b3IsValidTransform(frame)) {
            throw new IllegalArgumentException("invalid local frame");
        }
        JointSlot joint = requireJoint(id);
        WorldSlot world = WORLDS.get(joint.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordJointSetLocalFrameA(world.recording, id, frame);
        }
        joint.localFrameA = frame.copy();
        if (joint.type == B3.b3_tireJoint) {
            ((B3TireJoint) joint.extension).localA = joint.localFrameA;
        }
    }

    static synchronized b3Transform getJointLocalFrameA(b3JointId id) {
        return requireJoint(id).localFrameA.copy();
    }

    static synchronized void setJointLocalFrameB(b3JointId id, b3Transform frame) {
        if (frame == null || !b3IsValidTransform(frame)) {
            throw new IllegalArgumentException("invalid local frame");
        }
        JointSlot joint = requireJoint(id);
        WorldSlot world = WORLDS.get(joint.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordJointSetLocalFrameB(world.recording, id, frame);
        }
        joint.localFrameB = frame.copy();
        if (joint.type == B3.b3_tireJoint) {
            ((B3TireJoint) joint.extension).localB = joint.localFrameB;
        }
    }

    static synchronized b3Transform getJointLocalFrameB(b3JointId id) {
        return requireJoint(id).localFrameB.copy();
    }

    static synchronized void setJointCollideConnected(b3JointId id, boolean collide) {
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordJointSetCollideConnected(w.recording, id, collide);
        }
        if (j.collideConnected == collide) {
            return;
        }
        j.collideConnected = collide;
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        if (collide) {
            bufferBodyForPairs(w, a.shapeIndices.size() < b.shapeIndices.size() ? a : b);
        } else {
            destroyContactsBetweenBodies(w, a.index, b.index);
        }
    }

    static synchronized boolean getJointCollideConnected(b3JointId id) {
        return requireJoint(id).collideConnected;
    }

    static synchronized void setJointUserData(b3JointId id, Object data) {
        requireJoint(id).userData = data;
    }

    static synchronized Object getJointUserData(b3JointId id) {
        return requireJoint(id).userData;
    }

    static synchronized void wakeJointBodies(b3JointId id) {
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordJointWakeBodies(w.recording, id);
        }
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        if (a.type != b3_staticBody) {
            wakeConnected(w, a);
        }
        if (b.type != b3_staticBody) {
            wakeConnected(w, b);
        }
    }

    static synchronized b3Vec3 getJointConstraintForce(b3JointId id) {
        JointSlot joint = requireJoint(id);
        return getJointConstraintForce(WORLDS.get(joint.worldIndex), joint);
    }

    private static b3Vec3 getJointConstraintForce(WorldSlot world, JointSlot joint) {
        if (joint.extension != null) {
            return joint.extension.force(world.lastInvH);
        }
        if (joint.type == b3_filterJoint || joint.type == b3_parallelJoint) {
            return new b3Vec3();
        }
        if (joint.type == b3_motorJoint) {
            return b3MulSV(world.lastInvH,
                    b3Add(joint.linearVelocityImpulse, joint.linearSpringImpulse));
        }
        if (joint.type == b3_weldJoint) {
            return b3MulSV(world.lastInvH, joint.weldLinearImpulse);
        }
        if (joint.type == b3_sphericalJoint) {
            return b3MulSV(world.lastInvH, joint.sphericalLinearImpulse);
        }
        if (joint.type == b3_revoluteJoint) {
            return b3MulSV(world.lastInvH, joint.revoluteLinearImpulse);
        }
        if (joint.type == b3_prismaticJoint) {
            float axial = joint.prismaticMotorImpulse + joint.prismaticLowerImpulse
                    - joint.prismaticUpperImpulse + joint.prismaticSpringImpulse;
            b3Vec3 local = new b3Vec3(axial, joint.prismaticPerpImpulse.x, joint.prismaticPerpImpulse.y);
            BodySlot bodyA = world.bodies.get(joint.bodyA);
            return b3RotateVector(bodyA.rotation,
                    b3RotateVector(joint.localFrameA.q, b3MulSV(world.lastInvH, local)));
        }
        if (joint.type == b3_wheelJoint) {
            float suspension = joint.wheelSuspensionSpringImpulse + joint.wheelLowerSuspensionImpulse
                    - joint.wheelUpperSuspensionImpulse;
            b3Vec3 local = new b3Vec3(suspension, joint.wheelLinearImpulse.x, joint.wheelLinearImpulse.y);
            BodySlot bodyA = world.bodies.get(joint.bodyA);
            return b3RotateVector(bodyA.rotation,
                    b3RotateVector(joint.localFrameA.q, b3MulSV(world.lastInvH, local)));
        }
        BodySlot bodyA = world.bodies.get(joint.bodyA);
        BodySlot bodyB = world.bodies.get(joint.bodyB);
        b3Pos pointA = b3TransformWorldPoint(
                new b3WorldTransform(bodyA.position, bodyA.rotation), joint.localFrameA.p);
        b3Pos pointB = b3TransformWorldPoint(
                new b3WorldTransform(bodyB.position, bodyB.rotation), joint.localFrameB.p);
        float impulse = joint.impulse + joint.lowerImpulse - joint.upperImpulse
                + joint.motorImpulse;
        return b3MulSV(impulse * world.lastInvH, b3Normalize(b3Sub(pointB, pointA)));
    }

    static synchronized b3Vec3 getJointConstraintTorque(b3JointId id) {
        JointSlot joint = requireJoint(id);
        return getJointConstraintTorque(WORLDS.get(joint.worldIndex), joint);
    }

    private static b3Vec3 getJointConstraintTorque(WorldSlot world, JointSlot joint) {
        if (joint.extension != null) {
            return joint.extension.torque(world.lastInvH);
        }
        if (joint.type == b3_motorJoint) {
            return b3MulSV(world.lastInvH,
                    b3Add(joint.angularVelocityImpulse, joint.angularSpringImpulse));
        }
        if (joint.type == b3_weldJoint) {
            return b3MulSV(world.lastInvH, joint.weldAngularImpulse);
        }
        if (joint.type == b3_prismaticJoint) {
            return b3MulSV(world.lastInvH, joint.prismaticAngularImpulse);
        }
        if (joint.type == b3_wheelJoint) {
            b3Quat qA = b3MulQuat(world.bodies.get(joint.bodyA).rotation, joint.localFrameA.q);
            b3Quat qB = b3MulQuat(world.bodies.get(joint.bodyB).rotation, joint.localFrameB.q);
            if (b3DotQuat(qA, qB) < 0) {
                qB = b3NegateQuat(qB);
            }
            b3Vec3 impulse = wheelAngularImpulse(joint, qA, qB,
                    b3MakeMatrixFromQuat(qA), b3MakeMatrixFromQuat(qB));
            return b3MulSV(world.lastInvH, impulse);
        }
        if (joint.type == b3_sphericalJoint) {
            b3Vec3 impulse = b3Add(joint.sphericalSpringImpulse, joint.sphericalMotorImpulse);
            impulse = b3MulSub(impulse, joint.sphericalSwingImpulse, joint.preparedSphericalSwingAxis);
            impulse = b3MulAdd(impulse, joint.sphericalLowerTwistImpulse - joint.sphericalUpperTwistImpulse,
                    joint.preparedSphericalTwistJacobian);
            return b3MulSV(world.lastInvH, impulse);
        }
        if (joint.type == b3_revoluteJoint) {
            b3Vec3 x = joint.revolutePerpX;
            b3Vec3 y = joint.revolutePerpY;
            float axial = joint.revoluteSpringImpulse + joint.revoluteMotorImpulse
                    + joint.revoluteLowerImpulse - joint.revoluteUpperImpulse;
            b3Vec3 angular = b3Add(b3MulSV(joint.revolutePerpImpulse.x, x),
                    b3MulSV(joint.revolutePerpImpulse.y, y));
            angular = b3MulAdd(angular, axial, joint.revoluteAxis);
            return b3MulSV(world.lastInvH, angular);
        }
        if (joint.type == b3_parallelJoint) {
            return b3MulSV(world.lastInvH, b3Blend2(joint.perpImpulse.x, joint.perpAxisX,
                    joint.perpImpulse.y, joint.perpAxisY));
        }
        return new b3Vec3();
    }

    static synchronized float getJointLinearSeparation(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type == B3.b3_motionLockJoint) {
            WorldSlot world = WORLDS.get(j.worldIndex);
            BodySlot a = world.bodies.get(j.bodyA);
            BodySlot b = world.bodies.get(j.bodyB);
            b3Pos pA = B3.b3OffsetPos(a.position, b3RotateVector(a.rotation, j.localFrameA.p));
            b3Pos pB = B3.b3OffsetPos(b.position, b3RotateVector(b.rotation, j.localFrameB.p));
            b3Vec3 d = B3.b3InvRotateVector(b3MulQuat(a.rotation, j.localFrameA.q), B3.b3SubPos(pB, pA));
            boolean[] lock = ((B3MotionLockJoint) j.extension).locked;
            return b3Length(new b3Vec3(lock[0] ? d.x : 0, lock[1] ? d.y : 0, lock[2] ? d.z : 0));
        }
        if (j.extension != null || j.type == b3_filterJoint || j.type == b3_motorJoint
                || j.type == b3_parallelJoint) {
            return 0.0f;
        }
        if (j.type == b3_sphericalJoint || j.type == b3_revoluteJoint) {
            return jointAnchorDistance(j);
        }
        if (j.type == b3_prismaticJoint || j.type == b3_wheelJoint) {
            WorldSlot w = WORLDS.get(j.worldIndex);
            BodySlot a = w.bodies.get(j.bodyA);
            BodySlot b = w.bodies.get(j.bodyB);
            b3Vec3 axis = b3RotateVector(a.rotation, b3Vec3_axisX);
            b3Vec3 perp = b3Perp(axis);
            b3Vec3 dp = b3Sub(
                    b3TransformWorldPoint(new b3WorldTransform(b.position, b.rotation), j.localFrameB.p),
                    b3TransformWorldPoint(new b3WorldTransform(a.position, a.rotation), j.localFrameA.p));
            float perpendicular = b3AbsFloat(b3Dot(perp, dp));
            float limit = 0;
            float translation = b3Dot(axis, dp);
            boolean enabled = j.type == b3_prismaticJoint ? j.prismaticEnableLimit
                    : j.wheelEnableSuspensionLimit;
            float lo = j.type == b3_prismaticJoint ? j.prismaticLower : j.wheelLowerSuspensionLimit;
            float hi = j.type == b3_prismaticJoint ? j.prismaticUpper : j.wheelUpperSuspensionLimit;
            if (enabled) {
                if (translation < lo) {
                    limit = lo - translation;
                }
                if (translation > hi) {
                    limit = translation - hi;
                }
            }
            return (float) Math.sqrt(perpendicular * perpendicular + limit * limit);
        }
        if (j.type == b3_weldJoint) {
            if (j.weldLinearHertz > 0) {
                return 0;
            }
            return jointAnchorDistance(j);
        }
        float length = getDistanceJointCurrentLength(id);
        if (j.enableSpring) {
            if (!j.enableLimit) {
                return 0;
            }
            if (length < j.minLength) {
                return j.minLength - length;
            }
            if (length > j.maxLength) {
                return length - j.maxLength;
            }
            return 0;
        }
        return b3AbsFloat(length - j.length);
    }

    private static float jointAnchorDistance(JointSlot j) {
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        return b3Distance(
                b3TransformWorldPoint(new b3WorldTransform(a.position, a.rotation), j.localFrameA.p),
                b3TransformWorldPoint(new b3WorldTransform(b.position, b.rotation), j.localFrameB.p));
    }

    static synchronized float getJointAngularSeparation(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type == B3.b3_motionLockJoint && ((B3MotionLockJoint) j.extension).lockAngular) {
            WorldSlot world = WORLDS.get(j.worldIndex);
            b3Quat qa = b3MulQuat(world.bodies.get(j.bodyA).rotation, j.localFrameA.q);
            b3Quat qb = b3MulQuat(world.bodies.get(j.bodyB).rotation, j.localFrameB.q);
            b3Vec3 a = b3RotateVector(qa, b3Vec3_axisZ);
            b3Vec3 b = b3RotateVector(qb, b3Vec3_axisZ);
            return B3.b3Atan2(b3Length(b3Cross(a, b)), b3Dot(a, b));
        }
        if (j.type != b3_parallelJoint && j.type != b3_weldJoint && j.type != b3_sphericalJoint
                && j.type != b3_revoluteJoint && j.type != b3_prismaticJoint) {
            return 0;
        }
        WorldSlot w = WORLDS.get(j.worldIndex);
        b3Quat rel = b3InvMulQuat(w.bodies.get(j.bodyA).rotation, w.bodies.get(j.bodyB).rotation);
        if (j.type == b3_prismaticJoint) {
            return b3GetQuatAngle(rel);
        }
        if (j.type == b3_weldJoint && j.weldAngularHertz > 0) {
            return 0;
        }
        if (j.type == b3_parallelJoint) {
            rel.v.z = 0;
            return b3GetQuatAngle(rel);
        }
        if (j.type == b3_revoluteJoint) {
            if (j.revoluteEnableLimit) {
                float angle = b3GetTwistAngle(rel);
                if (angle < j.revoluteLowerAngle || angle > j.revoluteUpperAngle) {
                    return b3GetQuatAngle(rel);
                }
            }
            rel.v.z = 0;
            return b3GetQuatAngle(rel);
        }
        if (j.type == b3_sphericalJoint) {
            float sum = 0;
            if (j.sphericalEnableCone) {
                sum += b3MaxFloat(0, b3GetSwingAngle(rel) - j.sphericalConeAngle);
            }
            if (j.sphericalEnableTwist) {
                float angle = b3GetTwistAngle(rel);
                sum += b3MaxFloat(0, j.sphericalLowerTwist - angle)
                        + b3MaxFloat(0, angle - j.sphericalUpperTwist);
            }
            return sum;
        }
        return b3GetQuatAngle(rel);
    }

    static synchronized void setJointConstraintTuning(b3JointId id, float hertz, float ratio) {
        if (!b3IsValidFloat(hertz) || hertz < 0 || !b3IsValidFloat(ratio) || ratio < 0) {
            throw new IllegalArgumentException("invalid constraint tuning");
        }
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordJointSetConstraintTuning(w.recording, id, hertz, ratio);
        }
        j.constraintHertz = hertz;
        j.constraintDampingRatio = ratio;
    }

    static synchronized void getJointConstraintTuning(b3JointId id, float[] hertz, float[] ratio) {
        if (hertz == null || hertz.length == 0 || ratio == null || ratio.length == 0) {
            throw new IllegalArgumentException("output arrays must not be empty");
        }
        JointSlot j = requireJoint(id);
        hertz[0] = j.constraintHertz;
        ratio[0] = j.constraintDampingRatio;
    }

    static synchronized void setJointForceThreshold(b3JointId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid force threshold");
        }
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordJointSetForceThreshold(w.recording, id, value);
        }
        j.forceThreshold = value;
    }

    static synchronized float getJointForceThreshold(b3JointId id) {
        return requireJoint(id).forceThreshold;
    }

    static synchronized void setJointTorqueThreshold(b3JointId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid torque threshold");
        }
        JointSlot j = requireJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordJointSetTorqueThreshold(w.recording, id, value);
        }
        j.torqueThreshold = value;
    }

    static synchronized float getJointTorqueThreshold(b3JointId id) {
        return requireJoint(id).torqueThreshold;
    }

    static synchronized void setDistanceJointLength(b3JointId id, float length) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetLength(w.recording, id, length);
        }
        j.length = b3ClampFloat(length, B3_LINEAR_SLOP(), B3_HUGE());
        j.impulse = j.lowerImpulse = j.upperImpulse = 0;
    }

    static synchronized float getDistanceJointLength(b3JointId id) {
        return requireDistanceJoint(id).length;
    }

    static synchronized void enableDistanceJointSpring(b3JointId id, boolean enable) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointEnableSpring(w.recording, id, enable);
        }
        j.enableSpring = enable;
    }

    static synchronized boolean isDistanceJointSpringEnabled(b3JointId id) {
        return requireDistanceJoint(id).enableSpring;
    }

    static synchronized void setDistanceJointSpringForceRange(b3JointId id, float lower, float upper) {
        if (lower > upper) {
            throw new IllegalArgumentException("lower force must not exceed upper force");
        }
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetSpringForceRange(w.recording, id, lower, upper);
        }
        j.lowerSpringForce = lower;
        j.upperSpringForce = upper;
    }

    static synchronized void getDistanceJointSpringForceRange(b3JointId id, float[] lower, float[] upper) {
        if (lower == null || lower.length == 0 || upper == null || upper.length == 0) {
            throw new IllegalArgumentException("output arrays must not be empty");
        }
        JointSlot j = requireDistanceJoint(id);
        lower[0] = j.lowerSpringForce;
        upper[0] = j.upperSpringForce;
    }

    static synchronized void setDistanceJointSpringHertz(b3JointId id, float value) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetSpringHertz(w.recording, id, value);
        }
        j.hertz = value;
    }

    static synchronized float getDistanceJointSpringHertz(b3JointId id) {
        return requireDistanceJoint(id).hertz;
    }

    static synchronized void setDistanceJointSpringDampingRatio(b3JointId id, float value) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetSpringDampingRatio(w.recording, id, value);
        }
        j.dampingRatio = value;
    }

    static synchronized float getDistanceJointSpringDampingRatio(b3JointId id) {
        return requireDistanceJoint(id).dampingRatio;
    }

    static synchronized void enableDistanceJointLimit(b3JointId id, boolean enable) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointEnableLimit(w.recording, id, enable);
        }
        j.enableLimit = enable;
    }

    static synchronized boolean isDistanceJointLimitEnabled(b3JointId id) {
        return requireDistanceJoint(id).enableLimit;
    }

    static synchronized void setDistanceJointLengthRange(b3JointId id, float min, float max) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetLengthRange(w.recording, id, min, max);
        }
        min = b3ClampFloat(min, B3_LINEAR_SLOP(), B3_HUGE());
        max = b3ClampFloat(max, B3_LINEAR_SLOP(), B3_HUGE());
        j.minLength = b3MinFloat(min, max);
        j.maxLength = b3MaxFloat(min, max);
        j.impulse = j.lowerImpulse = j.upperImpulse = 0;
    }

    static synchronized float getDistanceJointMinLength(b3JointId id) {
        return requireDistanceJoint(id).minLength;
    }

    static synchronized float getDistanceJointMaxLength(b3JointId id) {
        return requireDistanceJoint(id).maxLength;
    }

    static synchronized float getDistanceJointCurrentLength(b3JointId id) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        b3Pos pA = b3TransformWorldPoint(new b3WorldTransform(a.position, a.rotation), j.localFrameA.p);
        b3Pos pB = b3TransformWorldPoint(new b3WorldTransform(b.position, b.rotation), j.localFrameB.p);
        return b3Distance(pA, pB);
    }

    static synchronized void enableDistanceJointMotor(b3JointId id, boolean enable) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointEnableMotor(w.recording, id, enable);
        }
        if (j.enableMotor != enable) {
            j.enableMotor = enable;
            j.motorImpulse = 0;
        }
    }

    static synchronized boolean isDistanceJointMotorEnabled(b3JointId id) {
        return requireDistanceJoint(id).enableMotor;
    }

    static synchronized void setDistanceJointMotorSpeed(b3JointId id, float value) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetMotorSpeed(w.recording, id, value);
        }
        j.motorSpeed = value;
    }

    static synchronized float getDistanceJointMotorSpeed(b3JointId id) {
        return requireDistanceJoint(id).motorSpeed;
    }

    static synchronized void setDistanceJointMaxMotorForce(b3JointId id, float value) {
        JointSlot j = requireDistanceJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordDistanceJointSetMaxMotorForce(w.recording, id, value);
        }
        j.maxMotorForce = value;
    }

    static synchronized float getDistanceJointMaxMotorForce(b3JointId id) {
        return requireDistanceJoint(id).maxMotorForce;
    }

    static synchronized float getDistanceJointMotorForce(b3JointId id) {
        JointSlot j = requireDistanceJoint(id);
        return WORLDS.get(j.worldIndex).lastInvH * j.motorImpulse;
    }

    private static JointSlot requireMotorJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_motorJoint) {
            throw new IllegalArgumentException("joint is not a motor joint");
        }
        return j;
    }

    static synchronized void setMotorJointLinearVelocity(b3JointId id, b3Vec3 value) {
        if (value == null) {
            throw new NullPointerException("value");
        }
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetLinearVelocity(w.recording, id, value);
        }
        j.linearVelocityTarget = value.copy();
    }

    static synchronized b3Vec3 getMotorJointLinearVelocity(b3JointId id) {
        return requireMotorJoint(id).linearVelocityTarget.copy();
    }

    static synchronized void setMotorJointAngularVelocity(b3JointId id, b3Vec3 value) {
        if (value == null) {
            throw new NullPointerException("value");
        }
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetAngularVelocity(w.recording, id, value);
        }
        j.angularVelocityTarget = value.copy();
    }

    static synchronized b3Vec3 getMotorJointAngularVelocity(b3JointId id) {
        return requireMotorJoint(id).angularVelocityTarget.copy();
    }

    static synchronized void setMotorJointMaxVelocityForce(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetMaxVelocityForce(w.recording, id, value);
        }
        j.maxVelocityForce = value;
    }

    static synchronized float getMotorJointMaxVelocityForce(b3JointId id) {
        return requireMotorJoint(id).maxVelocityForce;
    }

    static synchronized void setMotorJointMaxVelocityTorque(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetMaxVelocityTorque(w.recording, id, value);
        }
        j.maxVelocityTorque = value;
    }

    static synchronized float getMotorJointMaxVelocityTorque(b3JointId id) {
        return requireMotorJoint(id).maxVelocityTorque;
    }

    static synchronized void setMotorJointLinearHertz(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetLinearHertz(w.recording, id, value);
        }
        j.linearHertz = value;
    }

    static synchronized float getMotorJointLinearHertz(b3JointId id) {
        return requireMotorJoint(id).linearHertz;
    }

    static synchronized void setMotorJointLinearDampingRatio(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetLinearDampingRatio(w.recording, id, value);
        }
        j.linearDampingRatio = value;
    }

    static synchronized float getMotorJointLinearDampingRatio(b3JointId id) {
        return requireMotorJoint(id).linearDampingRatio;
    }

    static synchronized void setMotorJointAngularHertz(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetAngularHertz(w.recording, id, value);
        }
        j.angularHertz = value;
    }

    static synchronized float getMotorJointAngularHertz(b3JointId id) {
        return requireMotorJoint(id).angularHertz;
    }

    static synchronized void setMotorJointAngularDampingRatio(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetAngularDampingRatio(w.recording, id, value);
        }
        j.angularDampingRatio = value;
    }

    static synchronized float getMotorJointAngularDampingRatio(b3JointId id) {
        return requireMotorJoint(id).angularDampingRatio;
    }

    static synchronized void setMotorJointMaxSpringForce(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetMaxSpringForce(w.recording, id, value);
        }
        j.maxSpringForce = b3MaxFloat(0, value);
    }

    static synchronized float getMotorJointMaxSpringForce(b3JointId id) {
        return requireMotorJoint(id).maxSpringForce;
    }

    static synchronized void setMotorJointMaxSpringTorque(b3JointId id, float value) {
        JointSlot j = requireMotorJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordMotorJointSetMaxSpringTorque(w.recording, id, value);
        }
        j.maxSpringTorque = b3MaxFloat(0, value);
    }

    static synchronized float getMotorJointMaxSpringTorque(b3JointId id) {
        return requireMotorJoint(id).maxSpringTorque;
    }

    private static JointSlot requireParallelJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_parallelJoint) {
            throw new IllegalArgumentException("joint is not a parallel joint");
        }
        return j;
    }

    static synchronized void setParallelJointHertz(b3JointId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid hertz");
        }
        JointSlot j = requireParallelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordParallelJointSetSpringHertz(w.recording, id, value);
        }
        j.parallelHertz = value;
    }

    static synchronized float getParallelJointHertz(b3JointId id) {
        return requireParallelJoint(id).parallelHertz;
    }

    static synchronized void setParallelJointDampingRatio(b3JointId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid damping ratio");
        }
        JointSlot j = requireParallelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordParallelJointSetSpringDampingRatio(w.recording, id, value);
        }
        j.parallelDampingRatio = value;
    }

    static synchronized float getParallelJointDampingRatio(b3JointId id) {
        return requireParallelJoint(id).parallelDampingRatio;
    }

    static synchronized void setParallelJointMaxTorque(b3JointId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid max torque");
        }
        JointSlot j = requireParallelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordParallelJointSetMaxTorque(w.recording, id, value);
        }
        j.parallelMaxTorque = value;
    }

    static synchronized float getParallelJointMaxTorque(b3JointId id) {
        return requireParallelJoint(id).parallelMaxTorque;
    }

    private static JointSlot requireWeldJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_weldJoint) {
            throw new IllegalArgumentException("joint is not a weld joint");
        }
        return j;
    }

    static void checkJointParameter(float v) {
        if (!validNonNegative(v)) {
            throw new IllegalArgumentException("invalid joint parameter");
        }
    }

    static synchronized void setWeldLinearHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWeldJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWeldJointSetLinearHertz(w.recording, id, v);
        }
        j.weldLinearHertz = v;
    }

    static synchronized float getWeldLinearHertz(b3JointId id) {
        return requireWeldJoint(id).weldLinearHertz;
    }

    static synchronized void setWeldLinearDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWeldJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWeldJointSetLinearDampingRatio(w.recording, id, v);
        }
        j.weldLinearDamping = v;
    }

    static synchronized float getWeldLinearDamping(b3JointId id) {
        return requireWeldJoint(id).weldLinearDamping;
    }

    static synchronized void setWeldAngularHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWeldJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWeldJointSetAngularHertz(w.recording, id, v);
        }
        j.weldAngularHertz = v;
    }

    static synchronized float getWeldAngularHertz(b3JointId id) {
        return requireWeldJoint(id).weldAngularHertz;
    }

    static synchronized void setWeldAngularDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWeldJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWeldJointSetAngularDampingRatio(w.recording, id, v);
        }
        j.weldAngularDamping = v;
    }

    static synchronized float getWeldAngularDamping(b3JointId id) {
        return requireWeldJoint(id).weldAngularDamping;
    }

    private static JointSlot requireSphericalJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_sphericalJoint) {
            throw new IllegalArgumentException("joint is not spherical");
        }
        return j;
    }

    static synchronized void enableSphericalCone(b3JointId id, boolean v) {
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointEnableConeLimit(w.recording, id, v);
        }
        if (v != j.sphericalEnableCone) {
            j.sphericalSwingImpulse = 0;
        }
        j.sphericalEnableCone = v;
    }

    static synchronized boolean isSphericalConeEnabled(b3JointId id) {
        return requireSphericalJoint(id).sphericalEnableCone;
    }

    static synchronized float getSphericalConeLimit(b3JointId id) {
        return requireSphericalJoint(id).sphericalConeAngle;
    }

    static synchronized void setSphericalConeLimit(b3JointId id, float v) {
        if (!b3IsValidFloat(v) || v < 0 || v > .5f * B3_PI) {
            throw new IllegalArgumentException("invalid cone angle");
        }
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetConeLimit(w.recording, id, v);
        }
        j.sphericalConeAngle = v;
    }

    private static b3Quat[] sphericalWorldFrames(JointSlot j) {
        WorldSlot w = WORLDS.get(j.worldIndex);
        return new b3Quat[] { b3MulQuat(w.bodies.get(j.bodyA).rotation, j.localFrameA.q),
                b3MulQuat(w.bodies.get(j.bodyB).rotation, j.localFrameB.q) };
    }

    private static b3Quat sphericalRelative(JointSlot j) {
        b3Quat[] q = sphericalWorldFrames(j);
        if (b3DotQuat(q[0], q[1]) < 0) {
            q[1] = b3NegateQuat(q[1]);
        }
        return b3InvMulQuat(q[0], q[1]);
    }

    static synchronized float getSphericalConeAngle(b3JointId id) {
        return b3GetSwingAngle(sphericalRelative(requireSphericalJoint(id)));
    }

    static synchronized void enableSphericalTwist(b3JointId id, boolean v) {
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointEnableTwistLimit(w.recording, id, v);
        }
        if (v != j.sphericalEnableTwist) {
            j.sphericalLowerTwistImpulse = j.sphericalUpperTwistImpulse = 0;
        }
        j.sphericalEnableTwist = v;
    }

    static synchronized boolean isSphericalTwistEnabled(b3JointId id) {
        return requireSphericalJoint(id).sphericalEnableTwist;
    }

    static synchronized float getSphericalLowerTwist(b3JointId id) {
        return requireSphericalJoint(id).sphericalLowerTwist;
    }

    static synchronized float getSphericalUpperTwist(b3JointId id) {
        return requireSphericalJoint(id).sphericalUpperTwist;
    }

    static synchronized void setSphericalTwistLimits(b3JointId id, float lo, float hi) {
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetTwistLimits(w.recording, id, lo, hi);
        }
        float a = b3MinFloat(lo, hi);
        float b = b3MaxFloat(lo, hi);
        j.sphericalLowerTwist = b3ClampFloat(a, -.99f * B3_PI, .99f * B3_PI);
        j.sphericalUpperTwist = b3ClampFloat(b, -.99f * B3_PI, .99f * B3_PI);
    }

    static synchronized float getSphericalTwistAngle(b3JointId id) {
        return b3GetTwistAngle(sphericalRelative(requireSphericalJoint(id)));
    }

    static synchronized void enableSphericalSpring(b3JointId id, boolean v) {
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointEnableSpring(w.recording, id, v);
        }
        if (v != j.sphericalEnableSpring) {
            j.sphericalSpringImpulse.set(0, 0, 0);
        }
        j.sphericalEnableSpring = v;
    }

    static synchronized boolean isSphericalSpringEnabled(b3JointId id) {
        return requireSphericalJoint(id).sphericalEnableSpring;
    }

    static synchronized void setSphericalHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetSpringHertz(w.recording, id, v);
        }
        j.sphericalHertz = v;
    }

    static synchronized float getSphericalHertz(b3JointId id) {
        return requireSphericalJoint(id).sphericalHertz;
    }

    static synchronized void setSphericalDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetSpringDampingRatio(w.recording, id, v);
        }
        j.sphericalDamping = v;
    }

    static synchronized float getSphericalDamping(b3JointId id) {
        return requireSphericalJoint(id).sphericalDamping;
    }

    static synchronized void setSphericalTarget(b3JointId id, b3Quat q) {
        if (q == null || !b3IsValidQuat(q)) {
            throw new IllegalArgumentException("invalid target");
        }
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetTargetRotation(w.recording, id, q);
        }
        j.sphericalTarget = q.copy();
    }

    static synchronized b3Quat getSphericalTarget(b3JointId id) {
        return requireSphericalJoint(id).sphericalTarget.copy();
    }

    static synchronized void enableSphericalMotor(b3JointId id, boolean v) {
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointEnableMotor(w.recording, id, v);
        }
        if (v != j.sphericalEnableMotor) {
            j.sphericalMotorImpulse.set(0, 0, 0);
        }
        j.sphericalEnableMotor = v;
    }

    static synchronized boolean isSphericalMotorEnabled(b3JointId id) {
        return requireSphericalJoint(id).sphericalEnableMotor;
    }

    static synchronized void setSphericalMotorVelocity(b3JointId id, b3Vec3 v) {
        if (v == null || !b3IsValidVec3(v)) {
            throw new IllegalArgumentException("invalid motor velocity");
        }
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetMotorVelocity(w.recording, id, v);
        }
        j.sphericalMotorVelocity = v.copy();
    }

    static synchronized b3Vec3 getSphericalMotorVelocity(b3JointId id) {
        return requireSphericalJoint(id).sphericalMotorVelocity.copy();
    }

    static synchronized b3Vec3 getSphericalMotorTorque(b3JointId id) {
        JointSlot j = requireSphericalJoint(id);
        return b3MulSV(WORLDS.get(j.worldIndex).lastInvH, j.sphericalMotorImpulse);
    }

    static synchronized void setSphericalMaxMotorTorque(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireSphericalJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordSphericalJointSetMaxMotorTorque(w.recording, id, v);
        }
        j.sphericalMaxMotorTorque = v;
    }

    static synchronized float getSphericalMaxMotorTorque(b3JointId id) {
        return requireSphericalJoint(id).sphericalMaxMotorTorque;
    }

    private static JointSlot requireRevoluteJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_revoluteJoint) {
            throw new IllegalArgumentException("joint is not revolute");
        }
        return j;
    }

    static synchronized void enableRevoluteSpring(b3JointId id, boolean v) {
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointEnableSpring(w.recording, id, v);
        }
        if (v != j.revoluteEnableSpring) {
            j.revoluteSpringImpulse = 0;
        }
        j.revoluteEnableSpring = v;
    }

    static synchronized boolean isRevoluteSpringEnabled(b3JointId id) {
        return requireRevoluteJoint(id).revoluteEnableSpring;
    }

    static synchronized void setRevoluteHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetSpringHertz(w.recording, id, v);
        }
        j.revoluteHertz = v;
    }

    static synchronized float getRevoluteHertz(b3JointId id) {
        return requireRevoluteJoint(id).revoluteHertz;
    }

    static synchronized void setRevoluteDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetSpringDampingRatio(w.recording, id, v);
        }
        j.revoluteDamping = v;
    }

    static synchronized float getRevoluteDamping(b3JointId id) {
        return requireRevoluteJoint(id).revoluteDamping;
    }

    static synchronized void setRevoluteTarget(b3JointId id, float v) {
        if (!b3IsValidFloat(v) || v < -B3_PI || v > B3_PI) {
            throw new IllegalArgumentException("invalid target angle");
        }
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetTargetAngle(w.recording, id, v);
        }
        j.revoluteTarget = v;
    }

    static synchronized float getRevoluteTarget(b3JointId id) {
        return requireRevoluteJoint(id).revoluteTarget;
    }

    // Keep primitive grouping identical to b3MulQuat/b3InvMulQuat; the pi branch is sign-sensitive.
    static synchronized float getRevoluteAngle(b3JointId id) {
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot world = WORLDS.get(j.worldIndex);
        b3Quat bodyA = world.bodies.get(j.bodyA).rotation;
        b3Quat frameA = j.localFrameA.q;
        float axCross = bodyA.v.y * frameA.v.z - bodyA.v.z * frameA.v.y;
        float ayCross = bodyA.v.z * frameA.v.x - bodyA.v.x * frameA.v.z;
        float azCross = bodyA.v.x * frameA.v.y - bodyA.v.y * frameA.v.x;
        float axMixed = axCross + bodyA.s * frameA.v.x;
        float ayMixed = ayCross + bodyA.s * frameA.v.y;
        float azMixed = azCross + bodyA.s * frameA.v.z;
        float ax = axMixed + frameA.s * bodyA.v.x;
        float ay = ayMixed + frameA.s * bodyA.v.y;
        float az = azMixed + frameA.s * bodyA.v.z;
        float aDot = bodyA.v.x * frameA.v.x;
        aDot += bodyA.v.y * frameA.v.y;
        aDot += bodyA.v.z * frameA.v.z;
        float as = bodyA.s * frameA.s - aDot;
        b3Quat bodyB = world.bodies.get(j.bodyB).rotation;
        b3Quat frameB = j.localFrameB.q;
        float bxCross = bodyB.v.y * frameB.v.z - bodyB.v.z * frameB.v.y;
        float byCross = bodyB.v.z * frameB.v.x - bodyB.v.x * frameB.v.z;
        float bzCross = bodyB.v.x * frameB.v.y - bodyB.v.y * frameB.v.x;
        float bxMixed = bxCross + bodyB.s * frameB.v.x;
        float byMixed = byCross + bodyB.s * frameB.v.y;
        float bzMixed = bzCross + bodyB.s * frameB.v.z;
        float bx = bxMixed + frameB.s * bodyB.v.x;
        float by = byMixed + frameB.s * bodyB.v.y;
        float bz = bzMixed + frameB.s * bodyB.v.z;
        float bDot = bodyB.v.x * frameB.v.x;
        bDot += bodyB.v.y * frameB.v.y;
        bDot += bodyB.v.z * frameB.v.z;
        float bs = bodyB.s * frameB.s - bDot;
        float frameDot = ax * bx;
        frameDot += ay * by;
        frameDot += az * bz;
        frameDot += as * bs;
        if (frameDot < 0) {
            bx = -bx;
            by = -by;
            bz = -bz;
            bs = -bs;
        }
        float relativeCrossZ = bx * ay - by * ax;
        float relativeMixedZ = relativeCrossZ + as * bz;
        float relativeZ = relativeMixedZ - bs * az;
        float relativeDot = ax * bx;
        relativeDot += ay * by;
        relativeDot += az * bz;
        float relativeS = as * bs + relativeDot;
        float twist = relativeS < 0 ? b3Atan2(-relativeZ, -relativeS) : b3Atan2(relativeZ, relativeS);
        return 2.0f * twist;
    }

    static synchronized void enableRevoluteLimit(b3JointId id, boolean v) {
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointEnableLimit(w.recording, id, v);
        }
        if (v != j.revoluteEnableLimit) {
            j.revoluteLowerImpulse = j.revoluteUpperImpulse = 0;
        }
        j.revoluteEnableLimit = v;
    }

    static synchronized boolean isRevoluteLimitEnabled(b3JointId id) {
        return requireRevoluteJoint(id).revoluteEnableLimit;
    }

    static synchronized float getRevoluteLower(b3JointId id) {
        return requireRevoluteJoint(id).revoluteLowerAngle;
    }

    static synchronized float getRevoluteUpper(b3JointId id) {
        return requireRevoluteJoint(id).revoluteUpperAngle;
    }

    static synchronized void setRevoluteLimits(b3JointId id, float lo, float hi) {
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetLimits(w.recording, id, lo, hi);
        }
        float a = b3MinFloat(lo, hi);
        float b = b3MaxFloat(lo, hi);
        j.revoluteLowerAngle = b3ClampFloat(a, -.99f * B3_PI, .99f * B3_PI);
        j.revoluteUpperAngle = b3ClampFloat(b, -.99f * B3_PI, .99f * B3_PI);
    }

    static synchronized void enableRevoluteMotor(b3JointId id, boolean v) {
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointEnableMotor(w.recording, id, v);
        }
        if (v != j.revoluteEnableMotor) {
            j.revoluteMotorImpulse = 0;
        }
        j.revoluteEnableMotor = v;
    }

    static synchronized boolean isRevoluteMotorEnabled(b3JointId id) {
        return requireRevoluteJoint(id).revoluteEnableMotor;
    }

    static synchronized void setRevoluteMotorSpeed(b3JointId id, float v) {
        if (!b3IsValidFloat(v)) {
            throw new IllegalArgumentException("invalid speed");
        }
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetMotorSpeed(w.recording, id, v);
        }
        j.revoluteMotorSpeed = v;
    }

    static synchronized float getRevoluteMotorSpeed(b3JointId id) {
        return requireRevoluteJoint(id).revoluteMotorSpeed;
    }

    static synchronized float getRevoluteMotorTorque(b3JointId id) {
        JointSlot j = requireRevoluteJoint(id);
        return WORLDS.get(j.worldIndex).lastInvH * j.revoluteMotorImpulse;
    }

    private static void checkSpringRecording(WorldSlot world, float torque) {
        if (!world.revised && world.recording != null && torque != Float.MAX_VALUE) {
            throw new IllegalStateException("Recording 6.9 cannot store a revolute spring torque limit");
        }
    }

    static synchronized void setRevoluteMaxSpringTorque(b3JointId id, float torque) {
        checkJointParameter(torque);
        JointSlot joint = requireRevoluteJoint(id);
        checkSpringRecording(WORLDS.get(joint.worldIndex), torque);
        joint.revoluteMaxSpringTorque = torque;
        b3Recording recording = WORLDS.get(id.world0).recording;
        if (recording != null && recording.revised) {
            B3RecordingPort.recordRevoluteJointSetMaxSpringTorque(recording, id, torque);
        }
    }

    static synchronized float getRevoluteMaxSpringTorque(b3JointId id) {
        return requireRevoluteJoint(id).revoluteMaxSpringTorque;
    }

    static synchronized void setRevoluteMaxMotorTorque(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireRevoluteJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordRevoluteJointSetMaxMotorTorque(w.recording, id, v);
        }
        j.revoluteMaxMotorTorque = v;
    }

    static synchronized float getRevoluteMaxMotorTorque(b3JointId id) {
        return requireRevoluteJoint(id).revoluteMaxMotorTorque;
    }

    private static JointSlot requirePrismaticJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_prismaticJoint) {
            throw new IllegalArgumentException("joint is not prismatic");
        }
        return j;
    }

    static synchronized void enablePrismaticSpring(b3JointId id, boolean v) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointEnableSpring(w.recording, id, v);
        }
        if (v != j.prismaticEnableSpring) {
            j.prismaticSpringImpulse = 0;
        }
        j.prismaticEnableSpring = v;
    }

    static synchronized boolean isPrismaticSpringEnabled(b3JointId id) {
        return requirePrismaticJoint(id).prismaticEnableSpring;
    }

    static synchronized void setPrismaticHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetSpringHertz(w.recording, id, v);
        }
        j.prismaticHertz = v;
    }

    static synchronized float getPrismaticHertz(b3JointId id) {
        return requirePrismaticJoint(id).prismaticHertz;
    }

    static synchronized void setPrismaticDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetSpringDampingRatio(w.recording, id, v);
        }
        j.prismaticDamping = v;
    }

    static synchronized float getPrismaticDamping(b3JointId id) {
        return requirePrismaticJoint(id).prismaticDamping;
    }

    static synchronized void setPrismaticTarget(b3JointId id, float v) {
        if (!b3IsValidFloat(v)) {
            throw new IllegalArgumentException("invalid target");
        }
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetTargetTranslation(w.recording, id, v);
        }
        j.prismaticTarget = v;
    }

    static synchronized float getPrismaticTarget(b3JointId id) {
        return requirePrismaticJoint(id).prismaticTarget;
    }

    static synchronized void enablePrismaticLimit(b3JointId id, boolean v) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointEnableLimit(w.recording, id, v);
        }
        if (v != j.prismaticEnableLimit) {
            j.prismaticLowerImpulse = j.prismaticUpperImpulse = 0;
        }
        j.prismaticEnableLimit = v;
    }

    static synchronized boolean isPrismaticLimitEnabled(b3JointId id) {
        return requirePrismaticJoint(id).prismaticEnableLimit;
    }

    static synchronized float getPrismaticLower(b3JointId id) {
        return requirePrismaticJoint(id).prismaticLower;
    }

    static synchronized float getPrismaticUpper(b3JointId id) {
        return requirePrismaticJoint(id).prismaticUpper;
    }

    static synchronized void setPrismaticLimits(b3JointId id, float lo, float hi) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetLimits(w.recording, id, lo, hi);
        }
        j.prismaticLower = b3MinFloat(lo, hi);
        j.prismaticUpper = b3MaxFloat(lo, hi);
    }

    static synchronized void enablePrismaticMotor(b3JointId id, boolean v) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointEnableMotor(w.recording, id, v);
        }
        if (v != j.prismaticEnableMotor) {
            j.prismaticMotorImpulse = 0;
        }
        j.prismaticEnableMotor = v;
    }

    static synchronized boolean isPrismaticMotorEnabled(b3JointId id) {
        return requirePrismaticJoint(id).prismaticEnableMotor;
    }

    static synchronized void setPrismaticMotorSpeed(b3JointId id, float v) {
        if (!b3IsValidFloat(v)) {
            throw new IllegalArgumentException("invalid speed");
        }
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetMotorSpeed(w.recording, id, v);
        }
        j.prismaticMotorSpeed = v;
    }

    static synchronized float getPrismaticMotorSpeed(b3JointId id) {
        return requirePrismaticJoint(id).prismaticMotorSpeed;
    }

    static synchronized void setPrismaticMaxMotorForce(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordPrismaticJointSetMaxMotorForce(w.recording, id, v);
        }
        j.prismaticMaxMotorForce = v;
    }

    static synchronized float getPrismaticMaxMotorForce(b3JointId id) {
        return requirePrismaticJoint(id).prismaticMaxMotorForce;
    }

    static synchronized float getPrismaticMotorForce(b3JointId id) {
        JointSlot j = requirePrismaticJoint(id);
        return WORLDS.get(j.worldIndex).lastInvH * j.prismaticMotorImpulse;
    }

    static synchronized float getPrismaticTranslation(b3JointId id) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        b3Vec3 axis = b3RotateVector(a.rotation, b3RotateVector(j.localFrameA.q, b3Vec3_axisX));
        b3Vec3 anchorA = b3RotateVector(a.rotation, j.localFrameA.p);
        b3Vec3 anchorB = b3RotateVector(b.rotation, j.localFrameB.p);
        b3Vec3 d = b3Add(b3Sub(b.position, a.position), b3Sub(anchorB, anchorA));
        return b3Dot(d, axis);
    }

    static synchronized float getPrismaticSpeed(b3JointId id) {
        JointSlot j = requirePrismaticJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        b3Vec3 axis = b3RotateVector(a.rotation, b3RotateVector(j.localFrameA.q, b3Vec3_axisX));
        b3Vec3 rA = b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter));
        b3Vec3 rB = b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter));
        b3Vec3 d = b3Add(b3Sub(b.worldCenter, a.worldCenter), b3Sub(rB, rA));
        b3Vec3 vA = a.awake ? a.linearVelocity : new b3Vec3();
        b3Vec3 vB = b.awake ? b.linearVelocity : new b3Vec3();
        b3Vec3 wA = a.awake ? a.angularVelocity : new b3Vec3();
        b3Vec3 wB = b.awake ? b.angularVelocity : new b3Vec3();
        b3Vec3 vRel = b3Sub(b3Add(vB, b3Cross(wB, rB)), b3Add(vA, b3Cross(wA, rA)));
        return b3Dot(d, b3Cross(wA, axis)) + b3Dot(axis, vRel);
    }

    private static JointSlot requireWheelJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_wheelJoint) {
            throw new IllegalArgumentException("joint is not wheel");
        }
        return j;
    }

    static synchronized void enableWheelSuspension(b3JointId id, boolean v) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointEnableSuspension(w.recording, id, v);
        }
        if (v != j.wheelEnableSuspensionSpring) {
            j.wheelSuspensionSpringImpulse = 0;
        }
        j.wheelEnableSuspensionSpring = v;
    }

    static synchronized boolean isWheelSuspensionEnabled(b3JointId id) {
        return requireWheelJoint(id).wheelEnableSuspensionSpring;
    }

    static synchronized void setWheelSuspensionHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSuspensionHertz(w.recording, id, v);
        }
        j.wheelSuspensionHertz = v;
    }

    static synchronized float getWheelSuspensionHertz(b3JointId id) {
        return requireWheelJoint(id).wheelSuspensionHertz;
    }

    static synchronized void setWheelSuspensionDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSuspensionDampingRatio(w.recording, id, v);
        }
        j.wheelSuspensionDamping = v;
    }

    static synchronized float getWheelSuspensionDamping(b3JointId id) {
        return requireWheelJoint(id).wheelSuspensionDamping;
    }

    static synchronized void enableWheelSuspensionLimit(b3JointId id, boolean v) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointEnableSuspensionLimit(w.recording, id, v);
        }
        if (v != j.wheelEnableSuspensionLimit) {
            j.wheelLowerSuspensionImpulse = j.wheelUpperSuspensionImpulse = 0;
        }
        j.wheelEnableSuspensionLimit = v;
    }

    static synchronized boolean isWheelSuspensionLimitEnabled(b3JointId id) {
        return requireWheelJoint(id).wheelEnableSuspensionLimit;
    }

    static synchronized float getWheelLowerSuspensionLimit(b3JointId id) {
        return requireWheelJoint(id).wheelLowerSuspensionLimit;
    }

    static synchronized float getWheelUpperSuspensionLimit(b3JointId id) {
        return requireWheelJoint(id).wheelUpperSuspensionLimit;
    }

    static synchronized void setWheelSuspensionLimits(b3JointId id, float lo, float hi) {
        if (lo > hi) {
            throw new IllegalArgumentException("invalid suspension limits");
        }
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSuspensionLimits(w.recording, id, lo, hi);
        }
        if (lo != j.wheelLowerSuspensionLimit || hi != j.wheelUpperSuspensionLimit) {
            j.wheelLowerSuspensionLimit = lo;
            j.wheelUpperSuspensionLimit = hi;
            j.wheelLowerSuspensionImpulse = j.wheelUpperSuspensionImpulse = 0;
        }
    }

    static synchronized void enableWheelSpinMotor(b3JointId id, boolean v) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointEnableSpinMotor(w.recording, id, v);
        }
        if (v != j.wheelEnableSpinMotor) {
            j.wheelSpinImpulse = 0;
        }
        j.wheelEnableSpinMotor = v;
    }

    static synchronized boolean isWheelSpinMotorEnabled(b3JointId id) {
        return requireWheelJoint(id).wheelEnableSpinMotor;
    }

    static synchronized void setWheelSpinMotorSpeed(b3JointId id, float v) {
        if (!b3IsValidFloat(v)) {
            throw new IllegalArgumentException("invalid speed");
        }
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSpinMotorSpeed(w.recording, id, v);
        }
        j.wheelSpinSpeed = v;
    }

    static synchronized float getWheelSpinMotorSpeed(b3JointId id) {
        return requireWheelJoint(id).wheelSpinSpeed;
    }

    static synchronized void setWheelMaxSpinTorque(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetMaxSpinTorque(w.recording, id, v);
        }
        j.wheelMaxSpinTorque = v;
    }

    static synchronized float getWheelMaxSpinTorque(b3JointId id) {
        return requireWheelJoint(id).wheelMaxSpinTorque;
    }

    static synchronized float getWheelSpinTorque(b3JointId id) {
        JointSlot j = requireWheelJoint(id);
        return WORLDS.get(j.worldIndex).lastInvH * j.wheelSpinImpulse;
    }

    static synchronized float getWheelSpinSpeed(b3JointId id) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        b3Quat qB = b3MulQuat(b.rotation, j.localFrameB.q);
        b3Vec3 axis = b3RotateVector(qB, b3Vec3_axisZ);
        b3Vec3 wA = a.awake ? a.angularVelocity : new b3Vec3();
        b3Vec3 wB = b.awake ? b.angularVelocity : new b3Vec3();
        return b3Dot(b3Sub(wB, wA), axis);
    }

    static synchronized void enableWheelSteering(b3JointId id, boolean v) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointEnableSteering(w.recording, id, v);
        }
        if (v != j.wheelEnableSteering) {
            j.wheelAngularImpulse.set(0, 0);
            j.wheelSteeringSpringImpulse = 0.0f;
            j.wheelLowerSteeringImpulse = 0.0f;
            j.wheelUpperSteeringImpulse = 0.0f;
        }
        j.wheelEnableSteering = v;
    }

    static synchronized boolean isWheelSteeringEnabled(b3JointId id) {
        return requireWheelJoint(id).wheelEnableSteering;
    }

    static synchronized void setWheelSteeringHertz(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSteeringHertz(w.recording, id, v);
        }
        j.wheelSteeringHertz = v;
    }

    static synchronized float getWheelSteeringHertz(b3JointId id) {
        return requireWheelJoint(id).wheelSteeringHertz;
    }

    static synchronized void setWheelSteeringDamping(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSteeringDampingRatio(w.recording, id, v);
        }
        j.wheelSteeringDamping = v;
    }

    static synchronized float getWheelSteeringDamping(b3JointId id) {
        return requireWheelJoint(id).wheelSteeringDamping;
    }

    static synchronized void setWheelMaxSteeringTorque(b3JointId id, float v) {
        checkJointParameter(v);
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetMaxSteeringTorque(w.recording, id, v);
        }
        j.wheelMaxSteeringTorque = v;
    }

    static synchronized float getWheelMaxSteeringTorque(b3JointId id) {
        return requireWheelJoint(id).wheelMaxSteeringTorque;
    }

    static synchronized void enableWheelSteeringLimit(b3JointId id, boolean v) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointEnableSteeringLimit(w.recording, id, v);
        }
        if (v != j.wheelEnableSteeringLimit) {
            j.wheelLowerSteeringImpulse = j.wheelUpperSteeringImpulse = 0;
        }
        j.wheelEnableSteeringLimit = v;
    }

    static synchronized boolean isWheelSteeringLimitEnabled(b3JointId id) {
        return requireWheelJoint(id).wheelEnableSteeringLimit;
    }

    static synchronized float getWheelLowerSteeringLimit(b3JointId id) {
        return requireWheelJoint(id).wheelLowerSteeringLimit;
    }

    static synchronized float getWheelUpperSteeringLimit(b3JointId id) {
        return requireWheelJoint(id).wheelUpperSteeringLimit;
    }

    static synchronized void setWheelSteeringLimits(b3JointId id, float lo, float hi) {
        if (lo > hi) {
            throw new IllegalArgumentException("invalid steering limits");
        }
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetSteeringLimits(w.recording, id, lo, hi);
        }
        j.wheelLowerSteeringLimit = lo;
        j.wheelUpperSteeringLimit = hi;
    }

    static synchronized void setWheelTargetSteeringAngle(b3JointId id, float v) {
        if (!b3IsValidFloat(v)) {
            throw new IllegalArgumentException("invalid steering angle");
        }
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordWheelJointSetTargetSteeringAngle(w.recording, id, v);
        }
        j.wheelTargetSteeringAngle = v;
    }

    static synchronized float getWheelTargetSteeringAngle(b3JointId id) {
        return requireWheelJoint(id).wheelTargetSteeringAngle;
    }

    static synchronized float getWheelSteeringTorque(b3JointId id) {
        JointSlot j = requireWheelJoint(id);
        return WORLDS.get(j.worldIndex).lastInvH * j.wheelSteeringSpringImpulse;
    }

    static synchronized float getWheelSteeringAngle(b3JointId id) {
        JointSlot j = requireWheelJoint(id);
        WorldSlot w = WORLDS.get(j.worldIndex);
        BodySlot a = w.bodies.get(j.bodyA);
        BodySlot b = w.bodies.get(j.bodyB);
        b3Matrix3 ma = b3MakeMatrixFromQuat(b3MulQuat(a.rotation, j.localFrameA.q));
        b3Matrix3 mb = b3MakeMatrixFromQuat(b3MulQuat(b.rotation, j.localFrameB.q));
        return b3Atan2(-b3Dot(mb.cz, ma.cy), b3Dot(mb.cz, ma.cz));
    }

    static synchronized int getBodyContactCapacity(b3BodyId id) {
        return requireBody(id).contactIndices.size();
    }

    static synchronized int getBodyContactData(b3BodyId id, b3ContactData[] output, int capacity) {
        BodySlot b = requireBody(id);
        if (output == null) {
            throw new NullPointerException("output");
        }
        int count = 0;
        for (int ci : b.contactIndices) {
            if (count >= capacity || count >= output.length) {
                break;
            }
            ContactSlot c = WORLDS.get(b.worldIndex).contacts.get(ci);
            if (c.alive && c.touching) {
                output[count++] = getContactData(new b3ContactId(c.index + 1, c.worldIndex, c.generation));
            }
        }
        return count;
    }

    static synchronized b3ShapeId createSphereShape(b3BodyId bodyId, b3ShapeDef def, b3Sphere sphere) {
        if (sphere == null || !b3IsValidVec3(sphere.center) || !b3IsValidFloat(sphere.radius)
                || sphere.radius < 0.0f) {
            throw new IllegalArgumentException("invalid sphere");
        }
        b3ShapeId id = createShape(bodyId, def, b3_sphereShape, new b3Sphere(sphere.center, sphere.radius));
        WorldSlot world = WORLDS.get(requireBody(bodyId).worldIndex);
        if (world.recording != null && id.index1 != 0) {
            B3RecordingPort.recordCreateSphere(world.recording, bodyId, def, sphere, id);
        }
        return id;
    }

    static synchronized b3ShapeId createCapsuleShape(b3BodyId bodyId, b3ShapeDef def, b3Capsule capsule) {
        if (capsule == null || !b3IsValidVec3(capsule.center1) || !b3IsValidVec3(capsule.center2)
                || !b3IsValidFloat(capsule.radius) || capsule.radius < 0.0f) {
            throw new IllegalArgumentException("invalid capsule");
        }
        b3ShapeId id;
        if (b3DistanceSquared(capsule.center1, capsule.center2) <= B3_LINEAR_SLOP() * B3_LINEAR_SLOP()) {
            b3Sphere sphere = new b3Sphere(b3Lerp(capsule.center1, capsule.center2, 0.5f), capsule.radius);
            id = createShape(bodyId, def, b3_sphereShape, sphere);
        } else {
            id = createShape(bodyId, def, b3_capsuleShape,
                    new b3Capsule(capsule.center1, capsule.center2, capsule.radius));
        }
        WorldSlot world = WORLDS.get(requireBody(bodyId).worldIndex);
        if (world.recording != null && id.index1 != 0) {
            B3RecordingPort.recordCreateCapsule(world.recording, bodyId, def, capsule, id);
        }
        return id;
    }

    static synchronized b3ShapeId createHullShape(b3BodyId bodyId, b3ShapeDef def, b3HullData hull) {
        if (hull == null || hull.vertexCount < 4 || hull.hash == 0) {
            throw new IllegalArgumentException("invalid hull");
        }
        validateShapeDef(def);
        WorldSlot world = WORLDS.get(requireBody(bodyId).worldIndex);
        b3HullData shared = acquireHull(world, hull, false);
        b3ShapeId id = createShape(bodyId, def, b3_hullShape, shared);
        if (world.recording != null && id.index1 != 0) {
            ShapeSlot shape = world.shapes.get(id.index1 - 1);
            int geometryId = B3RecordingPort.internGeometry(world.recording, 0,
                    B3HullFormat.write(shape.hull, false));
            B3RecordingPort.recordCreateHull(world.recording, bodyId, def, geometryId, id);
        }
        return id;
    }

    static synchronized b3ShapeId createTransformedHullShape(b3BodyId bodyId, b3ShapeDef def, b3HullData hull,
            b3Transform transform, b3Vec3 scale) {
        if (hull == null || transform == null || scale == null || hull.vertexCount < 4 || hull.hash == 0
                || !b3IsValidTransform(transform) || !b3IsValidVec3(scale)) {
            throw new IllegalArgumentException("invalid transformed hull");
        }
        validateShapeDef(def);
        BodySlot body = requireBody(bodyId);
        b3HullData baked = b3CloneAndTransformHull(hull, transform, scale);
        if (baked == null) {
            return new b3ShapeId();
        }
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3HullData shared = acquireHull(world, baked, true);
        b3ShapeId id = createShape(bodyId, def, b3_hullShape, shared);
        if (world.recording != null && id.index1 != 0) {
            ShapeSlot shape = world.shapes.get(id.index1 - 1);
            int geometryId = B3RecordingPort.internGeometry(world.recording, 0,
                    B3HullFormat.write(shape.hull, false));
            B3RecordingPort.recordCreateHull(world.recording, bodyId, def, geometryId, id);
        }
        return id;
    }

    static synchronized b3ShapeId createMeshShape(b3BodyId bodyId, b3ShapeDef def, b3MeshData mesh,
            b3Vec3 scale) {
        if (mesh == null || scale == null || mesh.hash == 0 || mesh.triangleCount < 1
                || !b3IsValidVec3(scale)) {
            throw new IllegalArgumentException("invalid mesh");
        }
        b3ShapeId id = createShape(bodyId, def, b3_meshShape, new b3Mesh(mesh, b3SafeScale(scale)));
        WorldSlot world = WORLDS.get(requireBody(bodyId).worldIndex);
        if (world.recording != null && id.index1 != 0) {
            ShapeSlot shape = world.shapes.get(id.index1 - 1);
            int geometryId = B3RecordingPort.internGeometry(world.recording, 1,
                    B3MeshFormat.write(shape.mesh.data, false, world.revised));
            B3RecordingPort.recordCreateMesh(world.recording, bodyId, def, geometryId, shape.mesh.scale, id);
        }
        return id;
    }

    static synchronized b3ShapeId createHeightFieldShape(b3BodyId bodyId, b3ShapeDef def,
            b3HeightFieldData heightField) {
        BodySlot body = requireBody(bodyId);
        if (heightField == null || heightField.hash == 0) {
            throw new IllegalArgumentException("invalid height field");
        }
        if (body.type != b3_staticBody) {
            return new b3ShapeId();
        }
        b3ShapeId id = createShape(bodyId, def, b3_heightShape, heightField);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null && id.index1 != 0) {
            int geometryId = B3RecordingPort.internGeometry(world.recording, 2,
                    B3HeightFieldFormat.write(heightField, false, world.revised));
            B3RecordingPort.recordCreateHeightField(world.recording, bodyId, def, geometryId, id);
        }
        return id;
    }

    static synchronized b3ShapeId createCompoundShape(b3BodyId bodyId, b3ShapeDef def,
            b3CompoundData compound) {
        BodySlot body = requireBody(bodyId);
        if (compound == null || compound.tree == null) {
            throw new IllegalArgumentException("invalid compound");
        }
        if (body.type != b3_staticBody || def.isSensor) {
            return new b3ShapeId();
        }
        b3ShapeId id = createShape(bodyId, def, b3_compoundShape, compound);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null && id.index1 != 0) {
            int geometryId = B3RecordingPort.internGeometry(world.recording, 3,
                    B3CompoundFormat.write(compound, world.revised));
            B3RecordingPort.recordCreateCompound(world.recording, bodyId, def, geometryId, id);
        }
        return id;
    }

    static synchronized void destroyShape(b3ShapeId shapeId, boolean updateMass) {
        ShapeSlot shape = getShapeUnsafe(shapeId);
        if (shape == null) {
            return;
        }
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordDestroyShape(world.recording, shapeId, updateMass);
        }
        BodySlot body = world.bodies.get(shape.bodyIndex);
        destroyShapeInternal(world, body, shape.index);
        if (updateMass) {
            updateBodyMass(world, body);
        } else {
            body.dirtyMass = true;
        }
    }

    static synchronized boolean isShapeValid(b3ShapeId shapeId) {
        return getShapeUnsafe(shapeId) != null;
    }

    static synchronized int getShapeType(b3ShapeId shapeId) {
        return requireShape(shapeId).type;
    }

    static synchronized boolean isShapeSensor(b3ShapeId shapeId) {
        return requireShape(shapeId).sensor;
    }

    static synchronized void setShapeName(b3ShapeId shapeId, String name) {
        ShapeSlot shape = requireShape(shapeId);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetName(world.recording, shapeId, name);
        }
        shape.nameId = addName(world, name);
        shape.name = findName(world, shape.nameId);
    }

    static synchronized String getShapeName(b3ShapeId shapeId) {
        return requireShape(shapeId).name;
    }

    static synchronized void setShapeUserData(b3ShapeId shapeId, Object value) {
        requireShape(shapeId).userData = value;
    }

    static synchronized Object getShapeUserData(b3ShapeId shapeId) {
        return requireShape(shapeId).userData;
    }

    static synchronized float getShapeDensity(b3ShapeId shapeId) {
        return requireShape(shapeId).density;
    }

    static synchronized void setShapeDensity(b3ShapeId shapeId, float density, boolean updateMass) {
        if (!b3IsValidFloat(density) || density < 0) {
            throw new IllegalArgumentException("invalid density");
        }
        ShapeSlot s = requireShape(shapeId);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeSetDensity(w.recording, shapeId, density, updateMass);
        }
        if (s.density == density) {
            return;
        }
        s.density = density;
        BodySlot body = w.bodies.get(s.bodyIndex);
        if (updateMass) {
            updateBodyMass(w, body);
        } else {
            body.dirtyMass = true;
        }
    }

    static synchronized float getShapeFriction(b3ShapeId shapeId) {
        return requireShape(shapeId).material.friction;
    }

    static synchronized void setShapeFriction(b3ShapeId shapeId, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid friction");
        }
        ShapeSlot s = requireShape(shapeId);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeSetFriction(w.recording, shapeId, value);
        }
        s.material.friction = value;
    }

    static synchronized float getShapeRestitution(b3ShapeId shapeId) {
        return requireShape(shapeId).material.restitution;
    }

    static synchronized void setShapeRestitution(b3ShapeId shapeId, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid restitution");
        }
        ShapeSlot s = requireShape(shapeId);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeSetRestitution(w.recording, shapeId, value);
        }
        s.material.restitution = value;
    }

    static synchronized b3SurfaceMaterial getShapeMaterial(b3ShapeId shapeId) {
        return requireShape(shapeId).material.copy();
    }

    static synchronized void setShapeMaterial(b3ShapeId shapeId, b3SurfaceMaterial value) {
        if (value == null) {
            throw new NullPointerException("material");
        }
        ShapeSlot s = requireShape(shapeId);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeSetSurfaceMaterial(w.recording, shapeId, value);
        }
        s.material = value.copy();
    }

    static synchronized int getShapeMaterialCount(b3ShapeId shapeId) {
        return requireShape(shapeId).materials.length;
    }

    static synchronized void setShapeMeshMaterial(b3ShapeId shapeId, b3SurfaceMaterial value, int index) {
        if (value == null) {
            throw new NullPointerException("material");
        }
        ShapeSlot shape = requireShape(shapeId);
        if (shape.type == b3_compoundShape || index < 0 || index >= shape.materials.length) {
            throw new IllegalArgumentException("invalid material index");
        }
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetMeshMaterial(world.recording, shapeId, value, index);
        }
        shape.materials[index] = value.copy();
        if (index == 0) {
            shape.material = shape.materials[0];
        }
    }

    static synchronized b3SurfaceMaterial getShapeMeshMaterial(b3ShapeId shapeId, int index) {
        ShapeSlot shape = requireShape(shapeId);
        if (index < 0 || index >= shape.materials.length) {
            throw new IllegalArgumentException("invalid material index");
        }
        return shape.materials[index].copy();
    }

    static synchronized b3Filter getShapeFilter(b3ShapeId shapeId) {
        return requireShape(shapeId).filter.copy();
    }

    static synchronized void setShapeFilter(b3ShapeId shapeId, b3Filter value, boolean invokeContacts) {
        if (value == null) {
            throw new NullPointerException("filter");
        }
        ShapeSlot s = requireShape(shapeId);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeSetFilter(w.recording, shapeId, value, invokeContacts);
        }
        if (s.filter.categoryBits == value.categoryBits && s.filter.maskBits == value.maskBits
                && s.filter.groupIndex == value.groupIndex) {
            return;
        }
        s.filter = value.copy();
        if (invokeContacts) {
            for (int i = w.contacts.size() - 1; i >= 0; --i) {
                ContactSlot c = w.contacts.get(i);
                if (c != null && c.alive && (c.shapeA == s.index || c.shapeB == s.index)) {
                    destroyContact(w, i);
                }
            }
            if (s.proxyKey != B3_NULL_INDEX) {
                int type = B3_PROXY_TYPE(s.proxyKey);
                destroyShapeProxy(w, s);
                BodySlot b = w.bodies.get(s.bodyIndex);
                createShapeProxy(w, b, s, true);
            }
        }
    }

    static synchronized void enableShapeSensorEvents(b3ShapeId id, boolean flag) {
        ShapeSlot s = requireShape(id);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeEnableSensorEvents(w.recording, id, flag);
        }
        s.enableSensorEvents = flag;
    }

    static synchronized boolean areShapeSensorEventsEnabled(b3ShapeId id) {
        return requireShape(id).enableSensorEvents;
    }

    static synchronized void enableShapeContactEvents(b3ShapeId id, boolean flag) {
        ShapeSlot s = requireShape(id);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeEnableContactEvents(w.recording, id, flag);
        }
        s.enableContactEvents = flag;
    }

    static synchronized boolean areShapeContactEventsEnabled(b3ShapeId id) {
        return requireShape(id).enableContactEvents;
    }

    static synchronized void enableShapePreSolveEvents(b3ShapeId id, boolean flag) {
        ShapeSlot s = requireShape(id);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeEnablePreSolveEvents(w.recording, id, flag);
        }
        s.enablePreSolveEvents = flag;
    }

    static synchronized boolean areShapePreSolveEventsEnabled(b3ShapeId id) {
        return requireShape(id).enablePreSolveEvents;
    }

    static synchronized void enableShapeHitEvents(b3ShapeId id, boolean flag) {
        ShapeSlot s = requireShape(id);
        WorldSlot w = WORLDS.get(s.worldIndex);
        if (w.recording != null) {
            B3RecordingPort.recordShapeEnableHitEvents(w.recording, id, flag);
        }
        s.enableHitEvents = flag;
    }

    static synchronized boolean areShapeHitEventsEnabled(b3ShapeId id) {
        return requireShape(id).enableHitEvents;
    }

    static synchronized b3BodyId getShapeBody(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        BodySlot b = WORLDS.get(s.worldIndex).bodies.get(s.bodyIndex);
        return new b3BodyId(b.index + 1, b.worldIndex, b.generation);
    }

    static synchronized b3WorldId getShapeWorld(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        WorldSlot w = WORLDS.get(s.worldIndex);
        return new b3WorldId(w.index + 1, w.generation);
    }

    static synchronized b3AABB getShapeAabb(b3ShapeId id) {
        return requireShape(id).aabb.copy();
    }

    static synchronized b3MassData computeShapeMass(b3ShapeId id) {
        return computeShapeMass(requireShape(id));
    }

    static synchronized b3WorldCastOutput rayCastShape(b3ShapeId id, b3Pos origin, b3Vec3 translation) {
        if (origin == null || translation == null || !b3IsValidPosition(origin)
                || !b3IsValidVec3(translation)) {
            throw new IllegalArgumentException("invalid ray cast");
        }
        ShapeSlot shape = requireShape(id);
        BodySlot body = WORLDS.get(shape.worldIndex).bodies.get(shape.bodyIndex);
        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
        b3CastOutput local = rayCastShape(shape, transform,
                new b3RayCastInput(new b3Vec3(), translation, 1.0f));
        b3WorldCastOutput output = new b3WorldCastOutput();
        output.normal = local.normal.copy();
        output.point = b3OffsetPos(origin, local.point);
        output.fraction = local.fraction;
        output.iterations = local.iterations;
        output.triangleIndex = local.triangleIndex;
        output.childIndex = local.childIndex;
        output.materialIndex = local.materialIndex;
        output.hit = local.hit;
        return output;
    }

    static synchronized b3Vec3 getShapeClosestPoint(b3ShapeId id, b3Vec3 target) {
        if (target == null || !b3IsValidVec3(target)) {
            throw new IllegalArgumentException("invalid target");
        }
        ShapeSlot shape = requireShape(id);
        if (!isConvex(shape)) {
            throw new IllegalArgumentException("closest point requires a convex shape");
        }
        BodySlot body = WORLDS.get(shape.worldIndex).bodies.get(shape.bodyIndex);
        b3Transform transform = new b3Transform(new b3Vec3(body.position), body.rotation);
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = shapeProxy(shape);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { target }, 1, 0.0f);
        input.transform = b3InvMulTransforms(transform, b3Transform_identity);
        input.useRadii = true;
        b3DistanceOutput output = b3ShapeDistance(input, new b3SimplexCache(), null, 0);
        return b3TransformPoint(transform, output.pointA);
    }

    static synchronized b3Sphere getShapeSphere(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        if (s.type != b3_sphereShape) {
            throw new IllegalArgumentException("shape is not a sphere");
        }
        return new b3Sphere(s.sphere.center, s.sphere.radius);
    }

    static synchronized b3Capsule getShapeCapsule(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        if (s.type != b3_capsuleShape) {
            throw new IllegalArgumentException("shape is not a capsule");
        }
        return new b3Capsule(s.capsule.center1, s.capsule.center2, s.capsule.radius);
    }

    static synchronized void setShapeSphere(b3ShapeId id, b3Sphere sphere) {
        if (sphere == null || !b3IsValidVec3(sphere.center) || !b3IsValidFloat(sphere.radius)
                || sphere.radius < 0) {
            throw new IllegalArgumentException("invalid sphere");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetSphere(world.recording, id, sphere);
        }
        releaseShapeGeometry(world, shape);
        shape.type = b3_sphereShape;
        shape.sphere = new b3Sphere(sphere.center, sphere.radius);
        shape.capsule = null;
        shape.hull = null;
        shape.mesh = null;
        shape.heightField = null;
        shape.compound = null;
        shape.aabbMargin = computeShapeMargin(shape);
        resetShapeAfterGeometryChange(world, shape);
    }

    static synchronized void setShapeCapsule(b3ShapeId id, b3Capsule capsule) {
        if (capsule == null || !b3IsValidVec3(capsule.center1) || !b3IsValidVec3(capsule.center2)
                || !b3IsValidFloat(capsule.radius) || capsule.radius < 0) {
            throw new IllegalArgumentException("invalid capsule");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetCapsule(world.recording, id, capsule);
        }
        releaseShapeGeometry(world, shape);
        shape.type = b3_capsuleShape;
        shape.sphere = null;
        shape.capsule = new b3Capsule(capsule.center1, capsule.center2, capsule.radius);
        shape.hull = null;
        shape.mesh = null;
        shape.heightField = null;
        shape.compound = null;
        shape.aabbMargin = computeShapeMargin(shape);
        resetShapeAfterGeometryChange(world, shape);
    }

    static synchronized void setShapeHull(b3ShapeId id, b3HullData hull) {
        if (hull == null || hull.vertexCount < 4 || hull.hash == 0 || !b3IsValidHull(hull)) {
            throw new IllegalArgumentException("invalid hull");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        b3HullData replacement = acquireHull(world, hull, false);
        if (shape.type == b3_hullShape && replacement == shape.hull) {
            releaseHull(world, replacement);
            return;
        }
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetHull(world.recording, id, replacement);
        }
        releaseShapeGeometry(world, shape);
        shape.type = b3_hullShape;
        shape.sphere = null;
        shape.capsule = null;
        shape.hull = replacement;
        shape.mesh = null;
        shape.heightField = null;
        shape.compound = null;
        shape.aabbMargin = computeShapeMargin(shape);
        resetShapeAfterGeometryChange(world, shape);
    }

    static synchronized void setShapeMesh(b3ShapeId id, b3MeshData mesh, b3Vec3 scale) {
        if (mesh == null || scale == null || mesh.hash == 0 || mesh.triangleCount < 1
                || !b3IsValidVec3(scale)) {
            throw new IllegalArgumentException("invalid mesh");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordShapeSetMesh(world.recording, id, mesh, scale);
        }
        releaseShapeGeometry(world, shape);
        shape.type = b3_meshShape;
        shape.sphere = null;
        shape.capsule = null;
        shape.hull = null;
        shape.mesh = new b3Mesh(mesh, b3SafeScale(scale));
        shape.heightField = null;
        shape.compound = null;
        shape.aabbMargin = computeShapeMargin(shape);
        resetShapeAfterGeometryChange(world, shape);
    }

    static synchronized void applyBuoyancy(b3ShapeId id, b3Vec3 normal, b3Pos position,
            float density, b3Vec3 velocity, float linearDrag, float angularDrag, boolean wake) {
        if (normal == null || !b3IsValidVec3(normal) || !B3.b3IsNormalized(normal)
                || position == null || !b3IsValidPosition(position) || velocity == null
                || !b3IsValidVec3(velocity) || !b3IsValidFloat(density) || density < 0.0f
                || !b3IsValidFloat(linearDrag) || linearDrag < 0.0f
                || !b3IsValidFloat(angularDrag) || angularDrag < 0.0f) {
            throw new IllegalArgumentException("Invalid water plane, density, velocity or drag");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        BodySlot body = world.bodies.get(shape.bodyIndex);
        if (world.revised && world.recording != null && world.lastInvDt != 0) {
            B3RecordingPort.recordShapeApplyBuoyancy(world.recording, id, normal, position, density,
                    velocity, linearDrag, angularDrag, wake);
        }
        if (world.lastInvDt == 0.0f || body.type != b3_dynamicBody || !body.enabled
                || (!body.awake && !wake)) {
            return;
        }
        b3Vec3 localNormal = B3.b3InvRotateVector(body.rotation, normal);
        float offset = normal.x * (position.x - body.position.x)
                + normal.y * (position.y - body.position.y) + normal.z * (position.z - body.position.z);
        B3Buoyancy.Volume submerged;
        b3MassData mass = null;
        switch (shape.type) {
            case b3_sphereShape:
                submerged = B3Buoyancy.sphere(shape.sphere, localNormal, offset);
                if (angularDrag > 0.0f) {
                    mass = B3.b3ComputeSphereMass(shape.sphere, 1.0f);
                }
                break;
            case b3_capsuleShape:
                submerged = B3Buoyancy.capsule(shape.capsule, localNormal, offset);
                if (angularDrag > 0.0f) {
                    mass = B3.b3ComputeCapsuleMass(shape.capsule, 1.0f);
                }
                break;
            case b3_hullShape:
                submerged = B3Buoyancy.hull(shape.hull, localNormal, offset);
                if (angularDrag > 0.0f) {
                    mass = B3.b3ComputeHullMass(shape.hull, 1.0f);
                }
                break;
            default:
                return;
        }
        B3Buoyancy.apply(body, submerged, world.gravity, world.lastInvDt, density, velocity,
                linearDrag, angularDrag, mass, wake);
    }

    // Recording 6.9 already supports force and torque. Store the resolved values to preserve
    // exact playback without assigning new opcodes in the old wire format.
    static void applyFluidForces(BodySlot body, b3Vec3 force, b3Vec3 torque, boolean wake) {
        if (WORLDS.get(body.worldIndex).revised) {
            wakeBody(body, wake && !body.awake);
            if (body.awake) {
                body.force = b3Add(body.force, force);
                body.torque = b3Add(body.torque, torque);
            }
            return;
        }
        b3BodyId id = new b3BodyId(body.index + 1, body.worldIndex, body.generation);
        applyBodyForceToCenter(id, force, wake && !body.awake);
        applyBodyTorque(id, torque, false);
    }

    static synchronized void applyShapeWind(b3ShapeId id, b3Vec3 wind, float drag, float lift, float maxSpeed,
            boolean wake) {
        applyShapeWind(id, wind, drag, lift, maxSpeed, wake, false);
    }

    static synchronized void applyShapeWind(b3ShapeId id, b3Vec3 wind, float drag, float lift,
            float maxSpeed, boolean wake, boolean limitEnergy) {
        if (wind == null || !b3IsValidVec3(wind) || !b3IsValidFloat(drag) || !b3IsValidFloat(lift)
                || !b3IsValidFloat(maxSpeed)) {
            throw new IllegalArgumentException("invalid wind");
        }
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (limitEnergy && world.lastInvDt == 0.0f) {
            return;
        }
        if (world.revised && !limitEnergy && world.recording != null) {
            throw new IllegalStateException("Recording 9.11 requires the wind overload without a speed cap");
        }
        if (world.recording != null && (world.revised || !limitEnergy)) {
            B3RecordingPort.recordShapeApplyWind(world.recording, id, wind, drag, lift, maxSpeed, wake);
        }
        if (shape.type != b3_sphereShape && shape.type != b3_capsuleShape && shape.type != b3_hullShape) {
            return;
        }
        BodySlot body = world.bodies.get(shape.bodyIndex);
        if (body.type != b3_dynamicBody || !body.enabled || !body.awake && !wake) {
            return;
        }
        if (!limitEnergy && !body.awake) {
            wakeConnected(world, body);
        }
        float lengthUnits = b3GetLengthUnitsPerMeter();
        float volumeUnits = lengthUnits * lengthUnits * lengthUnits;
        float airDensity = 1.2250f / volumeUnits;
        b3Vec3 force = new b3Vec3();
        b3Vec3 torque = new b3Vec3();
        if (shape.type == b3_sphereShape) {
            float radius = shape.sphere.radius;
            b3Vec3 lever = b3RotateVector(body.rotation, b3Sub(shapeCentroid(shape), body.localCenter));
            b3Vec3 shapeVelocity = b3Add(body.linearVelocity, b3Cross(body.angularVelocity, lever));
            b3Vec3 relativeVelocity = b3MulSub(wind, drag, shapeVelocity);
            float[] speed = { 0 };
            b3Vec3 direction = b3GetLengthAndNormalize(speed, relativeVelocity);
            speed[0] = b3MinFloat(speed[0], maxSpeed);
            float projectedArea = B3_PI * radius * radius;
            force = b3MulSV(0.5f * airDensity * projectedArea * speed[0] * speed[0], direction);
            torque = b3Cross(lever, force);
        } else if (shape.type == b3_capsuleShape) {
            b3Vec3 lever = b3RotateVector(body.rotation, b3Sub(shapeCentroid(shape), body.localCenter));
            b3Vec3 shapeVelocity = b3Add(body.linearVelocity, b3Cross(body.angularVelocity, lever));
            b3Vec3 relativeVelocity = b3MulSub(wind, drag, shapeVelocity);
            float[] speed = { 0 };
            b3Vec3 direction = b3GetLengthAndNormalize(speed, relativeVelocity);
            speed[0] = b3MinFloat(speed[0], maxSpeed);
            b3Vec3 d = b3RotateVector(body.rotation, b3Sub(shape.capsule.center2, shape.capsule.center1));
            float radius = shape.capsule.radius;
            float projectedArea = B3_PI * radius * radius + 2.0f * radius * b3Length(b3Cross(d, direction));
            b3Vec3 e = b3Normalize(d);
            b3Vec3 normal = b3Sub(b3MulSV(b3Dot(direction, e), e), direction);
            b3Vec3 liftDirection = b3Cross(b3Cross(normal, direction), direction);
            float forceMagnitude = 0.5f * airDensity * projectedArea * speed[0] * speed[0];
            force = b3MulSV(forceMagnitude, b3MulAdd(direction, lift, liftDirection));
            b3Vec3 edgeLever = b3MulAdd(lever, radius, normal);
            torque = b3Cross(edgeLever, force);
        } else {
            b3Matrix3 matrix = b3MakeMatrixFromQuat(body.rotation);
            b3HullData hull = shape.hull;
            for (int i = 0; i < hull.faceCount; ++i) {
                int edge1Index = hull.faces[i].edge;
                int edge2Index = hull.edges[edge1Index].next;
                int edge3Index = hull.edges[edge2Index].next;
                b3Vec3 localPoint1 = hull.points[hull.edges[edge1Index].origin];
                b3Vec3 localPoint2 = hull.points[hull.edges[edge2Index].origin];
                b3Vec3 v1 = b3MulMV(matrix, localPoint1);
                b3Vec3 v2 = b3MulMV(matrix, localPoint2);
                b3Vec3 normal = b3MulMV(matrix, hull.planes[i].normal);
                do {
                    b3Vec3 localPoint3 = hull.points[hull.edges[edge3Index].origin];
                    b3Vec3 v3 = b3MulMV(matrix, localPoint3);
                    b3Vec3 localCenter = b3MulSV(0.333333f,
                            b3Add(localPoint1, b3Add(localPoint2, localPoint3)));
                    b3Vec3 lever = b3MulMV(matrix, b3Sub(localCenter, body.localCenter));
                    b3Vec3 centerVelocity = b3Add(body.linearVelocity, b3Cross(body.angularVelocity, lever));
                    b3Vec3 relativeVelocity = b3MulSub(wind, drag, centerVelocity);
                    float[] speed = { 0 };
                    b3Vec3 direction = b3GetLengthAndNormalize(speed, relativeVelocity);
                    if (b3Dot(normal, direction) < -Math.ulp(1.0f)) {
                        float projectedArea = -0.5f * b3Dot(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)), direction);
                        b3Vec3 liftDirection = b3Cross(b3Cross(normal, direction), direction);
                        speed[0] = b3MinFloat(speed[0], maxSpeed);
                        float forceMagnitude = 0.5f * airDensity * projectedArea * speed[0] * speed[0];
                        b3Vec3 deltaForce = b3MulSV(forceMagnitude, b3MulAdd(direction, lift, liftDirection));
                        force = b3Add(force, deltaForce);
                        torque = b3Add(torque, b3Cross(lever, deltaForce));
                    }
                    edge2Index = edge3Index;
                    edge3Index = hull.edges[edge3Index].next;
                    v2 = v3;
                    localPoint2 = localPoint3;
                } while (edge1Index != edge3Index);
            }
        }
        if (limitEnergy) {
            if (drag > 0.0f) {
                b3Vec3 relative = b3MulSub(wind, drag, body.linearVelocity);
                float work = b3Dot(force, relative) - drag * b3Dot(torque, body.angularVelocity);
                float rate = drag * (body.inverseMass * b3LengthSquared(force)
                        + b3Dot(torque, b3MulMV(body.worldInverseInertia, torque)));
                float limit = work * world.lastInvDt;
                if (work > 0.0f && rate > limit) {
                    float scale = limit / rate;
                    force = b3MulSV(scale, force);
                    torque = b3MulSV(scale, torque);
                }
            }
            applyFluidForces(body, force, torque, wake);
            return;
        }
        body.force = b3Add(body.force, force);
        body.torque = b3Add(body.torque, torque);
    }

    static synchronized b3CompoundData getShapeCompound(b3ShapeId id) {
        ShapeSlot shape = requireShape(id);
        if (shape.type != b3_compoundShape) {
            throw new IllegalArgumentException("shape is not a compound");
        }
        return shape.compound;
    }

    static synchronized b3HullData getShapeHull(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        if (s.type != b3_hullShape) {
            throw new IllegalArgumentException("shape is not a hull");
        }
        return s.hull;
    }

    static synchronized b3Mesh getShapeMesh(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        if (s.type != b3_meshShape) {
            throw new IllegalArgumentException("shape is not a mesh");
        }
        return new b3Mesh(s.mesh.data, s.mesh.scale);
    }

    static synchronized b3HeightFieldData getShapeHeightField(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        if (s.type != b3_heightShape) {
            throw new IllegalArgumentException("shape is not a height field");
        }
        return s.heightField;
    }

    static synchronized int getShapeContactCapacity(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        return WORLDS.get(s.worldIndex).bodies.get(s.bodyIndex).contactIndices.size();
    }

    static synchronized int getShapeContactData(b3ShapeId id, b3ContactData[] output, int capacity) {
        ShapeSlot s = requireShape(id);
        if (output == null) {
            throw new NullPointerException("output");
        }
        BodySlot b = WORLDS.get(s.worldIndex).bodies.get(s.bodyIndex);
        int count = 0;
        for (int ci : b.contactIndices) {
            if (count >= capacity || count >= output.length) {
                break;
            }
            ContactSlot c = WORLDS.get(s.worldIndex).contacts.get(ci);
            if (c.alive && c.touching && (c.shapeA == s.index || c.shapeB == s.index)) {
                output[count++] = getContactData(new b3ContactId(c.index + 1, c.worldIndex, c.generation));
            }
        }
        return count;
    }

    static synchronized int getShapeSensorCapacity(b3ShapeId id) {
        ShapeSlot s = requireShape(id);
        return s.sensor ? s.sensorOverlaps.size() : 0;
    }

    static synchronized int getShapeSensorData(b3ShapeId id, b3ShapeId[] output, int capacity) {
        ShapeSlot s = requireShape(id);
        if (output == null) {
            throw new NullPointerException("output");
        }
        if (!s.sensor) {
            return 0;
        }
        int count = 0;
        for (java.util.Map.Entry<Integer, Integer> e : s.sensorOverlaps.entrySet()) {
            if (count >= capacity || count >= output.length) {
                break;
            }
            output[count++] = new b3ShapeId(e.getKey() + 1, s.worldIndex, e.getValue());
        }
        return count;
    }

    // Reserve sparse slots before invoking the normal object constructors. The final
    // imported pools replace these temporary allocation cursors after reconstruction.
    static synchronized void prepareSnapshotSlotForReplay(b3WorldId id, int kind, int index,
            int generation, boolean live, byte[] image) {
        WorldSlot world = requireWorld(id);
        int previous = live ? (generation - 1) & 0xffff : generation;
        if (kind == 0) {
            BodySlot slot = new BodySlot(index, previous, world.index, b3DefaultBodyDef());
            slot.alive = false;
            slot.enabled = false;
            slot.setIndex = slot.localIndex = B3_NULL_INDEX;
            slot.snapshotFreeImage = live ? null : image;
            if (index != world.bodies.size()) {
                throw new IllegalArgumentException("invalid snapshot body slot");
            }
            world.bodies.add(slot);
            world.bodyIdPool.nextIndex = index + (live ? 0 : 1);
            world.bodyIdPool.freeCount = 0;
        } else if (kind == 1) {
            ShapeSlot slot = new ShapeSlot(index, previous, world.index, 0, b3_sphereShape,
                    new b3Sphere(new b3Vec3(), 1), b3DefaultShapeDef());
            slot.alive = false;
            slot.snapshotFreeImage = live ? null : image;
            if (index != world.shapes.size()) {
                throw new IllegalArgumentException("invalid snapshot shape slot");
            }
            world.shapes.add(slot);
            world.shapeIdPool.nextIndex = index + (live ? 0 : 1);
            world.shapeIdPool.freeCount = 0;
        } else if (kind == 3) {
            JointSlot slot = new JointSlot(index, previous, world.index, 0, 0, b3_filterJoint,
                    b3DefaultFilterJointDef().base);
            slot.alive = false;
            slot.setIndex = slot.localIndex = B3_NULL_INDEX;
            slot.snapshotFreeImage = live ? null : image;
            if (index != world.joints.size()) {
                throw new IllegalArgumentException("invalid snapshot joint slot");
            }
            world.joints.add(slot);
            world.jointIdPool.nextIndex = index + (live ? 0 : 1);
            world.jointIdPool.freeCount = 0;
        } else {
            throw new IllegalArgumentException("invalid snapshot slot kind");
        }
    }

    static synchronized void prepareSnapshotContactForReplay(b3WorldId id, int index, long generation,
            int shapeA, int shapeB, int child, byte[] image) {
        WorldSlot world = requireWorld(id);
        if (index != world.contacts.size()) {
            throw new IllegalArgumentException("invalid snapshot contact slot");
        }
        ContactSlot slot = new ContactSlot(index, generation, world.index, shapeA, shapeB, child);
        slot.alive = shapeA >= 0;
        slot.snapshotFreeImage = slot.alive ? null : image;
        world.contacts.add(slot);
        world.contactIdPool.nextIndex = index + 1;
        if (!slot.alive) {
            return;
        }
        ShapeSlot a = world.shapes.get(shapeA);
        ShapeSlot b = world.shapes.get(shapeB);
        world.bodies.get(a.bodyIndex).contactIndices.add(0, index);
        world.bodies.get(b.bodyIndex).contactIndices.add(0, index);
        b3AddKey(world.broadPhase.pairSet, b3ShapePairKey(shapeA, shapeB, child));
    }

    static synchronized void restoreSnapshotContactCacheForReplay(b3WorldId id, int index,
            b3AABB bounds, int[] triangles, b3SimplexCache[] simplex, b3SATCache[] sat) {
        ContactSlot contact = requireWorld(id).contacts.get(index);
        contact.meshQueryBounds = bounds.copy();
        contact.meshCaches.clear();
        for (int i = 0; i < triangles.length; i++) {
            TriangleContactCache cache = new TriangleContactCache();
            if (simplex[i] != null) {
                b3SimplexCache source = simplex[i];
                cache.simplex.metric = source.metric;
                cache.simplex.count = source.count;
                System.arraycopy(source.indexA, 0, cache.simplex.indexA, 0, 4);
                System.arraycopy(source.indexB, 0, cache.simplex.indexB, 0, 4);
            }
            if (sat[i] != null) {
                cache.sat.separation = sat[i].separation;
                cache.sat.type = sat[i].type;
                cache.sat.indexA = sat[i].indexA;
                cache.sat.indexB = sat[i].indexB;
                cache.sat.hit = sat[i].hit;
            }
            contact.meshCaches.put(triangles[i], cache);
        }
    }

    static synchronized void restoreSnapshotLinksForReplay(b3WorldId id, byte[][] bodies,
            byte[][] shapes, byte[][] contacts, byte[][] joints) {
        WorldSlot world = requireWorld(id);
        // Collision updates run before the next solver preparation. Restore packed
        // membership and graph colors now, rather than relying on a later capture.
        for (int i = 0; i < contacts.length; i++) {
            ContactSlot contact = world.contacts.get(i);
            if (!contact.alive) {
                continue;
            }
            contact.setIndex = snapshotInt(contacts[i], 0);
            contact.graphColor = snapshotInt(contacts[i], 4);
            contact.localIndex = snapshotInt(contacts[i], 8);
        }
        for (int i = 0; i < joints.length; i++) {
            JointSlot joint = world.joints.get(i);
            if (!joint.alive) {
                continue;
            }
            joint.setIndex = snapshotInt(joints[i], 8);
            joint.graphColor = snapshotInt(joints[i], 12);
            joint.localIndex = snapshotInt(joints[i], 16);
        }
        for (int i = 0; i < bodies.length; i++) {
            BodySlot body = world.bodies.get(i);
            if (!body.alive) {
                continue;
            }
            body.setIndex = snapshotInt(bodies[i], 8);
            body.localIndex = snapshotInt(bodies[i], 12);
            body.shapeIndices.clear();
            body.contactIndices.clear();
            body.jointIndices.clear();
            int next = snapshotInt(bodies[i], 24);
            int count = snapshotInt(bodies[i], 28);
            if (count < 0 || count > shapes.length) {
                throw new IllegalArgumentException("invalid snapshot shape list");
            }
            for (int j = 0; j < count; j++) {
                if (next < 0 || next >= shapes.length || !world.shapes.get(next).alive
                        || world.shapes.get(next).bodyIndex != i || body.shapeIndices.contains(next)) {
                    throw new IllegalArgumentException("invalid snapshot shape link");
                }
                body.shapeIndices.add(next);
                next = snapshotInt(shapes[next], 12);
            }
            if (next != B3_NULL_INDEX) {
                throw new IllegalArgumentException("unterminated snapshot shape list");
            }
            next = snapshotInt(bodies[i], 16);
            count = snapshotInt(bodies[i], 20);
            if (count < 0 || count > contacts.length) {
                throw new IllegalArgumentException("invalid snapshot contact list");
            }
            for (int j = 0; j < count; j++) {
                int contactId = next >>> 1;
                int edge = next & 1;
                if (next < 0 || contactId >= contacts.length || !world.contacts.get(contactId).alive
                        || snapshotInt(contacts[contactId], 12 + 12 * edge) != i
                        || body.contactIndices.contains(contactId)) {
                    throw new IllegalArgumentException("invalid snapshot contact link");
                }
                body.contactIndices.add(contactId);
                next = snapshotInt(contacts[contactId], 20 + 12 * edge);
            }
            if (next != B3_NULL_INDEX) {
                throw new IllegalArgumentException("unterminated snapshot contact list");
            }
            next = snapshotInt(bodies[i], 36);
            count = snapshotInt(bodies[i], 40);
            if (count < 0 || count > joints.length) {
                throw new IllegalArgumentException("invalid snapshot joint list");
            }
            for (int j = 0; j < count; j++) {
                int jointId = next >>> 1;
                int edge = next & 1;
                if (next < 0 || jointId >= joints.length || !world.joints.get(jointId).alive
                        || snapshotInt(joints[jointId], 20 + 12 * edge) != i
                        || body.jointIndices.contains(jointId)) {
                    throw new IllegalArgumentException("invalid snapshot joint link");
                }
                body.jointIndices.add(jointId);
                next = snapshotInt(joints[jointId], 28 + 12 * edge);
            }
            if (next != B3_NULL_INDEX) {
                throw new IllegalArgumentException("unterminated snapshot joint list");
            }
        }
    }

    private static int snapshotInt(byte[] data, int offset) {
        return (data[offset] & 255) | ((data[offset + 1] & 255) << 8)
                | ((data[offset + 2] & 255) << 16) | (data[offset + 3] << 24);
    }

    static synchronized void restoreSnapshotSolverSetsForReplay(b3WorldId id, int[] setIndices,
            int[][] bodies, int[][] contacts, int[][] joints) {
        WorldSlot world = requireWorld(id);
        int count = setIndices.length;
        while (world.solverSets.size() > count) {
            world.solverSets.remove(world.solverSets.size() - 1);
        }
        while (world.solverSets.size() < count) {
            world.solverSets.add(new SolverSetSlot(world.solverSets.size()));
        }
        for (int i = 0; i < count; i++) {
            SolverSetSlot set = world.solverSets.get(i);
            set.clear();
            set.active = setIndices[i] == i;
            for (int body : bodies[i]) {
                set.bodies.add(body);
            }
            for (int contact : contacts[i]) {
                set.contacts.add(contact);
            }
            for (int joint : joints[i]) {
                set.joints.add(joint);
            }
        }
    }

    static synchronized void restoreSnapshotGraphBlocksForReplay(b3WorldId id, int[] counts) {
        if (counts.length != B3_GRAPH_COLOR_COUNT - 1) {
            throw new IllegalArgumentException("invalid snapshot graph blocks");
        }
        requireWorld(id).snapshotGraphBlocks = counts.clone();
    }

    static synchronized void restoreSnapshotPairSetForReplay(b3WorldId id, b3HashSet source) {
        WorldSlot world = requireWorld(id);
        b3HashSet target = world.broadPhase.pairSet;
        b3Free(target.allocation, target.capacity * 16);
        target.capacity = source.capacity;
        target.count = source.count;
        target.items = source.items;
        target.allocation = b3Alloc(target.capacity * 16);
    }

    static synchronized void restoreSnapshotSensorHitsForReplay(b3ShapeId id,
            java.util.TreeMap<Integer, Integer> hits) {
        requireShape(id).continuousSensorHits = new java.util.TreeMap<>(hits);
    }

    static synchronized void restoreSensorSnapshotHistoryForReplay(b3ShapeId id, int sensorIndex,
            java.util.TreeMap<Integer, Integer> previous, java.util.TreeMap<Integer, Integer> current) {
        ShapeSlot s = requireShape(id);
        if (!s.sensor) {
            throw new IllegalArgumentException("shape is not a sensor");
        }
        s.sensorIndex = sensorIndex;
        WORLDS.get(s.worldIndex).sensors.set(sensorIndex, s);
        s.sensorPreviousOverlaps = new java.util.TreeMap<>(previous);
        s.sensorOverlaps = new java.util.TreeMap<>(current);
    }

    static synchronized void restoreEndEventArrayIndexForReplay(b3WorldId id, int index) {
        if (index != 0 && index != 1) {
            throw new IllegalArgumentException("invalid end event array index");
        }
        WorldSlot w = requireWorld(id);
        w.endEventArrayIndex = index;
        for (BodySlot body : w.bodies) {
            if (body != null && body.replaySleepTime >= 0) {
                body.sleepTime = body.replaySleepTime;
            }
        }
    }

    static synchronized void restoreSplitIslandIdForReplay(b3WorldId id, int islandId) {
        WorldSlot w = requireWorld(id);
        if (islandId != B3_NULL_INDEX && (islandId < 0 || islandId >= w.islands.size()
                || w.islands.get(islandId) == null || !w.islands.get(islandId).alive)) {
            throw new IllegalArgumentException("invalid split island id");
        }
        w.splitIslandId = islandId;
    }

    static synchronized void restoreWorldStepStateForReplay(b3WorldId id, long stepIndex, float invH,
            float invDt) {
        WorldSlot w = requireWorld(id);
        if (stepIndex < 0 || !b3IsValidFloat(invH) || !b3IsValidFloat(invDt)) {
            throw new IllegalArgumentException("invalid world step state");
        }
        w.stepIndex = stepIndex;
        w.lastInvH = invH;
        w.lastInvDt = invDt;
    }

    static synchronized void restoreMaxCapacityForReplay(b3WorldId id, int staticShapes, int dynamicShapes,
            int staticBodies, int dynamicBodies, int contacts) {
        WorldSlot w = requireWorld(id);
        w.maxCapacity.staticShapeCount = staticShapes;
        w.maxCapacity.dynamicShapeCount = dynamicShapes;
        w.maxCapacity.staticBodyCount = staticBodies;
        w.maxCapacity.dynamicBodyCount = dynamicBodies;
        w.maxCapacity.contactCount = contacts;
    }

    static synchronized void restoreBroadPhaseSnapshotForReplay(b3WorldId id, b3DynamicTree[] snapshotTrees,
            int[] moveArray) {
        WorldSlot w = requireWorld(id);
        if (snapshotTrees == null || snapshotTrees.length != b3_bodyTypeCount) {
            throw new IllegalArgumentException("invalid broad-phase trees");
        }
        for (int treeIndex = 0; treeIndex < b3_bodyTypeCount; ++treeIndex) {
            b3DynamicTree source = snapshotTrees[treeIndex];
            b3DynamicTree target = w.broadPhase.trees[treeIndex];
            if (source == null || source.nodes == null || source.nodes.length != source.nodeCapacity) {
                throw new IllegalArgumentException("invalid broad-phase tree");
            }
            if (w.currentCrossSeeds != null) {
                B3PairedTree.validate(source);
                w.broadPhase.trees[treeIndex] = source;
                continue;
            }
            target.version = source.version;
            target.root = source.root;
            target.nodeCount = source.nodeCount;
            target.nodeCapacity = source.nodeCapacity;
            target.freeList = source.freeList;
            target.proxyCount = source.proxyCount;
            target.nodes = new b3TreeNode[source.nodeCapacity];
            for (int nodeIndex = 0; nodeIndex < source.nodeCapacity; ++nodeIndex) {
                b3TreeNode sourceNode = source.nodes[nodeIndex];
                b3TreeNode targetNode = new b3TreeNode();
                targetNode.aabb = sourceNode.aabb.copy();
                targetNode.categoryBits = sourceNode.categoryBits;
                targetNode.setChildren(sourceNode.child1, sourceNode.child2);
                targetNode.userData = sourceNode.userData;
                targetNode.unionData = sourceNode.unionData;
                targetNode.parent = sourceNode.parent;
                targetNode.next = sourceNode.next;
                targetNode.height = sourceNode.height;
                targetNode.flags = sourceNode.flags;
                target.nodes[nodeIndex] = targetNode;
            }
        }
        if (w.currentCrossSeeds == null) {
            restoreBroadPhaseMoveStateForReplay(id, moveArray);
        }
    }

    static synchronized void restoreConstraintGraphForReplay(b3WorldId id, int[] jointColors,
            int[] jointLocals, int[] contactColors, int[] contactLocals) {
        WorldSlot w = requireWorld(id);
        if (jointColors.length != w.joints.size() || jointLocals.length != w.joints.size()
                || contactColors.length != w.contacts.size() || contactLocals.length != w.contacts.size()) {
            throw new IllegalArgumentException("invalid constraint graph seed");
        }
        java.util.ArrayList<int[]> entries = new java.util.ArrayList<>();
        for (int i = 0; i < w.joints.size(); ++i) {
            JointSlot joint = w.joints.get(i);
            joint.snapshotColorOverride = jointColors[i];
            joint.snapshotLocalOverride = jointLocals[i];
            joint.graphColor = jointColors[i];
            joint.localIndex = jointLocals[i];
            joint.graphOrder = B3_NULL_INDEX;
            if (jointColors[i] != B3_NULL_INDEX) {
                entries.add(new int[] { jointColors[i], 0, jointLocals[i], i });
            }
        }
        for (int i = 0; i < w.contacts.size(); ++i) {
            ContactSlot contact = w.contacts.get(i);
            contact.snapshotColorOverride = contactColors[i];
            contact.snapshotLocalOverride = contactLocals[i];
            contact.graphColor = contactColors[i];
            contact.localIndex = contactLocals[i];
            contact.graphOrder = B3_NULL_INDEX;
            if (contactColors[i] != B3_NULL_INDEX) {
                entries.add(new int[] { contactColors[i], 1, contactLocals[i], i });
            }
        }
        entries.sort((int[] a, int[] b) -> {
            int value = Integer.compare(a[0], b[0]);
            if (value != 0) {
                return value;
            }
            value = Integer.compare(a[1], b[1]);
            return value != 0 ? value : Integer.compare(a[2], b[2]);
        });
        long order = 0;
        for (int[] entry : entries) {
            if (entry[1] == 0) {
                w.joints.get(entry[3]).graphOrder = order++;
            } else {
                w.contacts.get(entry[3]).graphOrder = order++;
            }
        }
        w.nextGraphOrder = order;
        w.snapshotGraphOverridesPending = true;
    }

    static synchronized void restoreSnapshotIdPoolsForReplay(b3WorldId id, int[] nextIndices,
            int[][] freeIds) {
        WorldSlot w = requireWorld(id);
        if (nextIndices.length != 6 || freeIds.length != 6) {
            throw new IllegalArgumentException("invalid snapshot id pools");
        }
        b3IdPool[] pools = { w.bodyIdPool, w.shapeIdPool, w.contactIdPool, w.jointIdPool, w.islandIdPool,
                w.solverSetIdPool };
        for (int i = 0; i < pools.length; ++i) {
            restoreSnapshotIdPool(pools[i], nextIndices[i], freeIds[i]);
        }
    }

    static synchronized void restoreSnapshotIslandsForReplay(b3WorldId id, SnapshotIslandReplaySeed[] seeds) {
        WorldSlot w = requireWorld(id);
        if (seeds == null) {
            throw new IllegalArgumentException("invalid snapshot islands");
        }
        for (BodySlot body : w.bodies) {
            body.islandId = body.islandIndex = B3_NULL_INDEX;
        }
        for (ContactSlot contact : w.contacts) {
            contact.islandId = contact.islandIndex = B3_NULL_INDEX;
        }
        for (JointSlot joint : w.joints) {
            joint.islandId = joint.islandIndex = B3_NULL_INDEX;
        }
        for (SolverSetSlot set : w.solverSets) {
            set.islands.clear();
        }
        w.islands.clear();
        for (int islandIndex = 0; islandIndex < seeds.length; ++islandIndex) {
            SnapshotIslandReplaySeed seed = seeds[islandIndex];
            boolean alive = seed.islandId != B3_NULL_INDEX;
            if (alive && seed.islandId != islandIndex || !alive && (seed.bodyIds.length != 0
                    || seed.contactIds.length != 0 || seed.jointIds.length != 0)) {
                throw new IllegalArgumentException("invalid snapshot island slot");
            }
            IslandSlot island = new IslandSlot(islandIndex, seed.setIndex);
            island.alive = alive;
            island.localIndex = seed.localIndex;
            island.constraintRemoveCount = seed.constraintRemoveCount;
            w.islands.add(island);
            if (!alive) {
                continue;
            }
            for (int bodyId : seed.bodyIds) {
                if (bodyId < 0 || bodyId >= w.bodies.size()
                        || w.bodies.get(bodyId).islandId != B3_NULL_INDEX) {
                    throw new IllegalArgumentException("invalid snapshot island body");
                }
                BodySlot body = w.bodies.get(bodyId);
                body.islandId = islandIndex;
                body.islandIndex = island.bodies.size();
                island.bodies.add(bodyId);
            }
            for (int contactId : seed.contactIds) {
                if (contactId < 0 || contactId >= w.contacts.size()
                        || w.contacts.get(contactId).islandId != B3_NULL_INDEX) {
                    throw new IllegalArgumentException("invalid snapshot island contact");
                }
                ContactSlot contact = w.contacts.get(contactId);
                contact.islandId = islandIndex;
                contact.islandIndex = island.contacts.size();
                island.contacts.add(contactId);
            }
            for (int jointId : seed.jointIds) {
                if (jointId < 0 || jointId >= w.joints.size()
                        || w.joints.get(jointId).islandId != B3_NULL_INDEX) {
                    throw new IllegalArgumentException("invalid snapshot island joint");
                }
                JointSlot joint = w.joints.get(jointId);
                joint.islandId = islandIndex;
                joint.islandIndex = island.joints.size();
                island.joints.add(jointId);
            }
        }
        for (IslandSlot island : w.islands) {
            if (!island.alive) {
                continue;
            }
            if (island.setIndex < 0 || island.setIndex >= w.solverSets.size() || island.localIndex < 0
                    || island.localIndex >= seeds.length) {
                throw new IllegalArgumentException("invalid snapshot island solver set");
            }
            IntList order = w.solverSets.get(island.setIndex).islands;
            while (order.size() <= island.localIndex) {
                order.add(B3_NULL_INDEX);
            }
            if (order.values[island.localIndex] != B3_NULL_INDEX) {
                throw new IllegalArgumentException("duplicate snapshot island local index");
            }
            order.values[island.localIndex] = island.id;
        }
        for (SolverSetSlot set : w.solverSets) {
            for (int islandId : set.islands) {
                if (islandId == B3_NULL_INDEX) {
                    throw new IllegalArgumentException("sparse snapshot island solver set");
                }
            }
        }
    }

    static synchronized void prepareContactSnapshotForReplay(b3WorldId id, int[] shapeAs, int[] shapeBs) {
        WorldSlot w = requireWorld(id);
        if (shapeAs == null || shapeBs == null || shapeAs.length != shapeBs.length || !w.contacts.isEmpty()) {
            throw new IllegalArgumentException("invalid snapshot contact order");
        }
        for (int i = 0; i < shapeAs.length; ++i) {
            int shapeA = shapeAs[i];
            int shapeB = shapeBs[i];
            if (shapeA < 0 || shapeA >= w.shapes.size() || shapeB < 0 || shapeB >= w.shapes.size()) {
                throw new IllegalArgumentException("invalid snapshot contact pair");
            }
            createContact(w, shapeA, shapeB, 0);
            if (w.contacts.size() != i + 1 || w.contacts.get(i).index != i) {
                throw new IllegalStateException("snapshot contact allocation mismatch");
            }
        }
    }

    static synchronized void restoreContactSnapshotForReplay(b3WorldId id, int contactIndex, int shapeA,
            int shapeB, b3Manifold[] manifolds, boolean relativeTransformValid, boolean recycleHint,
            b3Quat cachedRotationA,
            b3Quat cachedRotationB, b3Transform cachedRelativePose, boolean enableContactEvents,
            boolean enableHitEvents, float friction, float restitution, float rollingResistance,
            b3Vec3 tangentVelocity, b3SimplexCache simplexCache, b3SATCache satCache) {
        WorldSlot w = requireWorld(id);
        if (contactIndex < 0 || contactIndex >= w.contacts.size() || cachedRotationA == null
                || cachedRotationB == null || cachedRelativePose == null || tangentVelocity == null) {
            throw new IllegalArgumentException("invalid snapshot contact");
        }
        ContactSlot contact = w.contacts.get(contactIndex);
        if (contact.shapeA != shapeA || contact.shapeB != shapeB) {
            throw new IllegalArgumentException("snapshot contact pair mismatch");
        }
        contact.manifolds = copySnapshotManifolds(manifolds);
        contact.touching = manifolds != null;
        contact.relativeTransformValid = relativeTransformValid;
        contact.recycleHint = recycleHint;
        contact.cachedRotationA = cachedRotationA.copy();
        contact.cachedRotationB = cachedRotationB.copy();
        contact.cachedRelativePose = cachedRelativePose.copy();
        contact.enableContactEvents = enableContactEvents;
        contact.enableHitEvents = enableHitEvents;
        contact.friction = friction;
        contact.restitution = restitution;
        contact.rollingResistance = rollingResistance;
        contact.tangentVelocity = tangentVelocity.copy();
        if (simplexCache != null) {
            contact.simplexCache.metric = simplexCache.metric;
            contact.simplexCache.count = simplexCache.count;
            System.arraycopy(simplexCache.indexA, 0, contact.simplexCache.indexA, 0, 4);
            System.arraycopy(simplexCache.indexB, 0, contact.simplexCache.indexB, 0, 4);
        }
        if (satCache != null) {
            contact.satCache = new b3SATCache(satCache);
        }
    }

    private static b3Manifold[] copySnapshotManifolds(b3Manifold[] source) {
        if (source == null) {
            return null;
        }
        b3Manifold[] copy = new b3Manifold[source.length];
        for (int i = 0; i < source.length; ++i) {
            b3Manifold src = source[i];
            b3Manifold dst = new b3Manifold();
            dst.normal = src.normal.copy();
            dst.twistImpulse = src.twistImpulse;
            dst.frictionImpulse = src.frictionImpulse.copy();
            dst.rollingImpulse = src.rollingImpulse.copy();
            dst.pointCount = src.pointCount;
            for (int j = 0; j < B3_MAX_MANIFOLD_POINTS; ++j) {
                b3ManifoldPoint sp = src.points[j];
                b3ManifoldPoint dp = dst.points[j];
                dp.anchorA = sp.anchorA.copy();
                dp.anchorB = sp.anchorB.copy();
                dp.separation = sp.separation;
                dp.baseSeparation = sp.baseSeparation;
                dp.normalImpulse = sp.normalImpulse;
                dp.totalNormalImpulse = sp.totalNormalImpulse;
                dp.normalVelocity = sp.normalVelocity;
                dp.featureId = sp.featureId;
                dp.triangleIndex = sp.triangleIndex;
                dp.triangleFeature = sp.triangleFeature;
                dp.meshFlags = sp.meshFlags;
                dp.persisted = sp.persisted;
            }
            copy[i] = dst;
        }
        return copy;
    }

    private static void restoreSnapshotIdPool(b3IdPool pool, int nextIndex, int[] freeIds) {
        if (nextIndex < 0 || freeIds == null || freeIds.length > nextIndex) {
            throw new IllegalArgumentException("invalid snapshot id pool");
        }
        boolean[] seen = new boolean[nextIndex];
        for (int id : freeIds) {
            if (id < 0 || id >= nextIndex || seen[id]) {
                throw new IllegalArgumentException("invalid snapshot free id");
            }
            seen[id] = true;
        }
        if (pool.freeArray.length < freeIds.length) {
            int capacity = pool.freeArray.length;
            while (capacity < freeIds.length) {
                capacity *= 2;
            }
            int oldBytes = pool.freeArray.length * Integer.BYTES;
            b3Free(pool.allocation, oldBytes);
            pool.freeArray = new int[capacity];
            pool.allocation = b3Alloc(capacity * Integer.BYTES);
        }
        java.util.Arrays.fill(pool.freeArray, 0);
        System.arraycopy(freeIds, 0, pool.freeArray, 0, freeIds.length);
        pool.freeCount = freeIds.length;
        pool.nextIndex = nextIndex;
    }

    static synchronized void restoreBroadPhaseMoveStateForReplay(b3WorldId id, int[] moveArray) {
        WorldSlot w = requireWorld(id);
        for (b3BitSet bits : w.broadPhase.movedProxies) {
            java.util.Arrays.fill(bits.bits, 0, bits.blockCount, 0L);
        }
        w.broadPhase.moveArray.clear();
        for (int key : moveArray) {
            int type = B3_PROXY_TYPE(key);
            int proxyId = B3_PROXY_ID(key);
            if (type < 0 || type >= b3_bodyTypeCount || proxyId < 0) {
                throw new IllegalArgumentException("invalid broad-phase move key");
            }
            w.broadPhase.moveArray.add(key);
            b3SetBitGrow(w.broadPhase.movedProxies[type], proxyId);
        }
    }

    static synchronized void restoreShapeBoundsForReplay(b3ShapeId id, b3AABB aabb, b3AABB fatAabb) {
        ShapeSlot shape = requireShape(id);
        shape.aabb = aabb.copy();
        shape.fatAabb = fatAabb.copy();
        if (shape.proxyKey != B3_NULL_INDEX) {
            WorldSlot w = WORLDS.get(shape.worldIndex);
            int type = B3_PROXY_TYPE(shape.proxyKey);
            int proxyId = B3_PROXY_ID(shape.proxyKey);
            if (type < 0 || type >= b3_bodyTypeCount || proxyId < 0
                    || proxyId >= w.broadPhase.trees[type].nodeCapacity) {
                throw new IllegalArgumentException("invalid shape proxy");
            }
            b3DynamicTree_MoveProxy(w.broadPhase.trees[type], proxyId, fatAabb);
        }
    }

    static synchronized void restoreCurrentShapeProxyKeyForReplay(b3ShapeId id, int key) {
        ShapeSlot shape = requireShape(id);
        WorldSlot world = WORLDS.get(shape.worldIndex);
        if (key != B3_NULL_INDEX) {
            int type = B3_PROXY_TYPE(key);
            int proxy = B3_PROXY_ID(key);
            if (type < 0 || type >= b3_bodyTypeCount || proxy < 0
                    || proxy >= world.broadPhase.trees[type].proxyCapacity
                    || world.broadPhase.trees[type].proxies[proxy].node < 0
                    || world.broadPhase.trees[type].proxies[proxy].node
                            >= world.broadPhase.trees[type].nodeEnd
                    || world.broadPhase.trees[type].proxies[proxy].userData != shape.index) {
                throw new IllegalArgumentException("invalid snapshot shape proxy key");
            }
        }
        shape.proxyKey = key;
    }

    static synchronized void restoreBodyMoveIndexForReplay(b3BodyId id, int index) {
        if (index < B3_NULL_INDEX) {
            throw new IllegalArgumentException("invalid body move index");
        }
        requireBody(id).bodyMoveIndex = index;
    }

    static synchronized void restoreBodySleepTimeForReplay(b3BodyId id, float sleepTime,
            float sleepVelocity) {
        if (!b3IsValidFloat(sleepTime) || sleepTime < 0 || !b3IsValidFloat(sleepVelocity)
                || sleepVelocity < 0) {
            throw new IllegalArgumentException("invalid body sleep state");
        }
        BodySlot body = requireBody(id);
        body.sleepTime = sleepTime;
        body.sleepVelocity = sleepVelocity;
        body.replaySleepTime = sleepTime;
    }

    static synchronized void restoreCurrentBodyMassForReplay(b3BodyId id, float mass, float inverseMass,
            b3Pos center, b3Vec3 localCenter, b3Vec3 force, b3Vec3 torque, b3Matrix3 inertia,
            b3Matrix3 localInverseInertia, b3Matrix3 worldInverseInertia, float minExtent, b3Vec3 maxExtent,
            int flags) {
        BodySlot body = requireBody(id);
        body.mass = mass;
        body.inverseMass = inverseMass;
        body.worldCenter = center.copy();
        body.localCenter = localCenter.copy();
        body.force = force.copy();
        body.torque = torque.copy();
        body.inertia = inertia.copy();
        body.localInverseInertia = localInverseInertia.copy();
        body.worldInverseInertia = worldInverseInertia.copy();
        body.gyroInertia = inertia.copy();
        body.enableGyroscopicTorque = (flags & 0x10000) != 0;
        body.minExtent = minExtent;
        body.maxExtent = maxExtent.copy();
    }

    static synchronized void restoreBodyMaxAngularVelocityForReplay(b3BodyId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid maximum angular velocity");
        }
        requireBody(id).maxAngularVelocity = value;
    }

    static synchronized void restoreBodyVelocityForReplay(b3BodyId id, b3Vec3 linearVelocity,
            b3Vec3 angularVelocity) {
        if (linearVelocity == null || angularVelocity == null || !b3IsValidVec3(linearVelocity)
                || !b3IsValidVec3(angularVelocity)) {
            throw new IllegalArgumentException("invalid body velocity");
        }
        BodySlot body = requireBody(id);
        body.linearVelocity = linearVelocity.copy();
        body.angularVelocity = angularVelocity.copy();
    }

    static synchronized void restoreBodySnapshotFlagsForReplay(b3BodyId id, int bodyFlags, int simFlags,
            int stateFlags) {
        BodySlot body = requireBody(id);
        body.bodyTransientFlags = bodyFlags & B3_BODY_TRANSIENT_FLAGS;
        body.simTransientFlags = simFlags & B3_BODY_TRANSIENT_FLAGS;
        body.stateTransientFlags = stateFlags & B3_BODY_TRANSIENT_FLAGS;
        body.dirtyMass = (bodyFlags & 0x8000) != 0;
    }

    static synchronized void restoreSnapshotShapeStorageForReplay(b3WorldId id, int index,
            b3AABB fat, b3SurfaceMaterial inline) {
        ShapeSlot shape = requireWorld(id).shapes.get(index);
        if (fat != null) {
            shape.fatAabb = fat.copy();
        }
        if (inline != null) {
            shape.snapshotInlineMaterial = inline.copy();
        }
    }

    static synchronized void restoreShapeSnapshotFlagsForReplay(b3ShapeId id, int flags) {
        requireShape(id).enlargedAabb = (flags & 0x20) != 0;
    }

    static synchronized boolean restoreNamesForReplay(b3WorldId id, int[] nameIds, String[] names,
            b3BodyId[] bodies, int[] bodyNameIds, b3ShapeId[] shapes, int[] shapeNameIds) {
        WorldSlot world = requireWorld(id);
        if (nameIds == null || names == null || nameIds.length != names.length
                || bodies.length != bodyNameIds.length || shapes.length != shapeNameIds.length) {
            return false;
        }
        world.names.clear();
        world.nameMap.clear();
        for (int i = 0; i < nameIds.length; ++i) {
            if (nameIds[i] == 0 || names[i] == null || names[i].isEmpty()
                    || world.nameMap.containsKey(nameIds[i])) {
                return false;
            }
            byte[] bytes = names[i].getBytes(java.nio.charset.StandardCharsets.UTF_8);
            world.nameMap.put(nameIds[i], world.names.size());
            world.names.add(new NameEntry(nameIds[i], names[i], bytes));
        }
        for (int i = 0; i < bodies.length; ++i) {
            if (bodies[i] == null) {
                continue;
            }
            BodySlot body = requireBody(bodies[i]);
            body.nameId = bodyNameIds[i];
            body.name = findName(world, body.nameId);
            if (body.nameId != 0 && body.name.isEmpty()) {
                return false;
            }
        }
        for (int i = 0; i < shapes.length; ++i) {
            if (shapes[i] == null) {
                continue;
            }
            ShapeSlot shape = requireShape(shapes[i]);
            shape.nameId = shapeNameIds[i];
            shape.name = findName(world, shape.nameId);
            if (shape.nameId != 0 && shape.name.isEmpty()) {
                return false;
            }
        }
        return true;
    }

    static synchronized void restoreFilterJointRuntimeForReplay(b3JointId id, float biasRate, float massScale,
            float impulseScale) {
        requireJoint(id).preparedConstraintSoftness = new Softness(biasRate, massScale, impulseScale);
    }

    static synchronized void restoreJointGenerationForReplay(b3JointId id, int generation) {
        if (generation < 0 || generation > 0xffff) {
            throw new IllegalArgumentException("invalid joint generation");
        }
        requireJoint(id).generation = generation;
    }

    static synchronized void restoreDistanceJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, b3Vec3 anchorA, b3Vec3 anchorB,
            b3Vec3 deltaCenter, float constraintBiasRate, float constraintMassScale,
            float constraintImpulseScale, float distanceBiasRate, float distanceMassScale,
            float distanceImpulseScale, float axialMass, float impulse, float lowerImpulse,
            float upperImpulse, float motorImpulse) {
        JointSlot j = requireDistanceJoint(id);
        j.distancePrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedAnchorA = anchorA.copy();
        j.preparedAnchorB = anchorB.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedDistanceSoftness = new Softness(distanceBiasRate, distanceMassScale, distanceImpulseScale);
        j.preparedAxialMass = axialMass;
        j.impulse = impulse;
        j.lowerImpulse = lowerImpulse;
        j.upperImpulse = upperImpulse;
        j.motorImpulse = motorImpulse;
    }

    static synchronized void restoreMotorJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, b3Transform frameA,
            b3Transform frameB, b3Vec3 deltaCenter, b3Matrix3 angularMass, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, float linearBiasRate,
            float linearMassScale, float linearImpulseScale, float angularBiasRate, float angularMassScale,
            float angularImpulseScale, boolean fixedRotation, b3Vec3 linearVelocityImpulse,
            b3Vec3 angularVelocityImpulse, b3Vec3 linearSpringImpulse, b3Vec3 angularSpringImpulse) {
        JointSlot j = requireMotorJoint(id);
        j.motorPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedMotorFrameA = frameA.copy();
        j.preparedMotorFrameB = frameB.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedMotorAngularMass = angularMass.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedMotorLinearSoftness = new Softness(linearBiasRate, linearMassScale, linearImpulseScale);
        j.preparedMotorAngularSoftness = new Softness(angularBiasRate, angularMassScale, angularImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.linearVelocityImpulse = linearVelocityImpulse.copy();
        j.angularVelocityImpulse = angularVelocityImpulse.copy();
        j.linearSpringImpulse = linearSpringImpulse.copy();
        j.angularSpringImpulse = angularSpringImpulse.copy();
    }

    static synchronized void restoreParallelJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            b3Vec2 perpImpulse, b3Vec3 perpAxisX, b3Vec3 perpAxisY, b3Quat quatA, b3Quat quatB,
            float biasRate, float massScale, float impulseScale) {
        JointSlot j = requireParallelJoint(id);
        j.parallelPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.perpImpulse = new b3Vec2(perpImpulse);
        j.perpAxisX = perpAxisX.copy();
        j.perpAxisY = perpAxisY.copy();
        j.parallelQuatA = quatA.copy();
        j.parallelQuatB = quatB.copy();
        j.preparedParallelSoftness = new Softness(biasRate, massScale, impulseScale);
    }

    static synchronized void restoreWeldJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            float linearBiasRate, float linearMassScale, float linearImpulseScale, float angularBiasRate,
            float angularMassScale, float angularImpulseScale, b3Vec3 linearImpulse, b3Vec3 angularImpulse,
            b3Transform frameA, b3Transform frameB, b3Vec3 deltaCenter, b3Matrix3 angularMass) {
        JointSlot j = requireWeldJoint(id);
        j.weldPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.preparedWeldLinearSoftness = new Softness(linearBiasRate, linearMassScale, linearImpulseScale);
        j.preparedWeldAngularSoftness = new Softness(angularBiasRate, angularMassScale, angularImpulseScale);
        j.weldLinearImpulse = linearImpulse.copy();
        j.weldAngularImpulse = angularImpulse.copy();
        j.preparedWeldFrameA = frameA.copy();
        j.preparedWeldFrameB = frameB.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedWeldAngularMass = angularMass.copy();
    }

    static synchronized void restoreSphericalJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            b3Vec3 linearImpulse, b3Vec3 springImpulse, b3Vec3 motorImpulse, float lowerTwistImpulse,
            float upperTwistImpulse, float swingImpulse, b3Transform frameA, b3Transform frameB,
            b3Vec3 deltaCenter, b3Vec3 swingAxis, b3Vec3 twistJacobian, b3Matrix3 rotationMass,
            float swingMass, float twistMass, float springBiasRate, float springMassScale,
            float springImpulseScale) {
        JointSlot j = requireSphericalJoint(id);
        j.sphericalPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.sphericalLinearImpulse = linearImpulse.copy();
        j.sphericalSpringImpulse = springImpulse.copy();
        j.sphericalMotorImpulse = motorImpulse.copy();
        j.sphericalLowerTwistImpulse = lowerTwistImpulse;
        j.sphericalUpperTwistImpulse = upperTwistImpulse;
        j.sphericalSwingImpulse = swingImpulse;
        j.preparedSphericalFrameA = frameA.copy();
        j.preparedSphericalFrameB = frameB.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedSphericalSwingAxis = swingAxis.copy();
        j.preparedSphericalTwistJacobian = twistJacobian.copy();
        j.preparedSphericalRotationMass = rotationMass.copy();
        j.preparedSphericalSwingMass = swingMass;
        j.preparedSphericalTwistMass = twistMass;
        j.preparedSphericalSpringSoftness = new Softness(springBiasRate, springMassScale, springImpulseScale);
    }

    static synchronized void restoreRevoluteJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            b3Vec3 linearImpulse, b3Vec2 perpImpulse, float springImpulse, float motorImpulse,
            float lowerImpulse, float upperImpulse, b3Transform frameA, b3Transform frameB, b3Vec3 axis,
            b3Vec3 perpX, b3Vec3 perpY, b3Vec3 deltaCenter, float deltaAngle, float axialMass,
            float springBiasRate, float springMassScale, float springImpulseScale) {
        JointSlot j = requireRevoluteJoint(id);
        j.revolutePrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.revoluteLinearImpulse = linearImpulse.copy();
        j.revolutePerpImpulse = new b3Vec2(perpImpulse);
        j.revoluteSpringImpulse = springImpulse;
        j.revoluteMotorImpulse = motorImpulse;
        j.revoluteLowerImpulse = lowerImpulse;
        j.revoluteUpperImpulse = upperImpulse;
        j.revoluteFrameA = frameA.copy();
        j.revoluteFrameB = frameB.copy();
        j.revoluteAxis = axis.copy();
        j.revolutePerpX = perpX.copy();
        j.revolutePerpY = perpY.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedRevoluteDeltaAngle = deltaAngle;
        j.preparedRevoluteAxialMass = axialMass;
        j.preparedRevoluteSpringSoftness = new Softness(springBiasRate, springMassScale, springImpulseScale);
    }

    static synchronized void restorePrismaticJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            b3Vec2 perpImpulse, b3Vec3 angularImpulse, float springImpulse, float motorImpulse,
            float lowerImpulse, float upperImpulse, b3Transform frameA, b3Transform frameB, b3Vec3 jointAxis,
            b3Vec3 perpAxisY, b3Vec3 perpAxisZ, b3Vec3 deltaCenter, float deltaAngle, b3Matrix3 rotationMass,
            float springBiasRate, float springMassScale, float springImpulseScale) {
        JointSlot j = requirePrismaticJoint(id);
        j.prismaticPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.prismaticPerpImpulse = new b3Vec2(perpImpulse);
        j.prismaticAngularImpulse = angularImpulse.copy();
        j.prismaticSpringImpulse = springImpulse;
        j.prismaticMotorImpulse = motorImpulse;
        j.prismaticLowerImpulse = lowerImpulse;
        j.prismaticUpperImpulse = upperImpulse;
        j.preparedPrismaticFrameA = frameA.copy();
        j.preparedPrismaticFrameB = frameB.copy();
        j.preparedPrismaticJointAxis = jointAxis.copy();
        j.preparedPrismaticPerpAxisY = perpAxisY.copy();
        j.preparedPrismaticPerpAxisZ = perpAxisZ.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedPrismaticDeltaAngle = deltaAngle;
        j.preparedPrismaticRotationMass = rotationMass.copy();
        j.preparedPrismaticSpringSoftness = new Softness(springBiasRate, springMassScale, springImpulseScale);
    }

    static synchronized void restoreWheelJointRuntimeForReplay(b3JointId id, int indexA, int indexB,
            float invMassA, float invMassB, b3Matrix3 invIA, b3Matrix3 invIB, float constraintBiasRate,
            float constraintMassScale, float constraintImpulseScale, boolean fixedRotation,
            b3Vec2 linearImpulse, b3Vec2 angularImpulse, float spinImpulse, float suspensionSpringImpulse,
            float lowerSuspensionImpulse, float upperSuspensionImpulse, float steeringSpringImpulse,
            float lowerSteeringImpulse, float upperSteeringImpulse, b3Transform frameA, b3Transform frameB,
            b3Vec3 deltaCenter, float spinMass, float suspensionMass, float steeringMass,
            float suspensionBiasRate, float suspensionMassScale, float suspensionImpulseScale,
            float steeringBiasRate, float steeringMassScale, float steeringImpulseScale,
            boolean enableSteeringMotor) {
        JointSlot j = requireWheelJoint(id);
        j.wheelPrepared = true;
        j.preparedIndexA = indexA;
        j.preparedIndexB = indexB;
        j.preparedInvMassA = invMassA;
        j.preparedInvMassB = invMassB;
        j.preparedInvIA = invIA.copy();
        j.preparedInvIB = invIB.copy();
        j.preparedConstraintSoftness = new Softness(constraintBiasRate, constraintMassScale,
                constraintImpulseScale);
        j.preparedFixedRotation = fixedRotation;
        j.wheelLinearImpulse = new b3Vec2(linearImpulse);
        j.wheelAngularImpulse = new b3Vec2(angularImpulse);
        j.wheelSpinImpulse = spinImpulse;
        j.wheelSuspensionSpringImpulse = suspensionSpringImpulse;
        j.wheelLowerSuspensionImpulse = lowerSuspensionImpulse;
        j.wheelUpperSuspensionImpulse = upperSuspensionImpulse;
        j.wheelSteeringSpringImpulse = steeringSpringImpulse;
        j.wheelLowerSteeringImpulse = lowerSteeringImpulse;
        j.wheelUpperSteeringImpulse = upperSteeringImpulse;
        j.preparedWheelFrameA = frameA.copy();
        j.preparedWheelFrameB = frameB.copy();
        j.preparedDeltaCenter = deltaCenter.copy();
        j.preparedWheelSpinMass = spinMass;
        j.preparedWheelSuspensionMass = suspensionMass;
        j.preparedWheelSteeringMass = steeringMass;
        j.preparedWheelSuspensionSoftness = new Softness(suspensionBiasRate, suspensionMassScale,
                suspensionImpulseScale);
        j.preparedWheelSteeringSoftness = new Softness(steeringBiasRate, steeringMassScale,
                steeringImpulseScale);
        j.wheelEnableSteeringMotor = enableSteeringMotor;
    }

    static synchronized b3AABB computeBodyAabb(b3BodyId id) {
        BodySlot body = requireBody(id);
        if (body.shapeIndices.isEmpty()) {
            return new b3AABB(body.position, body.position);
        }
        b3AABB result = WORLDS.get(body.worldIndex).shapes.get(body.shapeIndices.get(0)).aabb.copy();
        for (int i = 1; i < body.shapeIndices.size(); ++i) {
            result = b3AABB_Union(result,
                    WORLDS.get(body.worldIndex).shapes.get(body.shapeIndices.get(i)).aabb);
        }
        return result;
    }

    static synchronized float getBodyClosestPoint(b3BodyId id, b3Vec3 result, b3Vec3 target) {
        if (result == null || target == null || !b3IsValidVec3(target)) {
            throw new IllegalArgumentException("invalid closest point query");
        }
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3Transform transform = new b3Transform(new b3Vec3(body.position), body.rotation);
        float closest = Float.MAX_VALUE;
        b3Vec3 point = transform.p.copy();
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(new b3Vec3[] { target }, 1, 0.0f);
        input.transform = transform;
        input.useRadii = false;
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (!isConvex(shape)) {
                continue;
            }
            input.proxyB = shapeProxy(shape);
            b3DistanceOutput output = b3ShapeDistance(input, new b3SimplexCache(), null, 0);
            if (output.distance < closest) {
                closest = output.distance;
                point = output.pointB;
            }
        }
        result.x = point.x;
        result.y = point.y;
        result.z = point.z;
        return closest;
    }

    static synchronized b3BodyCastResult castBodyRay(b3BodyId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, float maxFraction, b3WorldTransform bodyTransform) {
        if (origin == null || translation == null || filter == null || bodyTransform == null
                || !b3IsValidPosition(origin) || !b3IsValidVec3(translation)
                || !b3IsValidTransform(new b3Transform(new b3Vec3(bodyTransform.p), bodyTransform.q))
                || !b3IsValidFloat(maxFraction)) {
            throw new IllegalArgumentException("invalid body ray cast");
        }
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3BodyCastResult result = new b3BodyCastResult();
        b3RayCastInput input = new b3RayCastInput(new b3Vec3(), translation, maxFraction);
        b3Transform transform = new b3Transform(new b3Vec3(bodyTransform.p.x - origin.x,
                bodyTransform.p.y - origin.y, bodyTransform.p.z - origin.z), bodyTransform.q);
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (!shouldQueryCollide(shape.filter, filter)) {
                continue;
            }
            b3CastOutput output = rayCastShape(shape, transform, input);
            if (!output.hit || output.fraction > input.maxFraction) {
                continue;
            }
            fillBodyCastResult(result, id, shape, origin, output);
            input.maxFraction = output.fraction;
        }
        return result;
    }

    static synchronized b3BodyCastResult castBodyShape(b3BodyId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, float maxFraction, boolean canEncroach,
            b3WorldTransform bodyTransform) {
        validateBodyShapeQuery(origin, proxy, filter, bodyTransform);
        if (translation == null || !b3IsValidVec3(translation) || !b3IsValidFloat(maxFraction)) {
            throw new IllegalArgumentException("invalid body shape cast");
        }
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3BodyCastResult result = new b3BodyCastResult();
        b3ShapeCastInput input = new b3ShapeCastInput();
        input.proxy = proxy;
        input.translation = translation.copy();
        input.maxFraction = maxFraction;
        input.canEncroach = canEncroach;
        b3Transform transform = new b3Transform(new b3Vec3(bodyTransform.p.x - origin.x,
                bodyTransform.p.y - origin.y, bodyTransform.p.z - origin.z), bodyTransform.q);
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (!shouldQueryCollide(shape.filter, filter)) {
                continue;
            }
            b3CastOutput output = shapeCastShape(shape, transform, input);
            if (!output.hit || output.fraction > input.maxFraction) {
                continue;
            }
            fillBodyCastResult(result, id, shape, origin, output);
            input.maxFraction = output.fraction;
        }
        return result;
    }

    static synchronized boolean overlapBodyShape(b3BodyId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3WorldTransform bodyTransform) {
        validateBodyShapeQuery(origin, proxy, filter, bodyTransform);
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3Transform transform = new b3Transform(new b3Vec3(bodyTransform.p.x - origin.x,
                bodyTransform.p.y - origin.y, bodyTransform.p.z - origin.z), bodyTransform.q);
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (shouldQueryCollide(shape.filter, filter) && overlapShape(shape, transform, proxy)) {
                return true;
            }
        }
        return false;
    }

    static synchronized int collideBodyMover(b3BodyId id, b3BodyPlaneResult[] output, int capacity,
            b3Pos origin, b3Capsule mover, b3QueryFilter filter, b3WorldTransform bodyTransform) {
        if (output == null || origin == null || mover == null || filter == null || bodyTransform == null
                || capacity < 0 || !b3IsValidPosition(origin)) {
            throw new IllegalArgumentException("invalid body mover query");
        }
        int limit = b3MinInt(capacity, output.length);
        if (limit == 0) {
            return 0;
        }
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3Transform transform = new b3Transform(new b3Vec3(bodyTransform.p.x - origin.x,
                bodyTransform.p.y - origin.y, bodyTransform.p.z - origin.z), bodyTransform.q);
        int count = 0;
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (!isConvex(shape) || !shouldQueryCollide(shape.filter, filter)) {
                continue;
            }
            b3PlaneResult[] planes = { new b3PlaneResult() };
            if (collideMoverShape(planes, shape, transform, mover) > 0) {
                b3BodyPlaneResult item = new b3BodyPlaneResult();
                item.shapeId = new b3ShapeId(shape.index + 1, id.world0, shape.generation);
                item.result = copyPlaneResult(planes[0]);
                output[count++] = item;
                if (count == limit) {
                    return count;
                }
            }
        }
        return count;
    }

    private static void validateBodyShapeQuery(b3Pos origin, b3ShapeProxy proxy, b3QueryFilter filter,
            b3WorldTransform transform) {
        if (origin == null || proxy == null || proxy.points == null || filter == null || transform == null
                || proxy.count <= 0 || proxy.count > proxy.points.length || !b3IsValidPosition(origin)
                || !b3IsValidFloat(proxy.radius) || proxy.radius < 0) {
            throw new IllegalArgumentException("invalid body shape query");
        }
        for (int i = 0; i < proxy.count; ++i) {
            if (proxy.points[i] == null || !b3IsValidVec3(proxy.points[i])) {
                throw new IllegalArgumentException("invalid body shape query");
            }
        }
    }

    private static void fillBodyCastResult(b3BodyCastResult result, b3BodyId bodyId, ShapeSlot shape,
            b3Pos origin, b3CastOutput output) {
        result.shapeId = new b3ShapeId(shape.index + 1, bodyId.world0, shape.generation);
        result.point = b3OffsetPos(origin, output.point);
        result.normal = output.normal.copy();
        result.fraction = output.fraction;
        result.triangleIndex = output.triangleIndex;
        result.userMaterialId = shapeMaterialId(shape, output.materialIndex);
        result.iterations = output.iterations;
        result.hit = true;
    }

    private static b3PlaneResult copyPlaneResult(b3PlaneResult source) {
        b3PlaneResult result = new b3PlaneResult();
        result.plane = new b3Plane(source.plane.normal, source.plane.offset);
        result.point = source.point.copy();
        result.triangleIndex = source.triangleIndex;
        result.childIndex = source.childIndex;
        result.materialIndex = source.materialIndex;
        return result;
    }

    static synchronized b3BodyTOIResult timeOfImpactBodyMover(b3BodyId id, b3Pos origin,
            b3Capsule mover, b3Vec3 translation, b3QueryFilter filter,
            b3WorldTransform transform1, b3WorldTransform transform2) {
        if (mover == null || translation == null || !b3IsValidVec3(translation)
                || transform1 == null || transform2 == null || !b3IsValidPosition(transform1.p)
                || !b3IsValidPosition(transform2.p) || !b3IsNormalizedQuat(transform1.q)
                || !b3IsNormalizedQuat(transform2.q)) {
            throw new IllegalArgumentException("invalid body mover sweep");
        }
        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { mover.center1, mover.center2 }, 2, mover.radius);
        validateBodyShapeQuery(origin, proxy, filter, transform1);
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        b3BodyTOIResult result = new b3BodyTOIResult();
        result.fraction = 1.0f;
        b3TOIInput input = new b3TOIInput();
        input.useFullTOIRadius = world.useFullTOIRadius;
        input.proxyB = proxy;
        input.sweepA.c1 = b3TransformPoint(b3ToRelativeTransform(transform1, origin), body.localCenter);
        input.sweepA.c2 = b3TransformPoint(b3ToRelativeTransform(transform2, origin), body.localCenter);
        input.sweepA.q1 = transform1.q.copy();
        input.sweepA.q2 = transform2.q.copy();
        input.sweepA.localCenter = body.localCenter.copy();
        input.sweepB.c2 = translation.copy();
        input.maxFraction = 1.0f;
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            if (!isConvex(shape) || !shouldQueryCollide(shape.filter, filter)) {
                continue;
            }
            input.proxyA = shapeProxy(shape);
            b3TOIOutput output = b3TimeOfImpact(input);
            if (0.0f < output.fraction && output.fraction < result.fraction) {
                input.maxFraction = output.fraction;
                result.point = b3OffsetPos(origin, output.point);
                result.normal = output.normal.copy();
                result.fraction = output.fraction;
                result.shapeId = new b3ShapeId(shape.index + 1, world.index, shape.generation);
            }
        }
        return result;
    }

    static synchronized b3AABB[] getShapeBoundsForTest(b3ShapeId id) {
        ShapeSlot shape = requireShape(id);
        return new b3AABB[] { shape.aabb.copy(), shape.fatAabb.copy() };
    }

    static synchronized int getShapeProxyKeyForTest(b3ShapeId id) {
        return requireShape(id).proxyKey;
    }

    static synchronized int getNameCountForTest(b3WorldId id) {
        return requireWorld(id).names.size();
    }

    static synchronized float getBodySleepTimeForTest(b3BodyId id) {
        return requireBody(id).sleepTime;
    }

    static synchronized int getCompoundShapeCountForTest(b3WorldId id) {
        return requireWorld(id).compoundShapeCount;
    }

    static synchronized b3BroadPhase getBroadPhaseForTest(b3WorldId id) {
        return requireWorld(id).broadPhase;
    }

    static synchronized int getContactCountForTest(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        return b3GetIdCount(w.contactIdPool);
    }

    static synchronized boolean isBodyDirtyMassForTest(b3BodyId id) {
        return requireBody(id).dirtyMass;
    }

    static synchronized int[] getBodyFlagsForTest(b3BodyId id) {
        BodySlot body = requireBody(id);
        return new int[] { bodyFlags(body) | body.bodyTransientFlags,
                bodyFlags(body) | body.simTransientFlags };
    }

    static synchronized boolean isBodyGyroEnabledForTest(b3BodyId id) {
        return requireBody(id).enableGyroscopicTorque;
    }

    static synchronized void allowBodyFastRotation(b3BodyId id, boolean enabled) {
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodyAllowFastRotation(world.recording, id, enabled);
        }
        body.allowFastRotation = enabled;
    }

    static synchronized boolean isBodyFastRotationAllowed(b3BodyId id) {
        return requireBody(id).allowFastRotation;
    }

    static synchronized void setBodySafetyFactor(b3BodyId id, float factor) {
        if (!b3IsValidFloat(factor) || factor < 0) {
            throw new IllegalArgumentException("safety factor must be finite and nonnegative");
        }
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.recording != null) {
            B3RecordingPort.recordBodySetSafetyFactor(world.recording, id, factor);
        }
        body.safetyFactor = factor;
    }

    static synchronized float getBodySafetyFactor(b3BodyId id) {
        return requireBody(id).safetyFactor;
    }

    static synchronized float getBodyMinExtent(b3BodyId id) {
        return requireBody(id).minExtent;
    }

    static synchronized b3Vec3 getBodyMaxExtent(b3BodyId id) {
        return requireBody(id).maxExtent.copy();
    }

    static synchronized b3Vec3 getBodyMaxExtentOrigin(b3BodyId id) {
        BodySlot body = requireBody(id);
        return b3Add(body.maxExtent, b3Abs(body.localCenter));
    }

    static synchronized float getBodyMinExtentForTest(b3BodyId id) {
        return requireBody(id).minExtent;
    }

    static synchronized java.util.List<b3ContactId> getContactsForTest(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        java.util.ArrayList<b3ContactId> r = new java.util.ArrayList<>();
        for (ContactSlot c : w.contacts) {
            if (c != null && c.alive) {
                r.add(new b3ContactId(c.index + 1, w.index, c.generation));
            }
        }
        return r;
    }

    static synchronized void updateBroadPhasePairsForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        try {
            updateBroadPhasePairs(world);
        } finally {
            finishCurrentTreeTask(world);
        }
    }

    static synchronized void updateContactsForTest(b3WorldId id) {
        updateContacts(requireWorld(id));
    }

    static synchronized void stepZeroForTest(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        w.contactBeginEvents.clear();
        w.contactEndEvents.clear();
        w.sensorBeginEvents.clear();
        w.sensorEndEvents.clear();
        updateBroadPhasePairs(w);
        updateContacts(w);
        finishCurrentTreeTask(w);
        updateSensors(w);
        rebuildSolverSets(w);
    }

    static synchronized int[] getBroadPhaseContactsForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        java.util.ArrayList<Integer> values = new java.util.ArrayList<>();
        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive) {
                continue;
            }
            values.add(contact.shapeA);
            values.add(contact.shapeB);
            values.add(contact.childIndex);
        }
        return values.stream().mapToInt(Integer::intValue).toArray();
    }

    static synchronized int getIslandCountForTest(b3WorldId id) {
        int count = 0;
        for (IslandSlot island : requireWorld(id).islands) {
            if (island != null && island.alive) {
                count++;
            }
        }
        return count;
    }

    static synchronized int getBroadPhaseTreeRootForTest(b3WorldId id, int bodyType) {
        if (bodyType < 0 || bodyType >= b3_bodyTypeCount) {
            throw new IllegalArgumentException("invalid body type");
        }
        return requireWorld(id).broadPhase.trees[bodyType].nodes[0].flagIndex;
    }

    static synchronized int getBodyIslandSizeForTest(b3BodyId id) {
        BodySlot body = requireBody(id);
        if (body.islandId == B3_NULL_INDEX) {
            return 0;
        }
        return WORLDS.get(body.worldIndex).islands.get(body.islandId).bodies.size();
    }

    static synchronized int getBodyIslandJointCountForTest(b3BodyId id) {
        BodySlot body = requireBody(id);
        if (body.islandId == B3_NULL_INDEX) {
            return 0;
        }
        return WORLDS.get(body.worldIndex).islands.get(body.islandId).joints.size();
    }

    static synchronized int getBodySolverSetForTest(b3BodyId id) {
        BodySlot body = requireBody(id);
        WorldSlot world = WORLDS.get(body.worldIndex);
        rebuildSolverSets(world);
        return body.setIndex;
    }

    static synchronized int getContactSolverSetForTest(b3ContactId id) {
        ContactSlot contact = requireContact(id);
        WorldSlot world = WORLDS.get(contact.worldIndex);
        rebuildSolverSets(world);
        return contact.setIndex;
    }

    static synchronized int getJointSolverSetForTest(b3JointId id) {
        JointSlot joint = requireJoint(id);
        WorldSlot world = WORLDS.get(joint.worldIndex);
        rebuildSolverSets(world);
        return joint.setIndex;
    }

    static synchronized int getSolverSetBodyCountForTest(b3WorldId id, int setIndex) {
        WorldSlot world = requireWorld(id);
        rebuildSolverSets(world);
        return requireSolverSet(world, setIndex).bodies.size();
    }

    static synchronized int getSolverSetContactCountForTest(b3WorldId id, int setIndex) {
        WorldSlot world = requireWorld(id);
        rebuildSolverSets(world);
        return requireSolverSet(world, setIndex).contacts.size();
    }

    static synchronized int getSolverSetJointCountForTest(b3WorldId id, int setIndex) {
        WorldSlot world = requireWorld(id);
        rebuildSolverSets(world);
        return requireSolverSet(world, setIndex).joints.size();
    }

    static synchronized int getSolverSetIslandCountForTest(b3WorldId id, int setIndex) {
        WorldSlot world = requireWorld(id);
        rebuildSolverSets(world);
        return requireSolverSet(world, setIndex).islands.size();
    }

    static synchronized int getSolverSetCountForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        rebuildSolverSets(world);
        return b3GetIdCount(world.solverSetIdPool);
    }

    static synchronized long getWorldStateHashForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        long hash = 0xcbf29ce484222325L;
        for (BodySlot body : world.bodies) {
            if (body == null || !body.alive) {
                continue;
            }
            hash = fnvPosition(hash, body.position);
            hash = fnvFloat(hash, body.rotation.v.x);
            hash = fnvFloat(hash, body.rotation.v.y);
            hash = fnvFloat(hash, body.rotation.v.z);
            hash = fnvFloat(hash, body.rotation.s);
            if (body.enabled && body.type != b3_staticBody && body.awake) {
                hash = fnvFloat(hash, body.linearVelocity.x);
                hash = fnvFloat(hash, body.linearVelocity.y);
                hash = fnvFloat(hash, body.linearVelocity.z);
                hash = fnvFloat(hash, body.angularVelocity.x);
                hash = fnvFloat(hash, body.angularVelocity.y);
                hash = fnvFloat(hash, body.angularVelocity.z);
            }
        }
        return hash;
    }

    static synchronized int[] getBodyStateBitsForTest(b3WorldId id, int bodyIndex) {
        WorldSlot world = requireWorld(id);
        if (bodyIndex < 0 || bodyIndex >= world.bodies.size()) {
            throw new IllegalArgumentException("invalid body index");
        }
        BodySlot body = world.bodies.get(bodyIndex);
        if (body == null || !body.alive) {
            throw new IllegalArgumentException("body slot is not live");
        }
        return new int[] { Float.floatToRawIntBits(body.position.x), Float.floatToRawIntBits(body.position.y),
                Float.floatToRawIntBits(body.position.z), Float.floatToRawIntBits(body.rotation.v.x),
                Float.floatToRawIntBits(body.rotation.v.y), Float.floatToRawIntBits(body.rotation.v.z),
                Float.floatToRawIntBits(body.rotation.s), Float.floatToRawIntBits(body.linearVelocity.x),
                Float.floatToRawIntBits(body.linearVelocity.y),
                Float.floatToRawIntBits(body.linearVelocity.z),
                Float.floatToRawIntBits(body.angularVelocity.x),
                Float.floatToRawIntBits(body.angularVelocity.y),
                Float.floatToRawIntBits(body.angularVelocity.z) };
    }

    static synchronized b3BodyId getBodyIdForTest(b3WorldId id, int bodyIndex) {
        WorldSlot world = requireWorld(id);
        if (bodyIndex < 0 || bodyIndex >= world.bodies.size()) {
            throw new IllegalArgumentException("invalid body index");
        }
        BodySlot body = world.bodies.get(bodyIndex);
        if (body == null || !body.alive) {
            throw new IllegalArgumentException("body slot is not live");
        }
        return new b3BodyId(body.index + 1, body.worldIndex, body.generation);
    }

    static synchronized java.util.List<String> getConstraintGraphLinesForTest(b3WorldId id) {
        SnapshotGraph graph = buildSnapshotGraph(requireWorld(id));
        java.util.ArrayList<String> lines = new java.util.ArrayList<>(B3_GRAPH_COLOR_COUNT);
        for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
            StringBuilder line = new StringBuilder("graph ").append(color).append(" joints ")
                    .append(graph.jointsByColor[color].size());
            for (int jointId : graph.jointsByColor[color]) {
                line.append(' ').append(jointId);
            }
            line.append(" convex ").append(graph.convexContactsByColor[color].size());
            for (int contactId : graph.convexContactsByColor[color]) {
                line.append(' ').append(contactId);
            }
            line.append(" contacts ").append(graph.contactsByColor[color].size());
            for (int contactId : graph.contactsByColor[color]) {
                line.append(' ').append(contactId);
            }
            lines.add(line.toString());
        }
        return lines;
    }

    static synchronized void setAllShapeRollingResistanceForTest(b3WorldId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid rolling resistance");
        }
        WorldSlot world = requireWorld(id);
        for (ShapeSlot shape : world.shapes) {
            if (shape != null && shape.alive) {
                for (b3SurfaceMaterial material : shape.materials) {
                    material.rollingResistance = value;
                }
            }
        }
    }

    static synchronized void setAllShapeFrictionForTest(b3WorldId id, float value) {
        if (!b3IsValidFloat(value) || value < 0) {
            throw new IllegalArgumentException("invalid friction");
        }
        WorldSlot world = requireWorld(id);
        for (ShapeSlot shape : world.shapes) {
            if (shape != null && shape.alive) {
                for (b3SurfaceMaterial material : shape.materials) {
                    material.friction = value;
                }
            }
        }
    }

    static synchronized void disableAllShapeContactsForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        for (ShapeSlot shape : world.shapes) {
            if (shape != null && shape.alive) {
                shape.filter.maskBits = 0;
            }
        }
    }

    static synchronized int[] getContactBodyIndicesForTest(b3WorldId id, int contactIndex) {
        WorldSlot world = requireWorld(id);
        ContactSlot contact = world.contacts.get(contactIndex);
        return new int[] { world.shapes.get(contact.shapeA).bodyIndex,
                world.shapes.get(contact.shapeB).bodyIndex };
    }

    static synchronized String getContactMeshCacheLineForTest(b3WorldId id, int contactIndex) {
        WorldSlot world = requireWorld(id);
        ContactSlot contact = world.contacts.get(contactIndex);
        StringBuilder line = new StringBuilder("mesh-cache ").append(contactIndex).append(' ')
                .append(contact.meshCaches.size());
        for (java.util.Map.Entry<Integer, TriangleContactCache> entry : contact.meshCaches.entrySet()) {
            b3SimplexCache cache = entry.getValue().simplex;
            line.append(String.format(java.util.Locale.ROOT, " %d:%d:%08x:%d:%d:%d:%d", entry.getKey(),
                    cache.count, Float.floatToRawIntBits(cache.metric), cache.indexA[0], cache.indexA[1],
                    cache.indexB[0], cache.indexB[1]));
        }
        return line.toString();
    }

    static synchronized int[] getMeshContactStateForTest(b3ContactId id, int kind) {
        ContactSlot contact = requireContact(id);
        java.util.ArrayList<Integer> bits = new java.util.ArrayList<>();
        bits.add(contact.shapeA);
        bits.add(contact.shapeB);
        bits.add(contact.childIndex);
        bits.add(Float.floatToRawIntBits(contact.friction));
        bits.add(Float.floatToRawIntBits(contact.restitution));
        bits.add(Float.floatToRawIntBits(contact.rollingResistance));
        bits.add(Float.floatToRawIntBits(contact.tangentVelocity.x));
        bits.add(Float.floatToRawIntBits(contact.tangentVelocity.y));
        bits.add(Float.floatToRawIntBits(contact.tangentVelocity.z));
        bits.add(contact.meshCaches.size());
        for (java.util.Map.Entry<Integer, TriangleContactCache> entry : contact.meshCaches.entrySet()) {
            bits.add(entry.getKey());
            if (kind == 2) {
                b3SATCache cache = entry.getValue().sat;
                bits.add(Float.floatToRawIntBits(cache.separation));
                bits.add(cache.type);
                bits.add(cache.indexA);
                bits.add(cache.indexB);
                bits.add(cache.hit);
            } else if (kind == 1) {
                b3SimplexCache cache = entry.getValue().simplex;
                bits.add(Float.floatToRawIntBits(cache.metric));
                bits.add(cache.count);
                for (int i = 0; i < cache.count; i++) {
                    bits.add(cache.indexA[i]);
                }
                for (int i = 0; i < cache.count; i++) {
                    bits.add(cache.indexB[i]);
                }
            }
        }
        return bits.stream().mapToInt(Integer::intValue).toArray();
    }

    static synchronized java.util.List<String> getJointRuntimeLinesForTest(b3WorldId id, int first,
            int last) {
        WorldSlot world = requireWorld(id);
        java.util.ArrayList<String> lines = new java.util.ArrayList<>();
        for (int jointIndex = first; jointIndex <= last; ++jointIndex) {
            JointSlot joint = world.joints.get(jointIndex);
            StringBuilder line = new StringBuilder(String.format(java.util.Locale.ROOT,
                    "joint-runtime %d %d %d %d", jointIndex, joint.type, joint.bodyA, joint.bodyB));
            if (joint.type == b3_revoluteJoint) {
                line.append(
                        String.format(java.util.Locale.ROOT, " %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                                Float.floatToRawIntBits(joint.revoluteLinearImpulse.x),
                                Float.floatToRawIntBits(joint.revoluteLinearImpulse.y),
                                Float.floatToRawIntBits(joint.revoluteLinearImpulse.z),
                                Float.floatToRawIntBits(joint.revolutePerpImpulse.x),
                                Float.floatToRawIntBits(joint.revolutePerpImpulse.y),
                                Float.floatToRawIntBits(joint.revoluteSpringImpulse),
                                Float.floatToRawIntBits(joint.revoluteMotorImpulse),
                                Float.floatToRawIntBits(joint.revoluteLowerImpulse),
                                Float.floatToRawIntBits(joint.revoluteUpperImpulse)));
            } else if (joint.type == b3_sphericalJoint) {
                line.append(String.format(java.util.Locale.ROOT,
                        " %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                        Float.floatToRawIntBits(joint.sphericalLinearImpulse.x),
                        Float.floatToRawIntBits(joint.sphericalLinearImpulse.y),
                        Float.floatToRawIntBits(joint.sphericalLinearImpulse.z),
                        Float.floatToRawIntBits(joint.sphericalSpringImpulse.x),
                        Float.floatToRawIntBits(joint.sphericalSpringImpulse.y),
                        Float.floatToRawIntBits(joint.sphericalSpringImpulse.z),
                        Float.floatToRawIntBits(joint.sphericalMotorImpulse.x),
                        Float.floatToRawIntBits(joint.sphericalMotorImpulse.y),
                        Float.floatToRawIntBits(joint.sphericalMotorImpulse.z),
                        Float.floatToRawIntBits(joint.sphericalLowerTwistImpulse),
                        Float.floatToRawIntBits(joint.sphericalUpperTwistImpulse),
                        Float.floatToRawIntBits(joint.sphericalSwingImpulse)));
            }
            lines.add(line.toString());
        }
        return lines;
    }

    static synchronized java.util.List<String> getContactTriangleManifoldLinesForTest(b3WorldId id,
            int contactIndex) {
        WorldSlot world = requireWorld(id);
        ContactSlot contact = world.contacts.get(contactIndex);
        ShapeSlot shapeA = world.shapes.get(contact.shapeA);
        ShapeSlot shapeB = world.shapes.get(contact.shapeB);
        BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
        BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
        b3Transform aToB = b3InvMulTransforms(new b3Transform(bodyB.position, bodyB.rotation),
                new b3Transform(bodyA.position, bodyA.rotation));
        b3Matrix3 relative = b3MakeMatrixFromQuat(aToB.q);
        b3Matrix3 matrixB = b3MakeMatrixFromQuat(bodyB.rotation);
        java.util.ArrayList<String> lines = new java.util.ArrayList<>();
        for (java.util.Map.Entry<Integer, TriangleContactCache> entry : contact.meshCaches.entrySet()) {
            int triangleIndex = entry.getKey();
            b3Triangle triangle = b3GetMeshTriangle(shapeA.mesh, triangleIndex);
            b3Vec3[] vertices = b3Vec3.array(3);
            for (int i = 0; i < 3; ++i) {
                vertices[i] = b3Add(b3MulMV(relative, triangle.vertices[i]), aToB.p);
            }
            if (triangleIndex == 406) {
                StringBuilder input = new StringBuilder("triangle-input ").append(contactIndex);
                for (b3Vec3 vertex : vertices) {
                    input.append(String.format(java.util.Locale.ROOT, " %08x %08x %08x",
                            Float.floatToRawIntBits(vertex.x), Float.floatToRawIntBits(vertex.y),
                            Float.floatToRawIntBits(vertex.z)));
                }
                input.append(String.format(java.util.Locale.ROOT, " %08x %08x %08x %08x %08x %08x",
                        Float.floatToRawIntBits(shapeB.capsule.center1.x),
                        Float.floatToRawIntBits(shapeB.capsule.center1.y),
                        Float.floatToRawIntBits(shapeB.capsule.center1.z),
                        Float.floatToRawIntBits(shapeB.capsule.center2.x),
                        Float.floatToRawIntBits(shapeB.capsule.center2.y),
                        Float.floatToRawIntBits(shapeB.capsule.center2.z)));
                lines.add(input.toString());
            }
            b3SimplexCache source = entry.getValue().simplex;
            b3SimplexCache cache = new b3SimplexCache();
            cache.metric = source.metric;
            cache.count = source.count;
            System.arraycopy(source.indexA, 0, cache.indexA, 0, 4);
            System.arraycopy(source.indexB, 0, cache.indexB, 0, 4);
            b3LocalManifold manifold = new b3LocalManifold(32);
            manifold.triangleFlags = triangle.flags;
            if (world.currentCrossSeeds != null) {
                b3CollideTriangleAndCapsule(manifold, 32, vertices, shapeB.capsule, cache);
            } else {
                b3CollideCapsuleAndTriangle(manifold, 32, shapeB.capsule, vertices, cache);
            }
            if (manifold.pointCount == 0) {
                continue;
            }
            b3Vec3 triangleNormal = b3Normalize(
                    b3Cross(b3Sub(vertices[1], vertices[0]), b3Sub(vertices[2], vertices[0])));
            b3Vec3 worldNormal = b3MulMV(matrixB, manifold.normal);
            StringBuilder line = new StringBuilder(String.format(java.util.Locale.ROOT,
                    "triangle-manifold %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x"
                            + " %d %d %d %d",
                    contactIndex, triangleIndex, manifold.feature, manifold.pointCount,
                    Float.floatToRawIntBits(manifold.normal.x), Float.floatToRawIntBits(manifold.normal.y),
                    Float.floatToRawIntBits(manifold.normal.z), Float.floatToRawIntBits(triangleNormal.x),
                    Float.floatToRawIntBits(triangleNormal.y), Float.floatToRawIntBits(triangleNormal.z),
                    Float.floatToRawIntBits(b3Dot(manifold.normal, triangleNormal)),
                    Float.floatToRawIntBits(worldNormal.x), Float.floatToRawIntBits(worldNormal.y),
                    Float.floatToRawIntBits(worldNormal.z), triangle.flags, triangle.i1, triangle.i2,
                    triangle.i3));
            for (int i = 0; i < manifold.pointCount; ++i) {
                line.append(String.format(java.util.Locale.ROOT, " %08x",
                        Float.floatToRawIntBits(manifold.points[i].separation)));
            }
            lines.add(line.toString());
        }
        return lines;
    }

    private static long fnvPosition(long hash, b3Pos p) {
        hash = fnvFloat(hash, p.x);
        hash = fnvFloat(hash, p.y);
        return fnvFloat(hash, p.z);
    }

    private static long fnvFloat(long hash, float value) {
        return (hash ^ (Float.floatToRawIntBits(value) & 0xffffffffL)) * 0x100000001b3L;
    }

    static synchronized byte[] getEmptySnapshotForTest(b3WorldId id) {
        WorldSlot world = requireWorld(id);
        if (b3GetIdCount(world.bodyIdPool) != 0 || b3GetIdCount(world.shapeIdPool) != 0
                || b3GetIdCount(world.contactIdPool) != 0 || b3GetIdCount(world.jointIdPool) != 0
                || b3GetIdCount(world.islandIdPool) != 0) {
            throw new IllegalStateException("world is not empty");
        }
        return writeSupportedSnapshot(world, null);
    }

    static synchronized byte[] getBodyOnlySnapshotForTest(b3WorldId id) {
        return writeSnapshotWithoutGraphMutation(requireWorld(id), null);
    }

    static synchronized byte[] getRecordingSnapshotForTest(b3WorldId id, b3Recording recording) {
        return writeSnapshotWithoutGraphMutation(requireWorld(id), recording);
    }

    private static byte[] writeSnapshotWithoutGraphMutation(WorldSlot world, b3Recording recording) {
        long nextOrder = world.nextGraphOrder;
        long[] contactOrders = new long[world.contacts.size()];
        long[] jointOrders = new long[world.joints.size()];
        for (int i = 0; i < contactOrders.length; ++i) {
            contactOrders[i] = world.contacts.get(i).graphOrder;
        }
        for (int i = 0; i < jointOrders.length; ++i) {
            jointOrders[i] = world.joints.get(i).graphOrder;
        }
        try {
            return writeSupportedSnapshot(world, recording);
        } finally {
            for (int i = 0; i < contactOrders.length; ++i) {
                world.contacts.get(i).graphOrder = contactOrders[i];
            }
            for (int i = 0; i < jointOrders.length; ++i) {
                world.joints.get(i).graphOrder = jointOrders[i];
            }
            world.nextGraphOrder = nextOrder;
        }
    }

    private static byte[] writeSupportedSnapshot(WorldSlot world, b3Recording recording) {
        if (world.stepIndex < 0) {
            throw new IllegalStateException("invalid snapshot step index");
        }
        for (ShapeSlot shape : world.shapes) {
            if (shape.alive &&
                    (shape.type == b3_hullShape || shape.type == b3_meshShape || shape.type == b3_heightShape
                            || shape.type == b3_compoundShape)
                    && recording == null) {
                throw new IllegalStateException("registered snapshot geometry requires a recording registry");
            }
        }
        // World flag 0x20 opts into extended Java contacts; zero preserves native snapshots.
        rebuildSolverSets(world);
        SnapshotGraph graph = buildSnapshotGraph(world);
        normalizeConstraintGraphOrder(world, graph);
        B3SnapshotWriter w = new B3SnapshotWriter(world.revised);
        w.u32(0x33534E42);
        w.u32(world.revised ? 12 : 11);
        w.u32(world.revised ? B3RecordingPort.SNAPSHOT_12_LAYOUT : 0x2b80ea51);
        w.u32(0);
        w.vec3(world.gravity);
        w.f32(world.hitEventThreshold);
        w.f32(world.restitutionThreshold);
        w.i32(world.restitutionIterations);
        w.f32(world.maximumLinearSpeed);
        w.f32(world.isotropicInertiaTolerance);
        w.f32(world.contactSpeed);
        w.f32(world.contactHertz);
        w.f32(world.contactDampingRatio);
        w.f32(world.contactRecycleDistance);
        w.u64(world.stepIndex);
        w.i32(world.splitIslandId);
        w.f32(world.lastInvH);
        w.f32(world.lastInvDt);
        w.i32(world.endEventArrayIndex);
        w.i32(world.compoundShapeCount);
        writeCapacity(w, world.maxCapacity);
        int flags = (world.enableSleep ? 1 : 0) | (world.enableWarmStarting ? 2 : 0)
                | (world.enableContinuous ? 4 : 0) | (world.enableSpeculative ? 8 : 0)
                | (world.enableRestitutionPropagation ? 16 : 0) | (world.enableDynamicMeshContacts ? 32 : 0)
                | (world.useFullTOIRadius ? 64 : 0);
        w.u8(world.revised ? flags & 31 : flags);
        writeIdPool(w, world.bodyIdPool);
        writeIdPool(w, world.shapeIdPool);
        writeIdPool(w, world.contactIdPool);
        writeIdPool(w, world.jointIdPool);
        writeIdPool(w, world.islandIdPool);
        writeIdPool(w, world.solverSetIdPool);
        w.i32(world.solverSets.size());
        for (SolverSetSlot set : world.solverSets) {
            w.i32(set.active ? set.setIndex : B3_NULL_INDEX);
            w.i32(set.bodies.size());
            for (int bodyId : set.bodies) {
                writeBodySim(w, world, world.bodies.get(bodyId));
            }
            if (set.setIndex == B3_AWAKE_SET) {
                w.i32(set.bodies.size());
                for (int bodyId : set.bodies) {
                    writeBodyState(w, world.bodies.get(bodyId));
                }
            } else {
                w.i32(0);
            }
            if (set.setIndex == B3_AWAKE_SET) {
                w.i32(0);
            } else {
                w.i32(set.joints.size());
                for (int jointId : set.joints) {
                    writeJointSim(w, world, world.joints.get(jointId));
                }
            }
            writeSolverContactIndices(w, world, set);
            w.i32(set.islands.size());
            for (int islandId : set.islands) {
                w.i32(islandId);
            }
        }
        w.i32(world.bodies.size());
        for (BodySlot body : world.bodies) {
            writeBody(w, world, body);
        }
        writeShapes(w, world, recording);
        w.i32(world.shapes.size());
        for (ShapeSlot shape : world.shapes) {
            writeAabb(w, shape.fatAabb);
        }
        writeContacts(w, world, graph);
        writeJoints(w, world, graph);
        writeSensors(w, world);
        w.i32(world.islands.size());
        for (IslandSlot island : world.islands) {
            w.i32(island.setIndex);
            w.i32(island.localIndex);
            w.i32(island.alive ? island.id : B3_NULL_INDEX);
            w.i32(island.alive ? island.constraintRemoveCount : 0);
            w.i32(island.bodies.size());
            for (int bodyId : island.bodies) {
                w.i32(bodyId);
            }
            w.i32(island.contacts.size());
            for (int contactId : island.contacts) {
                ContactSlot contact = world.contacts.get(contactId);
                ShapeSlot a = world.shapes.get(contact.shapeA);
                ShapeSlot b = world.shapes.get(contact.shapeB);
                w.i32(contactId);
                w.i32(a.bodyIndex);
                w.i32(b.bodyIndex);
            }
            w.i32(island.joints.size());
            for (int jointId : island.joints) {
                JointSlot joint = world.joints.get(jointId);
                w.i32(jointId);
                w.i32(joint.bodyA);
                w.i32(joint.bodyB);
            }
        }
        for (b3DynamicTree tree : world.broadPhase.trees) {
            writeSnapshotTree(w, tree);
        }
        writeSnapshotHashSet(w, world.broadPhase.pairSet);
        writeConstraintGraph(w, world, graph);
        writeNames(w, world);
        return w.toByteArray();
    }

    private static byte[] freeSnapshotImage(byte[] imported, int size, int idOffset, int generationOffset,
            long generation) {
        if (imported != null) {
            return imported;
        }
        byte[] image = new byte[size];
        java.nio.ByteBuffer bytes = java.nio.ByteBuffer.wrap(image).order(java.nio.ByteOrder.LITTLE_ENDIAN);
        bytes.putInt(idOffset, B3_NULL_INDEX);
        if (size == 96) {
            bytes.putInt(8, B3_NULL_INDEX);
            bytes.putInt(12, B3_NULL_INDEX);
        } else if (size == 216) {
            bytes.putInt(0, B3_NULL_INDEX);
            bytes.putInt(4, B3_NULL_INDEX);
            bytes.putInt(8, B3_NULL_INDEX);
        } else if (size == 72) {
            bytes.putInt(8, B3_NULL_INDEX);
            bytes.putInt(12, B3_NULL_INDEX);
            bytes.putInt(16, B3_NULL_INDEX);
        }
        if (size == 216) {
            bytes.putInt(generationOffset, (int) generation);
        } else {
            bytes.putShort(generationOffset, (short) generation);
        }
        return image;
    }

    private static boolean snapshotMeshContact(ShapeSlot a, ShapeSlot b, ContactSlot contact) {
        return !(isConvex(b) && (isConvex(a) || a.type == b3_compoundShape
                && b3GetCompoundChild(a.compound, contact.childIndex).type != b3_meshShape));
    }

    private static void writeSnapshotContactCache(B3SnapshotWriter w, WorldSlot world,
            ShapeSlot a, ShapeSlot b, ContactSlot contact) {
        if (snapshotMeshContact(a, b, contact)) {
            w.zeros(16);
            writeAabb(w, contact.meshQueryBounds);
            return;
        }
        if (a.type != b3_compoundShape) {
            writeConvexContactCache(w, a, b, contact);
            return;
        }
        int type = b3GetCompoundChild(a.compound, contact.childIndex).type;
        if (type == b3_hullShape && b.type == b3_hullShape) {
            writeSatCache(w, contact.satCache);
            w.zeros(32);
        } else if (type == b3_hullShape || b.type == b3_hullShape) {
            writeSimplexCache(w, contact.simplexCache);
            w.zeros(24);
        } else {
            w.zeros(40);
        }
    }

    private static void writeSnapshotTriangleCache(B3SnapshotWriter w, int type, TriangleContactCache cache) {
        if (type == b3_hullShape) {
            writeSatCache(w, cache.sat);
            w.zeros(8);
        } else {
            writeSimplexCache(w, cache.simplex);
        }
    }

    private static void writeSatCache(B3SnapshotWriter w, b3SATCache cache) {
        w.f32(cache.separation);
        w.u8(cache.type);
        w.u8(cache.indexA);
        w.u8(cache.indexB);
        w.u8(cache.hit);
    }

    private static void writeSimplexCache(B3SnapshotWriter w, b3SimplexCache cache) {
        w.f32(cache.metric);
        w.u16(cache.count);
        for (int value : cache.indexA) {
            w.u8(value);
        }
        for (int value : cache.indexB) {
            w.u8(value);
        }
        w.u16(0);
    }

    private static void writeBody(B3SnapshotWriter w, WorldSlot world, BodySlot body) {
        if (!body.alive) {
            w.bytes(freeSnapshotImage(body.snapshotFreeImage, 96, 76, 92, body.generation));
            return;
        }
        w.u64(0);
        w.i32(body.setIndex);
        w.i32(body.localIndex);
        w.i32(body.contactIndices.isEmpty() ? B3_NULL_INDEX
                : contactEdgeKey(world, body.contactIndices.get(0), body.index));
        w.i32(body.contactIndices.size());
        w.i32(body.shapeIndices.isEmpty() ? B3_NULL_INDEX : body.shapeIndices.get(0));
        w.i32(body.shapeIndices.size());
        w.i32(B3_NULL_INDEX);
        w.i32(body.jointIndices.isEmpty() ? B3_NULL_INDEX
                : jointEdgeKey(world, body.jointIndices.get(0), body.index));
        w.i32(body.jointIndices.size());
        w.i32(body.islandId);
        w.i32(body.islandIndex);
        w.f32(body.sleepThreshold);
        w.f32(body.sleepTime);
        w.f32(body.sleepVelocity);
        w.f32(body.safetyFactor);
        w.f32(body.mass);
        w.i32(body.bodyMoveIndex);
        w.i32(body.index);
        w.u32(snapshotFlags(w, body, body.bodyTransientFlags));
        w.u32(body.nameId);
        w.i32(body.type);
        w.u16(body.generation);
        w.zeros(2);
    }

    private static void writeBodySim(B3SnapshotWriter w, WorldSlot world, BodySlot body) {
        w.vec3(body.position);
        w.quat(body.rotation);
        w.vec3(body.worldCenter);
        w.u32(snapshotFlags(w, body, body.simTransientFlags));
        w.f32(body.minExtent);
        w.vec3(body.type == b3_staticBody ? SOLVER_ZERO : body.maxExtent);
        w.quat(body.rotation);
        w.vec3(body.worldCenter);
        w.vec3(body.localCenter);
        w.vec3(body.force);
        w.vec3(body.torque);
        w.f32(body.inverseMass);
        w.matrix3(body.inertia);
        w.matrix3(body.localInverseInertia);
        w.matrix3(body.worldInverseInertia);
        w.f32(body.linearDamping);
        w.f32(body.angularDamping);
        w.f32(body.gravityScale);
        w.i32(body.index);
    }

    private static void writeBodyState(B3SnapshotWriter w, BodySlot body) {
        w.vec3(body.linearVelocity);
        w.f32(0);
        w.vec3(body.angularVelocity);
        w.f32(0);
        w.vec3(new b3Vec3());
        w.u32(snapshotFlags(w, body, body.stateTransientFlags));
        w.quat(b3Quat_identity);
    }

    private static void writeShapes(B3SnapshotWriter w, WorldSlot world, b3Recording recording) {
        w.i32(world.shapes.size());
        for (ShapeSlot shape : world.shapes) {
            if (!shape.alive) {
                w.bytes(freeSnapshotImage(shape.snapshotFreeImage, 208, 0, 172, shape.generation));
                w.i32(0);
                w.i32(-1);
                continue;
            }
            BodySlot body = world.bodies.get(shape.bodyIndex);
            int link = body.shapeIndices.indexOf(shape.index);
            int prev = link <= 0 ? B3_NULL_INDEX : body.shapeIndices.get(link - 1);
            int next = link < 0 || link + 1 >= body.shapeIndices.size() ? B3_NULL_INDEX
                    : body.shapeIndices.get(link + 1);
            int geometryId = snapshotGeometryId(shape, recording);
            w.i32(shape.index);
            w.i32(shape.bodyIndex);
            w.i32(prev);
            w.i32(next);
            w.i32(shape.sensorIndex);
            w.i32(shape.proxyKey);
            w.i32(shape.type);
            w.f32(shape.density);
            w.f32(shape.explosionScale);
            w.f32(shape.aabbMargin);
            writeAabb(w, shape.aabb);
            w.vec3(snapshotCentroid(shape));
            writeSnapshotInlineMaterial(w, shape);
            w.u64(0);
            w.u64(shape.filter.categoryBits);
            w.u64(shape.filter.maskBits);
            w.i32(shape.filter.groupIndex);
            w.zeros(4);
            w.u64(0);
            w.u64(0);
            w.u32(shape.nameId);
            w.u16(shape.generation);
            w.u8(shapeFlags(shape));
            w.zeros(1);
            writeRawGeometryUnion(w, shape);
            writeSnapshotOwnedMaterials(w, shape);
            w.i32(shape.type);
            writeSnapshotGeometry(w, shape, geometryId);
        }
    }

    private static void writeContacts(B3SnapshotWriter w, WorldSlot world, SnapshotGraph graph) {
        w.i32(world.contacts.size());
        for (ContactSlot contact : world.contacts) {
            if (!contact.alive) {
                w.bytes(freeSnapshotImage(contact.snapshotFreeImage, 216, 56, 212, contact.generation));
                w.i32(0);
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            w.i32(contact.setIndex);
            w.i32(graph.contactColors[contact.index]);
            w.i32(graph.contactLocalIndices[contact.index]);
            writeContactEdge(w, world, contact, bodyA, 0);
            writeContactEdge(w, world, contact, bodyB, 1);
            w.i32(contact.shapeA);
            w.i32(contact.shapeB);
            w.i32(contact.childIndex);
            w.i32(contact.islandId);
            w.i32(contact.islandIndex);
            w.i32(contact.index);
            w.i32(bodyA.setIndex == B3_AWAKE_SET ? bodyA.localIndex
                    : bodyA.setIndex == B3_STATIC_SET ? -(bodyA.localIndex + 2) : B3_NULL_INDEX);
            w.i32(bodyB.setIndex == B3_AWAKE_SET ? bodyB.localIndex
                    : bodyB.setIndex == B3_STATIC_SET ? -(bodyB.localIndex + 2) : B3_NULL_INDEX);
            w.u32(contactFlags(bodyA, bodyB, shapeA, shapeB, contact));
            w.u64(0);
            w.i32(contact.manifolds == null ? 0 : contact.manifolds.length);
            w.quat(contact.cachedRotationA);
            w.quat(contact.cachedRotationB);
            w.vec3(contact.cachedRelativePose.p);
            w.quat(contact.cachedRelativePose.q);
            w.f32(contact.friction);
            w.zeros(4);
            writeSnapshotContactCache(w, world, shapeA, shapeB, contact);
            w.f32(contact.restitution);
            w.f32(contact.rollingResistance);
            w.vec3(contact.tangentVelocity);
            w.u32((int) contact.generation);
            int manifoldCount = contact.manifolds == null ? 0 : contact.manifolds.length;
            w.i32(manifoldCount);
            if (manifoldCount > 0) {
                for (b3Manifold manifold : contact.manifolds) {
                    writeManifold(w, manifold);
                }
            }
            if (snapshotMeshContact(shapeA, shapeB, contact)) {
                w.i32(contact.meshCaches.size());
                for (java.util.Map.Entry<Integer, TriangleContactCache> entry : contact.meshCaches
                        .entrySet()) {
                    w.i32(entry.getKey());
                    writeSnapshotTriangleCache(w, shapeB.type, entry.getValue());
                }
            }
        }
    }

    private static void writeManifold(B3SnapshotWriter w, b3Manifold manifold) {
        for (b3ManifoldPoint point : manifold.points) {
            w.vec3(point.anchorA);
            w.vec3(point.anchorB);
            w.f32(point.separation);
            w.f32(point.normalImpulse);
            w.f32(point.totalNormalImpulse);
            w.f32(point.normalVelocity);
            w.f32(point.baseSeparation);
            w.u32(point.featureId);
            w.i32(point.triangleIndex);
            w.u8(point.persisted ? 1 : 0);
            w.u8(w.revised ? point.triangleFeature : 0);
            w.u8(w.revised ? point.meshFlags : 0);
            w.u8(0);
        }
        w.vec3(manifold.normal);
        w.f32(manifold.twistImpulse);
        w.vec3(manifold.frictionImpulse);
        w.vec3(manifold.rollingImpulse);
        w.i32(manifold.pointCount);
    }

    private static void writeSnapshotTree(B3SnapshotWriter w, b3DynamicTree tree) {
        w.u64(tree.version);
        w.i32(tree.nodeEnd);
        w.i32(tree.pairFreeList);
        w.i32(tree.proxyCount);
        w.i32(tree.proxyCapacity);
        w.i32(tree.proxyFreeList);
        w.i32(tree.dfsOrdered ? 1 : 0);
        for (int i = 0; i < tree.nodeEnd; i++) {
            b3TreeNode node = tree.nodes[i];
            writeAabb(w, node.aabb);
            w.u32(node.flagIndex);
            w.i32(node.rawValue());
        }
        for (int i = 0; i < tree.nodeEnd; i++) {
            w.i32(tree.parents[i]);
        }
        for (b3TreeProxy proxy : tree.proxies) {
            w.u64(proxy.userData);
            w.u64(proxy.categoryBits);
            w.i32(proxy.node);
            w.i32(proxy.next);
        }
    }

    private static int snapshotGeometryId(ShapeSlot shape, b3Recording recording) {
        if (shape.type == b3_hullShape) {
            return B3RecordingPort.internGeometry(recording, 0, B3HullFormat.write(shape.hull, false));
        }
        if (shape.type == b3_meshShape) {
            return B3RecordingPort.internGeometry(recording, 1,
                    B3MeshFormat.write(shape.mesh.data, false, recording.revised));
        }
        if (shape.type == b3_heightShape) {
            return B3RecordingPort.internGeometry(recording, 2,
                    B3HeightFieldFormat.write(shape.heightField, false, recording.revised));
        }
        if (shape.type == b3_compoundShape) {
            return B3RecordingPort.internGeometry(recording, 3,
                    B3CompoundFormat.write(shape.compound, recording.revised));
        }
        return B3_NULL_INDEX;
    }

    private static int contactEdgeKey(WorldSlot world, int contactId, int bodyId) {
        ContactSlot contact = world.contacts.get(contactId);
        ShapeSlot a = world.shapes.get(contact.shapeA);
        return contactId << 1 | (a.bodyIndex == bodyId ? 0 : 1);
    }

    private static int jointEdgeKey(WorldSlot world, int jointId, int bodyId) {
        return jointId << 1 | (world.joints.get(jointId).bodyA == bodyId ? 0 : 1);
    }

    private static void writeConvexContactCache(B3SnapshotWriter w, ShapeSlot shapeA, ShapeSlot shapeB,
            ContactSlot contact) {
        if (shapeA.type == b3_hullShape && shapeB.type == b3_hullShape) {
            w.f32(contact.satCache.separation);
            w.u8(contact.satCache.type);
            w.u8(contact.satCache.indexA);
            w.u8(contact.satCache.indexB);
            w.u8(contact.satCache.hit);
            w.zeros(32);
        } else if (shapeA.type == b3_hullShape
                && (shapeB.type == b3_sphereShape || shapeB.type == b3_capsuleShape)) {
            w.f32(contact.simplexCache.metric);
            w.u16(contact.simplexCache.count);
            for (int value : contact.simplexCache.indexA) {
                w.u8(value);
            }
            for (int value : contact.simplexCache.indexB) {
                w.u8(value);
            }
            w.u16(0);
            w.zeros(24);
        } else {
            w.zeros(40);
        }
    }

    private static void writeContactEdge(B3SnapshotWriter w, WorldSlot world, ContactSlot contact,
            BodySlot body, int edge) {
        int position = body.contactIndices.indexOf(contact.index);
        int prev = position <= 0 ? B3_NULL_INDEX
                : contactEdgeKey(world, body.contactIndices.get(position - 1), body.index);
        int next = position < 0 || position + 1 >= body.contactIndices.size() ? B3_NULL_INDEX
                : contactEdgeKey(world, body.contactIndices.get(position + 1), body.index);
        w.i32(body.index);
        w.i32(prev);
        w.i32(next);
    }

    private static void writeJoints(B3SnapshotWriter w, WorldSlot world, SnapshotGraph graph) {
        w.i32(world.joints.size());
        for (JointSlot joint : world.joints) {
            if (!joint.alive) {
                w.bytes(freeSnapshotImage(joint.snapshotFreeImage, 72, 44, 64, joint.generation));
                continue;
            }
            BodySlot bodyA = world.bodies.get(joint.bodyA);
            BodySlot bodyB = world.bodies.get(joint.bodyB);
            w.u64(0);
            w.i32(joint.setIndex);
            w.i32(graph.jointColors[joint.index]);
            w.i32(graph.jointLocalIndices[joint.index]);
            writeJointEdge(w, world, joint, bodyA);
            writeJointEdge(w, world, joint, bodyB);
            w.i32(joint.index);
            w.i32(joint.islandId);
            w.i32(joint.islandIndex);
            w.f32(joint.drawScale);
            w.i32(joint.type);
            w.u16(joint.generation);
            w.u8(joint.collideConnected ? 1 : 0);
            w.zeros(5);
        }
    }

    private static void writeJointEdge(B3SnapshotWriter w, WorldSlot world, JointSlot joint, BodySlot body) {
        int position = body.jointIndices.indexOf(joint.index);
        int prev = position <= 0 ? B3_NULL_INDEX
                : jointEdgeKey(world, body.jointIndices.get(position - 1), body.index);
        int next = position < 0 || position + 1 >= body.jointIndices.size() ? B3_NULL_INDEX
                : jointEdgeKey(world, body.jointIndices.get(position + 1), body.index);
        w.i32(body.index);
        w.i32(prev);
        w.i32(next);
    }

    private static void writeJointSim(B3SnapshotWriter w, WorldSlot world, JointSlot joint) {
        int start = w.position();
        if (joint.type == b3_distanceJoint) {
            writeDistanceJointSim(w, world, joint);
        } else if (joint.type == b3_filterJoint) {
            writeFilterJointSim(w, joint);
        } else if (joint.type == b3_motorJoint) {
            writeMotorJointSim(w, joint);
        } else if (joint.type == b3_parallelJoint) {
            writeParallelJointSim(w, joint);
        } else if (joint.type == b3_weldJoint) {
            writeWeldJointSim(w, joint);
        } else if (joint.type == b3_sphericalJoint) {
            writeSphericalJointSim(w, joint);
        } else if (joint.type == b3_revoluteJoint) {
            writeRevoluteJointSim(w, joint);
        } else if (joint.type == b3_prismaticJoint) {
            writePrismaticJointSim(w, joint);
        } else if (joint.type == b3_wheelJoint) {
            writeWheelJointSim(w, joint);
        } else if (w.revised && joint.extension != null) {
            writeJointCommon(w, joint, true);
            joint.extension.writeSnapshot(w);
        } else {
            throw new IllegalStateException("unsupported snapshot joint type");
        }
        if (w.revised) {
            w.zeros(start + 460 - w.position());
        }
    }

    private static void writeDistanceJointSim(B3SnapshotWriter w, WorldSlot world, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.distancePrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.distancePrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.distancePrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.distancePrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.distancePrepared ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(0);
        w.zeros(3);
        w.f32(joint.length);
        w.f32(joint.hertz);
        w.f32(joint.dampingRatio);
        w.f32(joint.lowerSpringForce);
        w.f32(joint.upperSpringForce);
        w.f32(joint.minLength);
        w.f32(joint.maxLength);
        w.f32(joint.maxMotorForce);
        w.f32(joint.motorSpeed);
        w.f32(joint.impulse);
        w.f32(joint.lowerImpulse);
        w.f32(joint.upperImpulse);
        w.f32(joint.motorImpulse);
        w.i32(joint.distancePrepared ? joint.preparedIndexA : 0);
        w.i32(joint.distancePrepared ? joint.preparedIndexB : 0);
        w.vec3(joint.distancePrepared ? joint.preparedAnchorA : new b3Vec3());
        w.vec3(joint.distancePrepared ? joint.preparedAnchorB : new b3Vec3());
        w.vec3(joint.distancePrepared ? joint.preparedDeltaCenter : new b3Vec3());
        Softness distance = joint.distancePrepared ? joint.preparedDistanceSoftness : new Softness();
        w.f32(distance.biasRate);
        w.f32(distance.massScale);
        w.f32(distance.impulseScale);
        w.f32(joint.distancePrepared ? joint.preparedAxialMass : 0);
        w.u8(joint.enableSpring ? 1 : 0);
        w.u8(joint.enableLimit ? 1 : 0);
        w.u8(joint.enableMotor ? 1 : 0);
        w.u8(0);
        w.zeros(144);
    }

    private static void writeUnpreparedJointCommon(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(0);
        w.f32(0);
        w.matrix3(new b3Matrix3());
        w.matrix3(new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness soft = WORLDS.get(joint.worldIndex).currentCrossSeeds != null
                ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(soft.biasRate);
        w.f32(soft.massScale);
        w.f32(soft.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(0);
        w.zeros(3);
    }

    private static void writeFilterJointSim(B3SnapshotWriter w, JointSlot joint) {
        writeUnpreparedJointCommon(w, joint);
        w.zeros(260);
    }

    private static void writeMotorJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.motorPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.motorPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.motorPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.motorPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.motorPrepared ? joint.preparedConstraintSoftness : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.motorPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.vec3(joint.linearVelocityTarget);
        w.vec3(joint.angularVelocityTarget);
        w.f32(joint.maxVelocityForce);
        w.f32(joint.maxVelocityTorque);
        w.f32(joint.linearHertz);
        w.f32(joint.linearDampingRatio);
        w.f32(joint.maxSpringForce);
        w.f32(joint.angularHertz);
        w.f32(joint.angularDampingRatio);
        w.f32(joint.maxSpringTorque);
        w.vec3(joint.linearVelocityImpulse);
        w.vec3(joint.angularVelocityImpulse);
        w.vec3(joint.linearSpringImpulse);
        w.vec3(joint.angularSpringImpulse);
        Softness linear = joint.motorPrepared ? joint.preparedMotorLinearSoftness : new Softness();
        Softness angular = joint.motorPrepared ? joint.preparedMotorAngularSoftness : new Softness();
        w.f32(linear.biasRate);
        w.f32(linear.massScale);
        w.f32(linear.impulseScale);
        w.f32(angular.biasRate);
        w.f32(angular.massScale);
        w.f32(angular.impulseScale);
        w.i32(joint.motorPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.motorPrepared ? joint.preparedIndexB : 0);
        if (joint.motorPrepared) {
            w.transform(joint.preparedMotorFrameA);
            w.transform(joint.preparedMotorFrameB);
        } else {
            w.zeros(56);
        }
        w.vec3(joint.motorPrepared ? joint.preparedDeltaCenter : new b3Vec3());
        w.matrix3(joint.motorPrepared ? joint.preparedMotorAngularMass : new b3Matrix3());
        w.zeros(20);
    }

    private static void writeParallelJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.parallelPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.parallelPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.parallelPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.parallelPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.parallelPrepared ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.parallelPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.f32(joint.parallelHertz);
        w.f32(joint.parallelDampingRatio);
        w.f32(joint.parallelMaxTorque);
        w.f32(joint.perpImpulse.x);
        w.f32(joint.perpImpulse.y);
        if (joint.parallelPrepared) {
            w.vec3(joint.perpAxisX);
            w.vec3(joint.perpAxisY);
            w.quat(joint.parallelQuatA);
            w.quat(joint.parallelQuatB);
        } else {
            w.zeros(56);
        }
        w.i32(joint.parallelPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.parallelPrepared ? joint.preparedIndexB : 0);
        Softness softness = joint.parallelPrepared ? joint.preparedParallelSoftness : new Softness();
        w.f32(softness.biasRate);
        w.f32(softness.massScale);
        w.f32(softness.impulseScale);
        w.zeros(164);
    }

    private static void writeWeldJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.weldPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.weldPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.weldPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.weldPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.weldPrepared ? joint.preparedConstraintSoftness : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.weldPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.f32(joint.weldLinearHertz);
        w.f32(joint.weldLinearDamping);
        w.f32(joint.weldAngularHertz);
        w.f32(joint.weldAngularDamping);
        Softness linear = joint.weldPrepared ? joint.preparedWeldLinearSoftness : new Softness();
        Softness angular = joint.weldPrepared ? joint.preparedWeldAngularSoftness : new Softness();
        w.f32(linear.biasRate);
        w.f32(linear.massScale);
        w.f32(linear.impulseScale);
        w.f32(angular.biasRate);
        w.f32(angular.massScale);
        w.f32(angular.impulseScale);
        w.vec3(joint.weldLinearImpulse);
        w.vec3(joint.weldAngularImpulse);
        w.i32(joint.weldPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.weldPrepared ? joint.preparedIndexB : 0);
        if (joint.weldPrepared) {
            w.transform(joint.preparedWeldFrameA);
            w.transform(joint.preparedWeldFrameB);
        } else {
            w.zeros(56);
        }
        w.vec3(joint.weldPrepared ? joint.preparedDeltaCenter : new b3Vec3());
        w.matrix3(joint.weldPrepared ? joint.preparedWeldAngularMass : new b3Matrix3());
        w.zeros(84);
    }

    private static void writeSphericalJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.sphericalPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.sphericalPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.sphericalPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.sphericalPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.sphericalPrepared ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.sphericalPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.vec3(joint.sphericalLinearImpulse);
        w.vec3(joint.sphericalSpringImpulse);
        w.vec3(joint.sphericalMotorImpulse);
        w.f32(joint.sphericalLowerTwistImpulse);
        w.f32(joint.sphericalUpperTwistImpulse);
        w.f32(joint.sphericalSwingImpulse);
        w.f32(joint.sphericalHertz);
        w.f32(joint.sphericalDamping);
        w.f32(joint.sphericalMaxMotorTorque);
        w.vec3(joint.sphericalMotorVelocity);
        w.f32(joint.sphericalLowerTwist);
        w.f32(joint.sphericalUpperTwist);
        w.f32(joint.sphericalConeAngle);
        w.quat(joint.sphericalTarget);
        w.i32(joint.sphericalPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.sphericalPrepared ? joint.preparedIndexB : 0);
        if (joint.sphericalPrepared) {
            w.transform(joint.preparedSphericalFrameA);
            w.transform(joint.preparedSphericalFrameB);
            w.vec3(joint.preparedDeltaCenter);
            w.vec3(joint.preparedSphericalSwingAxis);
            w.vec3(joint.preparedSphericalTwistJacobian);
            w.matrix3(joint.preparedSphericalRotationMass);
            w.f32(joint.preparedSphericalSwingMass);
            w.f32(joint.preparedSphericalTwistMass);
            Softness spring = joint.preparedSphericalSpringSoftness;
            w.f32(spring.biasRate);
            w.f32(spring.massScale);
            w.f32(spring.impulseScale);
        } else {
            w.zeros(148);
        }
        w.u8(joint.sphericalEnableSpring ? 1 : 0);
        w.u8(joint.sphericalEnableMotor ? 1 : 0);
        w.u8(joint.sphericalEnableCone ? 1 : 0);
        w.u8(joint.sphericalEnableTwist ? 1 : 0);
    }

    private static void writeJointCommon(B3SnapshotWriter w, JointSlot joint, boolean prepared) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(prepared ? joint.preparedInvMassA : 0);
        w.f32(prepared ? joint.preparedInvMassB : 0);
        w.matrix3(prepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(prepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = prepared ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(prepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
    }

    private static void writeRevoluteJointSim(B3SnapshotWriter w, JointSlot joint) {
        writeJointCommon(w, joint, joint.revolutePrepared);
        w.vec3(joint.revoluteLinearImpulse);
        w.f32(joint.revolutePerpImpulse.x);
        w.f32(joint.revolutePerpImpulse.y);
        w.f32(joint.revoluteSpringImpulse);
        w.f32(joint.revoluteMotorImpulse);
        w.f32(joint.revoluteLowerImpulse);
        w.f32(joint.revoluteUpperImpulse);
        w.f32(joint.revoluteHertz);
        w.f32(joint.revoluteDamping);
        if (w.revised) {
            w.f32(joint.revoluteMaxSpringTorque);
        }
        w.f32(joint.revoluteMaxMotorTorque);
        w.f32(joint.revoluteMotorSpeed);
        w.f32(joint.revoluteTarget);
        w.f32(joint.revoluteLowerAngle);
        w.f32(joint.revoluteUpperAngle);
        w.i32(joint.revolutePrepared ? joint.preparedIndexA : 0);
        w.i32(joint.revolutePrepared ? joint.preparedIndexB : 0);
        if (joint.revolutePrepared) {
            w.transform(joint.revoluteFrameA);
            w.transform(joint.revoluteFrameB);
            w.vec3(joint.revoluteAxis);
            w.vec3(joint.revolutePerpX);
            w.vec3(joint.revolutePerpY);
            w.vec3(joint.preparedDeltaCenter);
        } else {
            w.zeros(104);
        }
        w.f32(joint.revolutePrepared ? joint.preparedRevoluteDeltaAngle : 0);
        w.f32(joint.revolutePrepared ? joint.preparedRevoluteAxialMass : 0);
        Softness spring = joint.revolutePrepared ? joint.preparedRevoluteSpringSoftness : new Softness();
        w.f32(spring.biasRate);
        w.f32(spring.massScale);
        w.f32(spring.impulseScale);
        w.u8(joint.revoluteEnableSpring ? 1 : 0);
        w.u8(joint.revoluteEnableMotor ? 1 : 0);
        w.u8(joint.revoluteEnableLimit ? 1 : 0);
        w.zeros(61);
    }

    private static void writePrismaticJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.prismaticPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.prismaticPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.prismaticPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.prismaticPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.prismaticPrepared ? joint.preparedConstraintSoftness
                : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.prismaticPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.f32(joint.prismaticPerpImpulse.x);
        w.f32(joint.prismaticPerpImpulse.y);
        w.vec3(joint.prismaticAngularImpulse);
        w.f32(joint.prismaticSpringImpulse);
        w.f32(joint.prismaticMotorImpulse);
        w.f32(joint.prismaticLowerImpulse);
        w.f32(joint.prismaticUpperImpulse);
        w.f32(joint.prismaticHertz);
        w.f32(joint.prismaticDamping);
        w.f32(joint.prismaticMaxMotorForce);
        w.f32(joint.prismaticMotorSpeed);
        w.f32(joint.prismaticTarget);
        w.f32(joint.prismaticLower);
        w.f32(joint.prismaticUpper);
        w.i32(joint.prismaticPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.prismaticPrepared ? joint.preparedIndexB : 0);
        if (joint.prismaticPrepared) {
            w.transform(joint.preparedPrismaticFrameA);
            w.transform(joint.preparedPrismaticFrameB);
            w.vec3(joint.preparedPrismaticJointAxis);
            w.vec3(joint.preparedPrismaticPerpAxisY);
            w.vec3(joint.preparedPrismaticPerpAxisZ);
            w.vec3(joint.preparedDeltaCenter);
        } else {
            w.zeros(104);
        }
        w.f32(joint.prismaticPrepared ? joint.preparedPrismaticDeltaAngle : 0);
        w.matrix3(joint.prismaticPrepared ? joint.preparedPrismaticRotationMass : new b3Matrix3());
        Softness spring = joint.prismaticPrepared ? joint.preparedPrismaticSpringSoftness : new Softness();
        w.f32(spring.biasRate);
        w.f32(spring.massScale);
        w.f32(spring.impulseScale);
        w.u8(joint.prismaticEnableSpring ? 1 : 0);
        w.u8(joint.prismaticEnableLimit ? 1 : 0);
        w.u8(joint.prismaticEnableMotor ? 1 : 0);
        w.zeros(29);
    }

    private static void writeWheelJointSim(B3SnapshotWriter w, JointSlot joint) {
        w.i32(joint.index);
        w.i32(joint.bodyA);
        w.i32(joint.bodyB);
        w.i32(joint.type);
        w.transform(joint.localFrameA);
        w.transform(joint.localFrameB);
        w.f32(joint.wheelPrepared ? joint.preparedInvMassA : 0);
        w.f32(joint.wheelPrepared ? joint.preparedInvMassB : 0);
        w.matrix3(joint.wheelPrepared ? joint.preparedInvIA : new b3Matrix3());
        w.matrix3(joint.wheelPrepared ? joint.preparedInvIB : new b3Matrix3());
        w.f32(joint.constraintHertz);
        w.f32(joint.constraintDampingRatio);
        Softness constraint = joint.wheelPrepared ? joint.preparedConstraintSoftness : new Softness(0, 1, 0);
        w.f32(constraint.biasRate);
        w.f32(constraint.massScale);
        w.f32(constraint.impulseScale);
        w.f32(joint.forceThreshold);
        w.f32(joint.torqueThreshold);
        w.u8(joint.wheelPrepared && joint.preparedFixedRotation ? 1 : 0);
        w.zeros(3);
        w.f32(joint.wheelLinearImpulse.x);
        w.f32(joint.wheelLinearImpulse.y);
        w.f32(joint.wheelAngularImpulse.x);
        w.f32(joint.wheelAngularImpulse.y);
        w.f32(joint.wheelSpinImpulse);
        w.f32(joint.wheelMaxSpinTorque);
        w.f32(joint.wheelSpinSpeed);
        w.f32(joint.wheelSuspensionSpringImpulse);
        w.f32(joint.wheelLowerSuspensionImpulse);
        w.f32(joint.wheelUpperSuspensionImpulse);
        w.f32(joint.wheelLowerSuspensionLimit);
        w.f32(joint.wheelUpperSuspensionLimit);
        w.f32(joint.wheelSuspensionHertz);
        w.f32(joint.wheelSuspensionDamping);
        w.f32(joint.wheelSteeringSpringImpulse);
        w.f32(joint.wheelLowerSteeringImpulse);
        w.f32(joint.wheelUpperSteeringImpulse);
        w.f32(joint.wheelLowerSteeringLimit);
        w.f32(joint.wheelUpperSteeringLimit);
        w.f32(joint.wheelTargetSteeringAngle);
        w.f32(joint.wheelMaxSteeringTorque);
        w.f32(joint.wheelSteeringHertz);
        w.f32(joint.wheelSteeringDamping);
        w.i32(joint.wheelPrepared ? joint.preparedIndexA : 0);
        w.i32(joint.wheelPrepared ? joint.preparedIndexB : 0);
        if (joint.wheelPrepared) {
            w.transform(joint.preparedWheelFrameA);
            w.transform(joint.preparedWheelFrameB);
            w.vec3(joint.preparedDeltaCenter);
        } else {
            w.zeros(68);
        }
        w.f32(joint.wheelPrepared ? joint.preparedWheelSpinMass : 0);
        w.f32(joint.wheelPrepared ? joint.preparedWheelSuspensionMass : 0);
        w.f32(joint.wheelPrepared ? joint.preparedWheelSteeringMass : 0);
        Softness suspension = joint.wheelPrepared ? joint.preparedWheelSuspensionSoftness : new Softness();
        Softness steering = joint.wheelPrepared ? joint.preparedWheelSteeringSoftness : new Softness();
        w.f32(suspension.biasRate);
        w.f32(suspension.massScale);
        w.f32(suspension.impulseScale);
        w.f32(steering.biasRate);
        w.f32(steering.massScale);
        w.f32(steering.impulseScale);
        w.u8(joint.wheelEnableSpinMotor ? 1 : 0);
        w.u8(joint.wheelEnableSuspensionSpring ? 1 : 0);
        w.u8(joint.wheelEnableSuspensionLimit ? 1 : 0);
        w.u8(joint.wheelEnableSteering ? 1 : 0);
        w.u8(joint.wheelEnableSteeringLimit ? 1 : 0);
        w.u8(joint.wheelEnableSteeringMotor ? 1 : 0);
        w.zeros(50);
    }

    private static int contactFlags(BodySlot bodyA, BodySlot bodyB, ShapeSlot shapeA, ShapeSlot shapeB,
            ContactSlot contact) {
        int flags = snapshotMeshContact(shapeA, shapeB, contact) ? 0x00400000 : 0;
        if (contact.touching) {
            flags |= 1 | 0x00010000;
        }
        if (contact.enableContactEvents) {
            flags |= 4;
        }
        if (bodyA.type == b3_staticBody || bodyB.type == b3_staticBody) {
            flags |= 8;
        }
        if (bodyA.contactRecycling && bodyB.contactRecycling && shapeA.enableSpeculativeContact
                && shapeB.enableSpeculativeContact) {
            flags |= 0x10;
        }
        if (contact.enableHitEvents) {
            flags |= 0x00100000;
        }
        if (shapeA.enablePreSolveEvents || shapeB.enablePreSolveEvents) {
            flags |= 0x00200000;
        }
        if (contact.recycleHint) {
            flags |= 0x04000000;
        }
        if (contact.relativeTransformValid) {
            flags |= 0x00800000;
        }
        if (shapeA.enableSpeculativeContact && shapeB.enableSpeculativeContact) {
            flags |= 0x01000000;
        }
        return flags;
    }

    private static void writeSolverContactIndices(B3SnapshotWriter w, WorldSlot world, SolverSetSlot set) {
        int count = 0;
        for (int id : set.contacts) {
            if (set.setIndex != B3_AWAKE_SET || !world.contacts.get(id).touching) {
                count++;
            }
        }
        w.i32(count);
        for (int id : set.contacts) {
            if (set.setIndex != B3_AWAKE_SET || !world.contacts.get(id).touching) {
                w.i32(id);
            }
        }
    }

    private static SnapshotGraph buildSnapshotGraph(WorldSlot world) {
        SnapshotGraph graph = new SnapshotGraph(world.bodies.size(), world.joints.size(),
                world.contacts.size());
        java.util.ArrayList<SnapshotConstraintRef> constraints = new java.util.ArrayList<>();
        for (JointSlot joint : world.joints) {
            if (joint == null) {
                continue;
            }
            graph.jointLocalIndices[joint.index] = joint.localIndex;
            if (joint.alive && joint.setIndex == B3_AWAKE_SET) {
                constraints.add(new SnapshotConstraintRef(true, joint.index, joint.graphOrder));
            } else {
                joint.graphColor = B3_NULL_INDEX;
            }
        }
        for (ContactSlot contact : world.contacts) {
            if (contact == null) {
                continue;
            }
            graph.contactLocalIndices[contact.index] = contact.localIndex;
            if (contact.alive && contact.touching && contact.setIndex == B3_AWAKE_SET) {
                constraints.add(new SnapshotConstraintRef(false, contact.index, contact.graphOrder));
            } else {
                contact.graphColor = B3_NULL_INDEX;
            }
        }
        constraints.sort((B3WorldPort.SnapshotConstraintRef a, B3WorldPort.SnapshotConstraintRef b) -> {
            int order = Long.compare(a.order, b.order);
            if (order != 0) {
                return order;
            }
            if (a.joint != b.joint) {
                return a.joint ? -1 : 1;
            }
            return Integer.compare(a.index, b.index);
        });
        for (SnapshotConstraintRef ref : constraints) {
            int color = snapshotConstraintColor(world, ref);
            if (color != B3_NULL_INDEX) {
                addSnapshotConstraint(world, graph, ref, color);
            }
        }
        for (SnapshotConstraintRef ref : constraints) {
            if (snapshotConstraintColor(world, ref) != B3_NULL_INDEX) {
                continue;
            }
            BodySlot bodyA;
            BodySlot bodyB;
            if (ref.joint) {
                JointSlot joint = world.joints.get(ref.index);
                bodyA = world.bodies.get(joint.bodyA);
                bodyB = world.bodies.get(joint.bodyB);
            } else {
                ContactSlot contact = world.contacts.get(ref.index);
                bodyA = world.bodies.get(world.shapes.get(contact.shapeA).bodyIndex);
                bodyB = world.bodies.get(world.shapes.get(contact.shapeB).bodyIndex);
            }
            int color = assignSnapshotColor(graph, bodyA, bodyB);
            addSnapshotConstraint(world, graph, ref, color);
        }
        return graph;
    }

    private static int snapshotConstraintColor(WorldSlot world, SnapshotConstraintRef ref) {
        if (ref.joint) {
            JointSlot joint = world.joints.get(ref.index);
            return joint.snapshotColorOverride != B3_NULL_INDEX ? joint.snapshotColorOverride
                    : joint.graphColor;
        }
        ContactSlot contact = world.contacts.get(ref.index);
        return contact.snapshotColorOverride != B3_NULL_INDEX ? contact.snapshotColorOverride
                : contact.graphColor;
    }

    private static void addSnapshotConstraint(WorldSlot world, SnapshotGraph graph, SnapshotConstraintRef ref,
            int color) {
        if (ref.joint) {
            JointSlot joint = world.joints.get(ref.index);
            BodySlot bodyA = world.bodies.get(joint.bodyA);
            BodySlot bodyB = world.bodies.get(joint.bodyB);
            if (color < B3_GRAPH_COLOR_COUNT - 1) {
                if (bodyA.type == b3_dynamicBody) {
                    graph.setBody(color, bodyA.index);
                }
                if (bodyB.type == b3_dynamicBody) {
                    graph.setBody(color, bodyB.index);
                }
            }
            joint.graphColor = color;
            graph.jointColors[joint.index] = color;
            graph.jointLocalIndices[joint.index] = graph.jointsByColor[color].size();
            graph.jointsByColor[color].add(joint.index);
            return;
        }
        ContactSlot contact = world.contacts.get(ref.index);
        ShapeSlot shapeA = world.shapes.get(contact.shapeA);
        ShapeSlot shapeB = world.shapes.get(contact.shapeB);
        BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
        BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
        if (color < B3_GRAPH_COLOR_COUNT - 1) {
            if (bodyA.type == b3_dynamicBody) {
                graph.setBody(color, bodyA.index);
            }
            if (bodyB.type == b3_dynamicBody) {
                graph.setBody(color, bodyB.index);
            }
        }
        contact.graphColor = color;
        graph.contactColors[contact.index] = color;
        boolean convex = isConvexContact(contact, shapeA, shapeB);
        java.util.ArrayList<Integer> list = color == B3_GRAPH_COLOR_COUNT - 1 || !convex
                ? graph.contactsByColor[color]
                : graph.convexContactsByColor[color];
        graph.contactLocalIndices[contact.index] = list.size();
        list.add(contact.index);
    }

    private static void normalizeConstraintGraphOrder(WorldSlot world, SnapshotGraph graph) {
        long order = 0;
        for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
            for (int jointId : graph.jointsByColor[color]) {
                world.joints.get(jointId).graphOrder = order++;
            }
            for (int contactId : graph.convexContactsByColor[color]) {
                world.contacts.get(contactId).graphOrder = order++;
            }
            for (int contactId : graph.contactsByColor[color]) {
                world.contacts.get(contactId).graphOrder = order++;
            }
        }
        world.nextGraphOrder = order;
    }

    private static int assignSnapshotColor(SnapshotGraph graph, BodySlot bodyA, BodySlot bodyB) {
        boolean dynamicA = bodyA.type == b3_dynamicBody;
        boolean dynamicB = bodyB.type == b3_dynamicBody;
        if (!dynamicA && !dynamicB) {
            return B3_GRAPH_COLOR_COUNT - 1;
        }
        int first = dynamicA && dynamicB ? 0 : B3_GRAPH_COLOR_COUNT - 2;
        int last = dynamicA && dynamicB ? B3_GRAPH_COLOR_COUNT - 4 : 1;
        int step = dynamicA && dynamicB ? 1 : -1;
        for (int color = first; step > 0 ? color < last : color >= last; color += step) {
            if (dynamicA && graph.hasBody(color, bodyA.index)
                    || dynamicB && graph.hasBody(color, bodyB.index)) {
                continue;
            }
            if (dynamicA) {
                graph.setBody(color, bodyA.index);
            }
            if (dynamicB) {
                graph.setBody(color, bodyB.index);
            }
            return color;
        }
        return B3_GRAPH_COLOR_COUNT - 1;
    }

    private static SnapshotGraph existingConstraintGraph(WorldSlot world) {
        SnapshotGraph graph = new SnapshotGraph(world.bodies.size(), world.joints.size(),
                world.contacts.size());
        for (JointSlot joint : world.joints) {
            if (joint != null && joint.alive
                    && joint.setIndex == B3_AWAKE_SET && joint.graphColor != B3_NULL_INDEX) {
                addSnapshotConstraint(world, graph,
                        new SnapshotConstraintRef(true, joint.index, joint.graphOrder), joint.graphColor);
            }
        }
        for (ContactSlot contact : world.contacts) {
            if (contact != null && contact.alive
                    && contact.setIndex == B3_AWAKE_SET && contact.graphColor != B3_NULL_INDEX) {
                addSnapshotConstraint(world, graph,
                        new SnapshotConstraintRef(false, contact.index, contact.graphOrder),
                        contact.graphColor);
            }
        }
        return graph;
    }

    private static void assignNewContactGraphColor(WorldSlot world, ContactSlot contact) {
        SnapshotGraph graph = new SnapshotGraph(world.bodies.size(), world.joints.size(),
                world.contacts.size());
        for (JointSlot joint : world.joints) {
            if (joint == null || !joint.alive || joint.setIndex != B3_AWAKE_SET
                    || joint.graphColor == B3_NULL_INDEX) {
                continue;
            }
            addSnapshotConstraint(world, graph,
                    new SnapshotConstraintRef(true, joint.index, joint.graphOrder), joint.graphColor);
        }
        for (ContactSlot existing : world.contacts) {
            boolean graphTouching = existing != null
                    && (existing.graphTransitionPending ? existing.graphTransitionWasTouching
                            : existing.touching);
            if (existing == null || existing == contact || !existing.alive
                    || existing.setIndex != B3_AWAKE_SET || !graphTouching
                    || existing.graphColor == B3_NULL_INDEX) {
                continue;
            }
            addSnapshotConstraint(world, graph,
                    new SnapshotConstraintRef(false, existing.index, existing.graphOrder),
                    existing.graphColor);
        }
        ShapeSlot shapeA = world.shapes.get(contact.shapeA);
        ShapeSlot shapeB = world.shapes.get(contact.shapeB);
        BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
        BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
        contact.graphColor = assignSnapshotColor(graph, bodyA, bodyB);
    }

    private static void writeConstraintGraph(B3SnapshotWriter w, WorldSlot world, SnapshotGraph graph) {
        for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
            if (color < B3_GRAPH_COLOR_COUNT - 1) {
                int blocks = world.snapshotGraphBlocks[color];
                for (int block = graph.blockCount - 1; block >= 0; block--) {
                    if (graph.bodyBits[color][block] != 0) {
                        blocks = b3MaxInt(blocks, block + 1);
                        break;
                    }
                }
                world.snapshotGraphBlocks[color] = blocks;
                w.u32(blocks);
                for (int block = 0; block < blocks; ++block) {
                    w.u64(block < graph.blockCount ? graph.bodyBits[color][block] : 0);
                }
            }
            java.util.ArrayList<Integer> joints = graph.jointsByColor[color];
            w.i32(joints.size());
            for (int jointId : joints) {
                writeJointSim(w, world, world.joints.get(jointId));
            }
            java.util.ArrayList<Integer> convexContacts = graph.convexContactsByColor[color];
            w.i32(convexContacts.size());
            for (int contactId : convexContacts) {
                w.i32(contactId);
            }
            java.util.ArrayList<Integer> contacts = graph.contactsByColor[color];
            w.i32(contacts.size());
            for (int contactId : contacts) {
                ContactSlot contact = world.contacts.get(contactId);
                w.i32(contactId);
                w.i32(0);
                w.u16(contact.manifolds == null ? 0 : contact.manifolds.length);
                w.zeros(2);
            }
        }
    }

    private static void writeSensors(B3SnapshotWriter w, WorldSlot world) {
        w.i32(world.sensors.size());
        for (ShapeSlot sensor : world.sensors) {
            w.i32(sensor.index);
            writeVisitors(w, sensor.continuousSensorHits);
            writeVisitors(w, sensor.sensorPreviousOverlaps);
            writeVisitors(w, sensor.sensorOverlaps);
        }
    }

    private static void writeVisitors(B3SnapshotWriter w, java.util.TreeMap<Integer, Integer> visitors) {
        w.i32(visitors.size());
        for (java.util.Map.Entry<Integer, Integer> entry : visitors.entrySet()) {
            w.i32(entry.getKey());
            w.u16(entry.getValue());
            w.zeros(2);
        }
    }

    private static void writeRawGeometryUnion(B3SnapshotWriter w, ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            w.vec3(shape.sphere.center);
            w.f32(shape.sphere.radius);
            w.zeros(16);
        } else if (shape.type == b3_capsuleShape) {
            w.vec3(shape.capsule.center1);
            w.vec3(shape.capsule.center2);
            w.f32(shape.capsule.radius);
            w.zeros(4);
        } else {
            w.zeros(32);
        }
    }

    private static void writeInlineGeometryExact(B3SnapshotWriter w, ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            w.vec3(shape.sphere.center);
            w.f32(shape.sphere.radius);
        } else {
            w.vec3(shape.capsule.center1);
            w.vec3(shape.capsule.center2);
            w.f32(shape.capsule.radius);
        }
    }

    private static b3Vec3 snapshotCentroid(ShapeSlot shape) {
        return shape.localCentroid.copy();
    }

    private static b3Vec3 computeInitialShapeCentroid(ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            return shape.sphere.center.copy();
        }
        if (shape.type == b3_capsuleShape) {
            return b3Lerp(shape.capsule.center1, shape.capsule.center2, .5f);
        }
        if (shape.type == b3_hullShape) {
            return shape.hull.center.copy();
        }
        b3AABB aabb = shape.type == b3_meshShape
                ? b3ComputeMeshAABB(shape.mesh.data, b3Transform_identity, shape.mesh.scale)
                : shape.type == b3_heightShape
                        ? b3ComputeHeightFieldAABB(shape.heightField, b3Transform_identity)
                        : b3ComputeCompoundAABB(shape.compound, b3Transform_identity);
        return b3AABB_Center(aabb);
    }

    private static void writeSnapshotGeometry(B3SnapshotWriter w, ShapeSlot shape, int geometryId) {
        if (shape.type == b3_sphereShape || shape.type == b3_capsuleShape) {
            writeInlineGeometryExact(w, shape);
        } else {
            w.u32(geometryId);
            if (shape.type == b3_meshShape) {
                w.vec3(shape.mesh.scale);
            }
        }
    }

    private static boolean ownsSnapshotMaterials(ShapeSlot shape) {
        return shape.type == b3_compoundShape || shape.materials.length > 1;
    }

    private static void writeSnapshotInlineMaterial(B3SnapshotWriter w, ShapeSlot shape) {
        w.i32(shape.materials.length);
        writeSurfaceMaterial(w, ownsSnapshotMaterials(shape) ? shape.snapshotInlineMaterial : shape.material);
    }

    private static void writeSnapshotOwnedMaterials(B3SnapshotWriter w, ShapeSlot shape) {
        if (!ownsSnapshotMaterials(shape)) {
            w.i32(0);
            return;
        }
        w.i32(shape.materials.length);
        for (b3SurfaceMaterial material : shape.materials) {
            writeSurfaceMaterial(w, material);
        }
    }

    private static void writeSurfaceMaterial(B3SnapshotWriter w, b3SurfaceMaterial material) {
        w.f32(material.friction);
        w.f32(material.restitution);
        w.f32(material.rollingResistance);
        w.vec3(material.tangentVelocity);
        w.u64(material.userMaterialId);
        w.u32(material.customColor);
        w.u32(material.padding);
    }

    private static void writeAabb(B3SnapshotWriter w, b3AABB aabb) {
        w.vec3(aabb.lowerBound);
        w.vec3(aabb.upperBound);
    }

    private static int snapshotFlags(B3SnapshotWriter writer, BodySlot body, int transientFlags) {
        int flags = bodyFlags(body) | transientFlags;
        if (!writer.revised) {
            return flags;
        }
        // Snapshot 12 collapses the low six motion locks into a single rotation bit.
        return (flags >>> 5 & ~1) | ((flags & 56) == 56 ? 1 : 0);
    }

    private static int bodyFlags(BodySlot body) {
        int flags = (body.motionLocks.linearX ? 1 : 0) | (body.motionLocks.linearY ? 2 : 0)
                | (body.motionLocks.linearZ ? 4 : 0) | (body.motionLocks.angularX ? 8 : 0)
                | (body.motionLocks.angularY ? 16 : 0) | (body.motionLocks.angularZ ? 32 : 0);
        if (body.bullet) {
            flags |= 0x80;
        }
        if (body.allowFastRotation) {
            flags |= 0x400;
        }
        if (body.type == b3_dynamicBody) {
            flags |= 0x1000;
        }
        if (body.enableSleep) {
            flags |= 0x2000;
        }
        if (body.contactRecycling) {
            flags |= 0x4000;
        }
        if (body.dirtyMass) {
            flags |= 0x8000;
        }
        if (WORLDS.get(body.worldIndex).currentCrossSeeds != null && body.enableGyroscopicTorque) {
            flags |= 0x10000;
        }
        return flags;
    }

    private static int shapeFlags(ShapeSlot shape) {
        int flags = 0;
        if (shape.enableSensorEvents) {
            flags |= 0x01;
        }
        if (shape.enableContactEvents) {
            flags |= 0x02;
        }
        if (shape.enableCustomFiltering) {
            flags |= 0x04;
        }
        if (shape.enableHitEvents) {
            flags |= 0x08;
        }
        if (shape.enablePreSolveEvents) {
            flags |= 0x10;
        }
        if (shape.enlargedAabb) {
            flags |= 0x20;
        }
        if (shape.enableSpeculativeContact) {
            flags |= 0x40;
        }
        return flags;
    }

    private static void writeCapacity(B3SnapshotWriter w, b3Capacity c) {
        w.i32(c.staticShapeCount);
        w.i32(c.dynamicShapeCount);
        w.i32(c.staticBodyCount);
        w.i32(c.dynamicBodyCount);
        w.i32(c.contactCount);
    }

    private static void writeNames(B3SnapshotWriter w, WorldSlot world) {
        w.i32(world.names.size());
        for (NameEntry entry : world.names) {
            w.u32(entry.id);
            w.i32(entry.bytes.length);
            w.bytes(entry.bytes);
        }
    }

    private static void writeIdPool(B3SnapshotWriter w, b3IdPool pool) {
        w.i32(pool.nextIndex);
        w.i32(pool.freeCount);
        for (int i = 0; i < pool.freeCount; ++i) {
            w.i32(pool.freeArray[i]);
        }
    }

    private static void writeSnapshotBitSet(B3SnapshotWriter w, b3BitSet bits) {
        w.u32(bits.blockCount);
        for (int i = 0; i < bits.blockCount; ++i) {
            w.u64(bits.bits[i]);
        }
    }

    private static void writeSnapshotHashSet(B3SnapshotWriter w, b3HashSet set) {
        w.u32(set.capacity);
        w.u32(set.count);
        for (b3SetItem item : set.items) {
            w.u64(item.key);
            w.u32(item.hash);
            w.u32(0);
        }
    }

    private static SolverSetSlot requireSolverSet(WorldSlot world, int setIndex) {
        if (setIndex < 0 || setIndex >= world.solverSets.size() || !world.solverSets.get(setIndex).active) {
            throw new IllegalArgumentException("invalid solver set");
        }
        return world.solverSets.get(setIndex);
    }

    static synchronized boolean isContactTouchingForTest(b3ContactId id) {
        return requireContact(id).touching;
    }

    static synchronized boolean isContactValid(b3ContactId id) {
        return getContactUnsafe(id) != null;
    }

    static synchronized b3ContactData getContactData(b3ContactId id) {
        ContactSlot c = requireContact(id);
        WorldSlot w = WORLDS.get(c.worldIndex);
        ShapeSlot a = w.shapes.get(c.shapeA);
        ShapeSlot b = w.shapes.get(c.shapeB);
        b3ContactData d = new b3ContactData();
        d.contactId = new b3ContactId(c.index + 1, w.index, c.generation);
        d.shapeIdA = new b3ShapeId(a.index + 1, w.index, a.generation);
        d.shapeIdB = new b3ShapeId(b.index + 1, w.index, b.generation);
        d.manifolds = c.manifolds;
        d.manifoldCount = c.manifolds == null ? 0 : c.manifolds.length;
        return d;
    }

    static synchronized b3ContactEvents getContactEvents(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3ContactEvents e = new b3ContactEvents();
        e.beginEvents = w.contactBeginEvents.toArray(new b3ContactBeginTouchEvent[0]);
        e.endEvents = w.contactEndEvents.toArray(new b3ContactEndTouchEvent[0]);
        e.hitEvents = w.contactHitEvents.toArray(new b3ContactHitEvent[0]);
        e.beginCount = e.beginEvents.length;
        e.endCount = e.endEvents.length;
        e.hitCount = e.hitEvents.length;
        return e;
    }

    static synchronized b3SensorEvents getSensorEvents(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3SensorEvents e = new b3SensorEvents();
        e.beginEvents = w.sensorBeginEvents.toArray(new b3SensorBeginTouchEvent[0]);
        e.endEvents = w.sensorEndEvents.toArray(new b3SensorEndTouchEvent[0]);
        e.beginCount = e.beginEvents.length;
        e.endCount = e.endEvents.length;
        return e;
    }

    static synchronized b3BodyEvents getBodyEvents(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3BodyEvents e = new b3BodyEvents();
        e.moveEvents = w.bodyMoveEvents.toArray(new b3BodyMoveEvent[0]);
        e.moveCount = e.moveEvents.length;
        return e;
    }

    static synchronized b3JointEvents getJointEvents(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3JointEvents e = new b3JointEvents();
        e.jointEvents = w.jointEvents.toArray(new b3JointEvent[0]);
        e.count = e.jointEvents.length;
        return e;
    }

    static synchronized b3Counters getCounters(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3Counters c = new b3Counters();
        c.bodyCount = b3GetIdCount(w.bodyIdPool);
        c.shapeCount = b3GetIdCount(w.shapeIdPool);
        c.contactCount = b3GetIdCount(w.contactIdPool);
        c.jointCount = b3GetIdCount(w.jointIdPool);
        c.islandCount = b3GetIdCount(w.islandIdPool);
        c.staticTreeHeight = b3DynamicTree_GetHeight(w.broadPhase.trees[b3_staticBody]);
        c.treeHeight = b3MaxInt(b3DynamicTree_GetHeight(w.broadPhase.trees[b3_dynamicBody]),
                b3DynamicTree_GetHeight(w.broadPhase.trees[b3_kinematicBody]));
        c.byteCount = b3GetByteCount();
        c.taskCount = w.taskCount;
        c.enqueueCount = w.enqueueCount;
        c.recycledContactCount = w.recycledContactCount;
        if (w.revised) {
            c.manifoldCounts = w.manifoldCounts.clone();
            c.satCallCount = w.satCalls;
            c.satCacheHitCount = w.satHits;
        }
        c.distanceIterations = w.distanceIterations;
        c.pushBackIterations = w.pushBackIterations;
        c.rootIterations = w.rootIterations;

        // The persistent graph color is already assigned when a constraint becomes active and
        // refreshed by every solver step. Rebuilding the complete SnapshotGraph here made this
        // supposedly cheap diagnostic query allocate and sort every constraint once more.
        for (JointSlot joint : w.joints) {
            if (joint != null && joint.alive && joint.setIndex == B3_AWAKE_SET
                    && joint.graphColor >= 0 && joint.graphColor < B3_GRAPH_COLOR_COUNT) {
                c.colorCounts[joint.graphColor]++;
            }
        }
        for (ContactSlot contact : w.contacts) {
            if (contact == null || !contact.alive) {
                continue;
            }
            if (w.revised && contact.setIndex != B3_AWAKE_SET) {
                continue;
            }
            if (contact.touching) {
                if (contact.graphColor >= 0 && contact.graphColor < B3_GRAPH_COLOR_COUNT) {
                    c.colorCounts[contact.graphColor]++;
                }
                c.awakeContactCount++;
            } else if (contact.setIndex == B3_AWAKE_SET) {
                c.awakeContactCount++;
            }
        }
        return c;
    }

    static synchronized b3Profile getProfile(b3WorldId id) {
        return requireWorld(id).profile.copy();
    }

    static synchronized b3Capacity getMaxCapacity(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        updateMaxCapacity(w);
        return w.maxCapacity.copy();
    }

    static synchronized void stepWorld(b3WorldId id, float timeStep, int subStepCount) {
        WorldSlot w = requireWorld(id);
        checkStepIdle(w);
        if (w.enableStagedStep) {
            runStagedStep(w, id, timeStep, subStepCount);
            return;
        }
        long stepTicks = b3GetTicks();
        b3Profile profile = new b3Profile();
        startStep(w, id, timeStep, subStepCount);
        try {
            long ticks = b3GetTicks();
            updateBroadPhasePairs(w);
            profile.pairs = b3GetMilliseconds(ticks);
            ticks = b3GetTicks();
            updateContacts(w);
            profile.collide = b3GetMilliseconds(ticks);
            rebuildSolverSets(w);
            w.splitIslandMilliseconds = 0.0f;
            ticks = b3GetTicks();
            if (timeStep > 0) {
                solveWorld(w, timeStep, b3MaxInt(1, subStepCount));
            } else {
                w.lastInvDt = 0.0f;
            }
            profile.solve = b3GetMilliseconds(ticks);
            collectSolverTimes(w, profile);
            finishCurrentTreeTask(w);
            ticks = b3GetTicks();
            updateSensors(w);
            profile.sensors = b3GetMilliseconds(ticks);
            w.enqueueCount = w.taskCount;
            endStep(w, id, profile, stepTicks);
        } finally {
            finishCurrentTreeTask(w);
        }
    }

    private static void checkStepIdle(WorldSlot world) {
        if (world.stagedStep != null) {
            throw new IllegalStateException("World step in progress");
        }
    }

    private static void startStep(WorldSlot w, b3WorldId id, float timeStep, int subStepCount) {
        if (!b3IsValidFloat(timeStep) || timeStep < 0) {
            throw new IllegalArgumentException("invalid time step");
        }
        finishCurrentTreeTask(w);
        if (w.ownedScheduler != null) {
            w.ownedScheduler.reset();
        }
        w.taskCount = 0;
        w.enqueueCount = 0;
        if (w.recording != null) {
            B3RecordingPort.recordStepForTest(w.recording, id, timeStep, subStepCount);
        }
        w.contactBeginEvents.clear();
        w.contactEndEvents.clear();
        w.contactHitEvents.clear();
        w.sensorBeginEvents.clear();
        w.sensorEndEvents.clear();
        w.bodyMoveEvents.clear();
        w.jointEvents.clear();
        for (JointSlot joint : w.joints) {
            if (joint != null) {
                joint.eventReported = false;
            }
        }
        updateMaxCapacity(w);
    }

    private static void collectSolverTimes(WorldSlot w, b3Profile profile) {
        profile.splitIslands = w.splitIslandMilliseconds;
        profile.prepareConstraints = w.profilePrepareConstraints;
        profile.warmStart = w.profileWarmStart;
        profile.solveImpulses = w.profileSolveImpulses;
        profile.relaxImpulses = w.profileRelaxImpulses;
        profile.restitution = w.profileApplyRestitution;
        profile.applyRestitution = w.profileApplyRestitution;
        profile.storeImpulses = w.profileStoreImpulses;
    }

    private static void endStep(WorldSlot w, b3WorldId id, b3Profile profile, long stepTicks) {
        rebuildSolverSets(w);
        w.endEventArrayIndex = 1 - w.endEventArrayIndex;
        if (w.recording != null) {
            B3RecordingPort.recordStateHashForTest(w.recording, id, getWorldStateHashForTest(id));
            B3RecordingPort.accumulateBounds(w.recording, getWorldBounds(id));
        }
        if (w.snapshotGraphOverridesPending) {
            for (ContactSlot contact : w.contacts) {
                if (contact != null) {
                    contact.snapshotColorOverride = B3_NULL_INDEX;
                    contact.snapshotLocalOverride = B3_NULL_INDEX;
                }
            }
            for (JointSlot joint : w.joints) {
                if (joint != null) {
                    joint.snapshotColorOverride = B3_NULL_INDEX;
                    joint.snapshotLocalOverride = B3_NULL_INDEX;
                }
            }
            w.snapshotGraphOverridesPending = false;
        }
        profile.step = b3GetMilliseconds(stepTicks);
        w.profile = profile;
    }

    private static void runStagedStep(WorldSlot world, b3WorldId id, float dt, int subSteps) {
        b3TaskBatch batch = beginStep(id, dt, subSteps);
        Object treeHandle = null;
        try {
            while (batch.count != 0) {
                int last = batch.count - 1;
                Object[] handles = new Object[last];
                for (int i = 0; i < last; i++) {
                    b3Task task = batch.tasks[i];
                    if (world.enqueueCount >= B3_MAX_TASKS) {
                        task.fcn.invoke(task.context);
                        continue;
                    }
                    world.enqueueCount++;
                    Object handle = world.enqueueTypedTask == null
                            ? world.enqueueTask.invoke(task.fcn, task.context, world.userTaskContext,
                                    B3.b3GetTaskTypeName(task.type))
                            : world.enqueueTypedTask.invoke(task.fcn, task.context, world.userTaskContext,
                                    task.type);
                    if (task.deferred) {
                        treeHandle = handle;
                    } else {
                        handles[i] = handle;
                    }
                }
                b3Task local = batch.tasks[last];
                local.fcn.invoke(local.context);
                for (int i = 0; i < last; ++i) {
                    if (!batch.tasks[i].deferred) {
                        joinTask(world, batch.tasks[i], handles[i]);
                    }
                }
                if (batch.joinCount > 0) {
                    joinTask(world, batch.joinTasks[0], treeHandle);
                    treeHandle = null;
                }
                batch = continueStep(id);
            }
        } finally {
            world.stagedStep = null;
            world.broadPhase.movedSiblings = null;
        }
    }

    private static void joinTask(WorldSlot world, b3Task task, Object handle) {
        if (world.finishTask == null) {
            task.await();
        } else if (handle != null) {
            world.finishTask.invoke(handle, world.userTaskContext);
        }
    }

    static synchronized b3TaskBatch beginStep(b3WorldId id, float dt, int subSteps) {
        WorldSlot world = requireWorld(id);
        checkStepIdle(world);
        startStep(world, id, dt, subSteps);
        world.stagedStep = new StagedStep(world, dt, b3MaxInt(1, subSteps));
        return advanceStep(world);
    }

    static synchronized b3TaskBatch continueStep(b3WorldId id) {
        WorldSlot world = getWorldUnsafe(id);
        if (world == null || world.stagedStep == null || !world.stagedStep.waiting) {
            throw new IllegalStateException("No pending task batch");
        }
        StagedStep step = world.stagedStep;
        for (b3Task task : step.tasks) {
            if (!task.deferred && !task.finished()) {
                throw new IllegalStateException("Incomplete Box3D task");
            }
        }
        if (step.joinTree && !step.tree.finished()) {
            throw new IllegalStateException("Tree rebuild still pending");
        }
        step.waiting = false;
        return advanceStep(world);
    }

    private static b3TaskBatch advanceStep(WorldSlot world) {
        try {
            return world.stagedStep.advance();
        } catch (RuntimeException | Error cause) {
            world.stagedStep = null;
            world.broadPhase.movedSiblings = null;
            throw cause;
        }
    }

    private enum StepPhase {
        PAIRS, SELF, CONTACTS, SOLVE, FINALIZE, BULLETS, SENSORS, END
    }

    private static final class StagedStep {
        private static final b3Task[] EMPTY = new b3Task[0];

        final WorldSlot world;
        final b3WorldId id;
        final float dt;
        final int subSteps;
        final long startTicks = b3GetTicks();
        final b3Profile profile = new b3Profile();
        final java.util.List<b3Task> tasks = new java.util.ArrayList<>();
        long ticks = startTicks;
        StepPhase phase = StepPhase.PAIRS;
        int type;
        int moved = -1;
        boolean waiting;
        boolean joinTree;
        b3Task tree;
        SolverTaskShared solver;
        SolverState[] active;
        java.util.List<SensorUpdateResult> sensors;

        StagedStep(WorldSlot world, float dt, int subSteps) {
            this.world = world;
            this.id = new b3WorldId(world.index + 1, world.generation);
            this.dt = dt;
            this.subSteps = subSteps;
        }

        void add(int taskType, b3TaskCallback callback, Object context) {
            tasks.add(new b3Task(taskType, callback, context, false));
            world.taskCount++;
        }

        private void launchTree(boolean deferred) {
            tree = new b3Task(B3.b3_taskTreeRebuild, B3WorldPort::rebuildBroadPhaseTrees, world, deferred);
            tasks.add(0, tree);
            world.taskCount++;
        }

        private void enterSensors() {
            profile.solve = b3GetMilliseconds(ticks);
            collectSolverTimes(world, profile);
            ticks = b3GetTicks();
            type = B3.b3_taskSensors;
            sensors = beginSensors(world);
            phase = StepPhase.END;
        }

        b3TaskBatch advance() {
            for (b3Task task : tasks) {
                if (!task.deferred) {
                    throwSolverFailure(task.failure());
                }
            }
            if (joinTree) {
                throwSolverFailure(tree.failure());
                joinTree = false;
            }
            tasks.clear();
            while (tasks.isEmpty()) {
                switch (phase) {
                    case PAIRS:
                        type = B3.b3_taskPairs;
                        moved = beginPairs(world);
                        phase = StepPhase.SELF;
                        break;
                    case SELF:
                        if (moved >= 0) {
                            stageSelfPairs(world, moved);
                        }
                        phase = StepPhase.CONTACTS;
                        break;
                    case CONTACTS:
                        if (moved >= 0) {
                            endPairs(world);
                        }
                        profile.pairs = b3GetMilliseconds(ticks);
                        ticks = b3GetTicks();
                        type = B3.b3_taskCollide;
                        boolean skip = dt == 0 || getAwakeBodyCount(id) == 0;
                        beginContacts(world, world.revised && !skip);
                        if (moved >= 0 && (!tasks.isEmpty() || skip)) {
                            launchTree(!skip);
                        }
                        phase = StepPhase.SOLVE;
                        break;
                    case SOLVE:
                        endContacts(world);
                        profile.collide = b3GetMilliseconds(ticks);
                        rebuildSolverSets(world);
                        world.splitIslandMilliseconds = 0;
                        ticks = b3GetTicks();
                        if (dt == 0 || getAwakeBodyCount(id) == 0) {
                            world.lastInvDt = dt == 0 ? 0 : 1.0f / dt;
                            if (dt > 0) {
                                world.stepIndex++;
                            }
                            enterSensors();
                            break;
                        }
                        solveWorld(world, dt, subSteps);
                        if (tree != null) {
                            joinTree = tree.deferred;
                        } else if (moved >= 0) {
                            launchTree(false);
                        }
                        phase = StepPhase.FINALIZE;
                        break;
                    case FINALIZE:
                        throwSolverFailure(solver.failure.get());
                        type = B3.b3_taskFinalize;
                        finalizeBodies(world, world.activeSolverStates, dt);
                        phase = StepPhase.BULLETS;
                        break;
                    case BULLETS:
                        type = B3.b3_taskContinuous;
                        beginBullets(world, world.activeSolverStates, dt);
                        phase = StepPhase.SENSORS;
                        break;
                    case SENSORS:
                        endSolve(world, world.activeSolverStates);
                        enterSensors();
                        break;
                    case END:
                        endSensors(world, sensors);
                        profile.sensors = b3GetMilliseconds(ticks);
                        endStep(world, id, profile, startTicks);
                        world.stagedStep = null;
                        return new b3TaskBatch(EMPTY, EMPTY);
                    default:
                        throw new AssertionError(phase);
                }
            }
            waiting = true;
            return new b3TaskBatch(tasks.toArray(EMPTY), joinTree ? new b3Task[] {tree} : EMPTY);
        }
    }

    private static void updateMaxCapacity(WorldSlot world) {
        b3Capacity c = world.maxCapacity;
        c.staticShapeCount = b3MaxInt(c.staticShapeCount, world.broadPhase.trees[b3_staticBody].proxyCount);
        c.dynamicShapeCount = b3MaxInt(c.dynamicShapeCount,
                world.broadPhase.trees[b3_dynamicBody].proxyCount);
        int staticBodyCount = 0;
        for (BodySlot body : world.bodies) {
            if (body != null && body.alive && body.enabled && body.type == b3_staticBody) {
                staticBodyCount++;
            }
        }
        c.staticBodyCount = b3MaxInt(c.staticBodyCount, staticBodyCount);
        c.dynamicBodyCount = b3MaxInt(c.dynamicBodyCount, b3GetIdCount(world.bodyIdPool) - staticBodyCount);
        c.contactCount = b3MaxInt(c.contactCount, b3GetIdCount(world.contactIdPool));
    }

    static synchronized void dumpMemoryStats(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3Log("id pools");
        b3Log("body ids: " + w.bodies.size());
        b3Log("solver set ids: " + w.solverSets.size());
        b3Log("joint ids: " + w.joints.size());
        b3Log("contact ids: " + w.contacts.size());
        b3Log("island ids: " + w.islands.size());
        b3Log("shape ids: " + w.shapes.size());
        b3Log("world arrays");
        b3Log("bodies: " + w.bodies.size());
        b3Log("solver sets: " + w.solverSets.size());
        b3Log("joints: " + w.joints.size());
        b3Log("contacts: " + w.contacts.size());
        b3Log("islands: " + w.islands.size());
        b3Log("shapes: " + w.shapes.size());
        int hullBytes = 0;
        for (HullEntry entry : w.hullDatabaseByIdentity.values()) {
            hullBytes += entry.hull.byteCount;
        }
        b3Log("hulls");
        b3Log("database: " + w.hullDatabaseByIdentity.size());
        b3Log("hull data: " + hullBytes);
        int treeNodes = 0;
        for (b3DynamicTree tree : w.broadPhase.trees) {
            treeNodes += tree.nodeCapacity;
        }
        b3Log("broad-phase");
        b3Log("tree node capacity: " + treeNodes);
        b3Log("events: " + (w.bodyMoveEvents.size() + w.sensorBeginEvents.size() + w.sensorEndEvents.size()
                + w.contactBeginEvents.size() + w.contactEndEvents.size() + w.contactHitEvents.size()
                + w.jointEvents.size()));
        b3Log("total objects: " + (w.bodies.size() + w.shapes.size() + w.contacts.size() + w.joints.size()
                + w.islands.size() + w.solverSets.size() + w.hullDatabaseByIdentity.size() + treeNodes));
    }

    static synchronized int getHullDatabaseSizeForTest(b3WorldId id) {
        return requireWorld(id).hullDatabaseByIdentity.size();
    }

    static synchronized void dumpShapeBounds(b3WorldId id, int type) {
        if (type < b3_staticBody || type > b3_dynamicBody) {
            throw new IllegalArgumentException("invalid body type");
        }
        WorldSlot w = requireWorld(id);
        StringBuilder text = new StringBuilder();
        b3DynamicTree tree = w.broadPhase.trees[type];
        for (int i = 0; i < tree.nodeCapacity; ++i) {
            b3TreeNode node = tree.nodes[i];
            if (node == null || !node.isAllocated() || !node.isLeaf()) {
                continue;
            }
            b3AABB a = node.aabb;
            text.append(
                    String.format(java.util.Locale.ROOT, "%.9f %.9f %.9f %.9f %.9f %.9f%n", a.lowerBound.x,
                            a.lowerBound.y, a.lowerBound.z, a.upperBound.x, a.upperBound.y, a.upperBound.z));
        }
        writeTextFile("box3d_bounds.txt", text.toString());
    }

    static synchronized void dumpAwake(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        java.util.TreeSet<Integer> include = new java.util.TreeSet<>();
        for (BodySlot body : w.bodies) {
            if (body != null && body.alive && body.setIndex == B3_AWAKE_SET) {
                include.add(body.index);
            }
        }
        for (ContactSlot contact : w.contacts) {
            if (contact != null && contact.alive && contact.touching) {
                ShapeSlot a = w.shapes.get(contact.shapeA);
                ShapeSlot b = w.shapes.get(contact.shapeB);
                BodySlot ba = w.bodies.get(a.bodyIndex);
                BodySlot bb = w.bodies.get(b.bodyIndex);
                if (include.contains(ba.index) && bb.type == b3_staticBody) {
                    include.add(bb.index);
                }
                if (include.contains(bb.index) && ba.type == b3_staticBody) {
                    include.add(ba.index);
                }
            }
        }
        dumpWorld(w, include);
    }

    static synchronized void dumpWorld(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        java.util.TreeSet<Integer> include = new java.util.TreeSet<>();
        for (BodySlot body : w.bodies) {
            if (body != null && body.alive && body.setIndex == B3_AWAKE_SET) {
                include.add(body.index);
            }
        }
        dumpWorld(w, include);
    }

    private static void dumpWorld(WorldSlot w, java.util.Set<Integer> include) {
        StringBuilder out = new StringBuilder();
        out.append(String.format(java.util.Locale.ROOT, "b3Vec3 gravity = {%.9g, %.9g, %.9g};%n", w.gravity.x,
                w.gravity.y, w.gravity.z));
        out.append(
                "b3World_SetGravity(m_worldId, gravity);\nstd::vector<b3BodyId>"
                        + " bodies;\nstd::vector<b3JointId> joints;\n\n");
        for (int index : include) {
            appendBodyDump(out, w, w.bodies.get(index));
        }
        writeTextFile("box3d_dump.inl", out.toString());
    }

    private static void appendBodyDump(StringBuilder out, WorldSlot w, BodySlot b) {
        out.append("{\n  b3BodyDef bd = b3DefaultBodyDef();\n");
        if (b.name != null && !b.name.isEmpty()) {
            out.append("  bd.name = \"").append(b.name.replace("\\", "\\\\").replace("\"", "\\\""))
                    .append("\";\n");
        }
        out.append(String.format(java.util.Locale.ROOT,
                "  bd.type = b3BodyType(%d);%n  bd.position = {%.9g, %.9g, %.9g};%n  bd.rotation ="
                        + " {{%.9g, %.9g, %.9g}, %.9g};%n  bd.linearVelocity = {%.9g, %.9g, %.9g};%n "
                        + " bd.angularVelocity = {%.9g, %.9g, %.9g};%n  bd.linearDamping = %.9g;%n "
                        + " bd.angularDamping = %.9g;%n  bd.enableSleep = bool(%d);%n  bd.isAwake ="
                        + " bool(%d);%n  bd.gravityScale = %.9g;%n  b3BodyId bodyId ="
                        + " b3CreateBody(m_worldId, &bd);%n  bodies.push_back(bodyId);%n%n",
                b.type, b.position.x, b.position.y, b.position.z, b.rotation.v.x, b.rotation.v.y,
                b.rotation.v.z, b.rotation.s, b.awake ? b.linearVelocity.x : 0,
                b.awake ? b.linearVelocity.y : 0, b.awake ? b.linearVelocity.z : 0,
                b.awake ? b.angularVelocity.x : 0, b.awake ? b.angularVelocity.y : 0,
                b.awake ? b.angularVelocity.z : 0, b.linearDamping, b.angularDamping, b.enableSleep ? 1 : 0,
                b.awake ? 1 : 0, b.gravityScale));
        for (int shapeIndex : b.shapeIndices) {
            ShapeSlot s = w.shapes.get(shapeIndex);
            if (s == null || !s.alive) {
                continue;
            }
            out.append("  {\n    b3ShapeDef sd = b3DefaultShapeDef();\n");
            out.append(String.format(java.util.Locale.ROOT,
                    "    sd.density = %.9g;%n    sd.isSensor = bool(%d);%n    sd.filter.categoryBits ="
                            + " 0x%s;%n    sd.filter.maskBits = 0x%s;%n    sd.filter.groupIndex ="
                            + " %d;%n    sd.baseMaterial.friction = %.9g;%n   "
                            + " sd.baseMaterial.restitution = %.9g;%n   "
                            + " sd.baseMaterial.rollingResistance = %.9g;%n",
                    s.density, s.sensor ? 1 : 0, Long.toHexString(s.filter.categoryBits),
                    Long.toHexString(s.filter.maskBits), s.filter.groupIndex, s.material.friction,
                    s.material.restitution, s.material.rollingResistance));
            appendShapeGeometry(out, s);
            out.append("  }\n");
        }
        out.append("}\n");
    }

    private static void appendShapeGeometry(StringBuilder out, ShapeSlot s) {
        if (s.type == b3_sphereShape) {
            out.append(String.format(java.util.Locale.ROOT,
                    "    b3SphereShape shape;%n    shape.center = {%.9g, %.9g, %.9g};%n   "
                            + " shape.radius = %.9g;%n    b3CreateSphereShape(bodyId, &sd, &shape);%n",
                    s.sphere.center.x, s.sphere.center.y, s.sphere.center.z, s.sphere.radius));
        } else if (s.type == b3_capsuleShape) {
            out.append(String.format(java.util.Locale.ROOT,
                    "    b3CapsuleShape shape;%n    shape.center1 = {%.9g, %.9g, %.9g};%n   "
                            + " shape.center2 = {%.9g, %.9g, %.9g};%n    shape.radius = %.9g;%n   "
                            + " b3CreateCapsuleShape(bodyId, &sd, &shape);%n",
                    s.capsule.center1.x, s.capsule.center1.y, s.capsule.center1.z, s.capsule.center2.x,
                    s.capsule.center2.y, s.capsule.center2.z, s.capsule.radius));
        } else if (s.type == b3_hullShape) {
            b3Vec3[] points = b3GetHullPoints(s.hull);
            out.append("    b3Vec3 vs[").append(s.hull.vertexCount).append("];\n");
            for (int i = 0; i < s.hull.vertexCount; ++i) {
                out.append(String.format(java.util.Locale.ROOT, "    vs[%d] = {%.9g, %.9g, %.9g};%n", i,
                        points[i].x, points[i].y, points[i].z));
            }
            out.append("    b3HullData* hullData = b3CreateHull(vs, ").append(s.hull.vertexCount).append(", ")
                    .append(s.hull.vertexCount)
                    .append(");\n    b3CreateHullShape(bodyId, &sd, hullData);\n   "
                            + " b3DestroyHull(hullData);\n");
        } else {
            out.append("    // shape type not emitted by upstream dump\n");
        }
    }

    private static void writeTextFile(String name, String text) {
        try {
            java.nio.file.Files.writeString(java.nio.file.Path.of(name), text,
                    java.nio.charset.StandardCharsets.UTF_8);
        } catch (java.io.IOException | java.nio.file.InvalidPathException | SecurityException ignored) {
        }
    }

    static synchronized void drawWorld(b3WorldId id, b3DebugDraw draw, long maskBits) {
        WorldSlot world = requireWorld(id);
        if (draw == null || !b3IsValidAABB(draw.drawingBounds)) {
            throw new IllegalArgumentException("invalid debug draw");
        }
        boolean[] visible = new boolean[world.bodies.size()];
        b3WorldTransform transform = new b3WorldTransform();
        for (ShapeSlot shape : world.shapes) {
            if (shape == null || !shape.alive || shape.proxyKey == B3_NULL_INDEX
                    || (shape.filter.categoryBits & maskBits) == 0
                    || !b3AABB_Overlaps(shape.fatAabb, draw.drawingBounds)) {
                continue;
            }
            BodySlot body = world.bodies.get(shape.bodyIndex);
            visible[body.index] = true;
            if (draw.drawShapes) {
                if (shape.userShape == null && world.createDebugShape != null) {
                    b3DebugShape debugShape = new b3DebugShape();
                    debugShape.shapeId = new b3ShapeId(shape.index + 1, world.index, shape.generation);
                    debugShape.setShape(shape.type, debugGeometry(shape));
                    shape.userShape = world.createDebugShape.invoke(debugShape, world.userDebugShapeContext);
                }
                if (shape.userShape != null) {
                    setWorldTransform(transform, body.position, body.rotation);
                    draw.DrawShapeFcn.invoke(shape.userShape, transform,
                            debugShapeColor(body, shape), draw.context);
                }
            }
            if (draw.drawBounds) {
                draw.DrawBoundsFcn.invoke(shape.fatAabb.copy(), b3_colorGold, draw.context);
            }
        }
        for (BodySlot body : world.bodies) {
            if (body == null || !body.alive || body.index >= visible.length || !visible[body.index]) {
                continue;
            }
            setWorldTransform(transform, body.position, body.rotation);
            if (draw.drawBodyNames && body.name != null && !body.name.isEmpty()) {
                draw.DrawStringFcn.invoke(b3TransformWorldPoint(transform,
                        new b3Vec3(.05f, .05f, .05f)), body.name, b3_colorOrange, draw.context);
            }
            if (draw.drawMass && body.type == b3_dynamicBody) {
                b3WorldTransform centerTransform = new b3WorldTransform(body.worldCenter, body.rotation);
                draw.DrawTransformFcn.invoke(centerTransform, draw.context);
                draw.DrawStringFcn.invoke(b3TransformWorldPoint(centerTransform,
                        new b3Vec3(.1f, .1f, .1f)),
                        String.format(java.util.Locale.ROOT, "  %.2f", body.mass), b3_colorWhite,
                        draw.context);
            }
            if (draw.drawSleep) {
                drawBodySleep(body, draw);
            }
        }
        if (draw.drawJoints) {
            for (JointSlot joint : world.joints) {
                if (joint != null && joint.alive && (visible[joint.bodyA] || visible[joint.bodyB])) {
                    drawJoint(world, joint, draw);
                }
            }
        }
        if (draw.drawContacts) {
            drawContacts(world, draw, visible);
        }
        if (draw.drawIslands) {
            for (IslandSlot island : world.islands) {
                if (island != null && island.alive) {
                    drawIslandBounds(world, island, draw);
                }
            }
        }
    }

    private static void setWorldTransform(b3WorldTransform target, b3Pos position,
            b3Quat rotation) {
        target.p.set(position);
        target.q.v.set(rotation.v);
        target.q.s = rotation.s;
    }

    private static void drawBodySleep(BodySlot body, b3DebugDraw draw) {
        if (!body.awake) {
            return;
        }
        int[] colors = { b3_colorBlue, b3_colorSkyBlue, b3_colorOrange, b3_colorRed };
        int color = b3_colorBlack;
        if (body.sleepThreshold > 0.0f) {
            int index = b3ClampInt((int) (body.sleepVelocity / body.sleepThreshold), 0, 3);
            color = colors[index];
        }
        draw.DrawPointFcn.invoke(body.worldCenter, 10.0f, color, draw.context);
        draw.DrawStringFcn.invoke(b3OffsetPos(body.worldCenter, new b3Vec3(.1f, .1f, .1f)),
                String.format(java.util.Locale.ROOT, "  %.3f", body.sleepVelocity), color, draw.context);
    }

    private static void drawContacts(WorldSlot world, b3DebugDraw draw, boolean[] visible) {
        float axisScale = 0.3f * b3GetLengthUnitsPerMeter();
        float speculative = 4.0f * B3_LINEAR_SLOP();
        float invTau = 1.0f / speculative;
        float invDt = world.lastInvDt > 0.0f ? world.lastInvDt : 60.0f;
        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive || !contact.touching || contact.manifolds == null) {
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            if ((!bodyA.awake && !bodyB.awake) || (!visible[bodyA.index] && !visible[bodyB.index])) {
                continue;
            }
            int graphColorIndex = debugConstraintColor(bodyA, bodyB);
            for (b3Manifold manifold : contact.manifolds) {
                if (manifold == null || manifold.pointCount == 0) {
                    continue;
                }
                b3Pos center = draw.drawAnchorA ? bodyA.worldCenter : bodyB.worldCenter;
                b3Vec3 frictionAnchor = new b3Vec3();
                float totalWeight = 0.0f;
                for (int i = 0; i < manifold.pointCount; ++i) {
                    b3ManifoldPoint point = manifold.points[i];
                    b3Vec3 anchor = draw.drawAnchorA ? point.anchorA : point.anchorB;
                    b3Pos p = b3OffsetPos(center, anchor);
                    float weight = b3ClampFloat(2.0f - point.separation * invTau, 1.0e-10f, 1.0f);
                    frictionAnchor = b3MulAdd(frictionAnchor, weight, anchor);
                    totalWeight += weight;
                    if (draw.drawContactNormals) {
                        draw.DrawSegmentFcn.invoke(p, b3OffsetPos(p, b3MulSV(axisScale, manifold.normal)),
                                b3_colorLightGray, draw.context);
                        draw.DrawStringFcn.invoke(p, String.format(java.util.Locale.ROOT,
                                "   %.2f", 100.0f * point.separation), b3_colorWhite, draw.context);
                    } else if (draw.drawContactForces) {
                        float force = 0.5f * point.totalNormalImpulse * invDt;
                        draw.DrawSegmentFcn.invoke(p,
                                b3OffsetPos(p, b3MulSV(draw.forceScale * force, manifold.normal)),
                                b3_colorMagenta, draw.context);
                        draw.DrawStringFcn.invoke(p, String.format(java.util.Locale.ROOT, "  %.1f", force),
                                b3_colorWhite, draw.context);
                    } else if (draw.drawContactFeatures) {
                        draw.DrawStringFcn.invoke(p, String.format(java.util.Locale.ROOT,
                                "   0X%X", point.featureId), b3_colorWhite, draw.context);
                    }
                    if (draw.drawGraphColors) {
                        draw.DrawPointFcn.invoke(p, 10, debugGraphColor(graphColorIndex), draw.context);
                    } else if (!point.persisted) {
                        draw.DrawPointFcn.invoke(p, 20, b3_colorLimeGreen, draw.context);
                    } else if (point.separation > speculative) {
                        draw.DrawPointFcn.invoke(p, 10, b3_colorDarkBlue, draw.context);
                    } else if (point.separation > 0.0f) {
                        draw.DrawPointFcn.invoke(p, 10, b3_colorBlue, draw.context);
                    } else {
                        draw.DrawPointFcn.invoke(p, 10, b3_colorLightBlue, draw.context);
                    }
                }
                if (draw.drawContactForces) {
                    frictionAnchor = b3MulSV(1.0f / totalWeight, frictionAnchor);
                    b3Pos p = b3OffsetPos(center, frictionAnchor);
                    b3Vec3 friction = b3MulSV(0.5f * invDt, manifold.frictionImpulse);
                    draw.DrawSegmentFcn.invoke(p, b3OffsetPos(p, b3MulSV(draw.forceScale, friction)),
                            b3_colorYellow, draw.context);
                    draw.DrawPointFcn.invoke(p, 5, b3_colorYellow, draw.context);
                    draw.DrawStringFcn.invoke(
                            b3OffsetPos(p, b3MulSV(0.05f * b3GetLengthUnitsPerMeter(), manifold.normal)),
                            String.format(java.util.Locale.ROOT, "%.2f", b3Length(friction)),
                            b3_colorWhite, draw.context);
                }
            }
        }
    }

    private static int debugConstraintColor(BodySlot a, BodySlot b) {
        return a.type == b3_dynamicBody && b.type == b3_dynamicBody ? 0 : B3_GRAPH_COLOR_COUNT - 2;
    }

    private static int debugGraphColor(int index) {
        int[] colors = { b3_colorRed, b3_colorOrange, b3_colorYellow, b3_colorGreen, b3_colorCyan,
                b3_colorBlue, b3_colorViolet, b3_colorPink, b3_colorChocolate, b3_colorGoldenRod,
                b3_colorCoral, b3_colorRosyBrown, b3_colorAqua, b3_colorPeru, b3_colorLime, b3_colorGold,
                b3_colorPlum, b3_colorSnow, b3_colorTeal, b3_colorKhaki, b3_colorSalmon, b3_colorPeachPuff,
                b3_colorHoneyDew, b3_colorBlack };
        return colors[index];
    }

    private static Object debugGeometry(ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            return shape.sphere;
        }
        if (shape.type == b3_capsuleShape) {
            return shape.capsule;
        }
        if (shape.type == b3_hullShape) {
            return shape.hull;
        }
        if (shape.type == b3_meshShape) {
            return shape.mesh;
        }
        if (shape.type == b3_heightShape) {
            return shape.heightField;
        }
        return shape.compound;
    }

    private static int debugShapeColor(BodySlot body, ShapeSlot shape) {
        if (shape.material.customColor != 0) {
            return shape.material.customColor;
        }
        if (body.type == b3_dynamicBody && body.mass == 0) {
            return b3_colorRed;
        }
        if (!body.enabled) {
            return b3_colorSlateGray;
        }
        if (shape.sensor) {
            return b3_colorWheat;
        }
        if (body.bullet && body.awake) {
            return b3_colorTurquoise;
        }
        if (body.type == b3_staticBody) {
            return b3MakeDebugColor(b3_colorDarkGray, b3_debugMaterialMatte);
        }
        if (body.type == b3_kinematicBody) {
            return b3MakeDebugColor(body.awake ? b3_colorSteelBlue : b3_colorLightSteelBlue,
                    body.awake ? b3_debugMaterialMetallic : b3_debugMaterialMatte);
        }
        return b3MakeDebugColor(body.awake ? b3_colorTan : b3_colorLightSlateGray,
                body.awake ? b3_debugMaterialSoft : b3_debugMaterialDead);
    }

    private static void drawIslandBounds(WorldSlot world, IslandSlot island, b3DebugDraw draw) {
        b3AABB bounds = null;
        for (int bodyId : island.bodies) {
            BodySlot body = world.bodies.get(bodyId);
            for (int shapeId : body.shapeIndices) {
                ShapeSlot shape = world.shapes.get(shapeId);
                if (shape.alive) {
                    bounds = bounds == null ? shape.aabb.copy() : b3AABB_Union(bounds, shape.aabb);
                }
            }
        }
        if (bounds != null) {
            draw.DrawBoundsFcn.invoke(bounds, b3_colorLightSteelBlue, draw.context);
        }
    }

    private static void drawJoint(WorldSlot world, JointSlot joint, b3DebugDraw draw) {
        BodySlot bodyA = world.bodies.get(joint.bodyA);
        BodySlot bodyB = world.bodies.get(joint.bodyB);
        if (!bodyA.enabled || !bodyB.enabled) {
            return;
        }
        b3WorldTransform transformA = new b3WorldTransform(bodyA.position, bodyA.rotation);
        b3WorldTransform transformB = new b3WorldTransform(bodyB.position, bodyB.rotation);
        b3WorldTransform frameA = b3MulWorldTransforms(transformA, joint.localFrameA);
        b3WorldTransform frameB = b3MulWorldTransforms(transformB, joint.localFrameB);
        b3Pos pA = frameA.p;
        b3Pos pB = frameB.p;
        float scale = b3MaxFloat(.0001f, draw.jointScale * joint.drawScale);
        switch (joint.type) {
            case b3_parallelJoint:
                drawParallelJoint(draw, frameA, frameB, scale);
                break;
            case b3_distanceJoint:
                drawDistanceJoint(draw, joint, pA, pB);
                break;
            case b3_filterJoint:
                draw.DrawSegmentFcn.invoke(pA, pB, b3_colorGold, draw.context);
                break;
            case B3.b3_tireJoint:
                B3JointDraw.tire(draw, (B3TireJoint) joint.extension, pA, frameB, world.lastInvH);
                break;
            case B3.b3_motionLockJoint:
                B3JointDraw.motionLock(draw, (B3MotionLockJoint) joint.extension, frameA, frameB, scale);
                break;
            case B3.b3_moverJoint:
                B3JointDraw.mover(draw, (B3MoverJoint) joint.extension, bodyA, bodyB, frameB, world.lastInvH);
                break;
            case B3.b3_pogoJoint:
                B3JointDraw.pogo(draw, (B3PogoJoint) joint.extension, pA, frameB, scale, world.lastInvH);
                break;
            case b3_motorJoint:
                draw.DrawSegmentFcn.invoke(pA, pB, b3_colorPlum, draw.context);
                draw.DrawPointFcn.invoke(pA, 8, b3_colorYellowGreen, draw.context);
                draw.DrawPointFcn.invoke(pB, 8, b3_colorPlum, draw.context);
                break;
            case b3_prismaticJoint:
                drawPrismaticJoint(draw, joint, frameA, frameB, scale);
                break;
            case b3_revoluteJoint:
                drawRevoluteJoint(draw, joint, frameA, frameB, scale);
                break;
            case b3_sphericalJoint:
                drawSphericalJoint(draw, joint, frameA, frameB, scale);
                break;
            case b3_weldJoint:
                draw.DrawBoxFcn.invoke(new b3Vec3(.1f * scale, .05f * scale, .025f * scale), frameA,
                        b3_colorDarkOrange, draw.context);
                draw.DrawBoxFcn.invoke(new b3Vec3(.1f * scale, .05f * scale, .025f * scale), frameB,
                        b3_colorDarkCyan, draw.context);
                break;
            case b3_wheelJoint:
                drawWheelJoint(draw, joint, frameA, frameB, scale);
                break;
            default:
                break;
        }
        if (draw.drawGraphColors) {
            draw.DrawPointFcn.invoke(b3LerpPosition(pA, pB, .5f), 5,
                    debugGraphColor(debugConstraintColor(bodyA, bodyB)), draw.context);
        }
        if (draw.drawJointExtras && joint.type != B3.b3_moverJoint && joint.type != B3.b3_pogoJoint
                && joint.type != B3.b3_tireJoint) {
            b3JointId id = new b3JointId(joint.index + 1, world.index, joint.generation);
            b3Vec3 force = getJointConstraintForce(id);
            b3Vec3 torque = getJointConstraintTorque(id);
            b3Pos p = b3LerpPosition(pA, pB, .5f);
            float scaleForce = world.revised ? draw.forceScale : .001f;
            draw.DrawSegmentFcn.invoke(p, b3OffsetPos(p, b3MulSV(scaleForce, force)),
                    b3_colorAzure, draw.context);
            String text = world.revised
                    ? "f = " + B3JointDraw.magnitude(force) + ", t = " + B3JointDraw.magnitude(torque)
                    : String.format(java.util.Locale.ROOT, "f = %g, t = %g", b3Length(force), b3Length(torque));
            draw.DrawStringFcn.invoke(p, text, b3_colorAzure, draw.context);
        }
    }

    private static void drawParallelJoint(b3DebugDraw draw, b3WorldTransform a, b3WorldTransform b,
            float scale) {
        float length = .1f * scale;
        draw.DrawSegmentFcn.invoke(a.p, b3OffsetPos(a.p, b3MulSV(length, b3RotateVector(a.q, b3Vec3_axisZ))),
                b3_colorGreen, draw.context);
        draw.DrawSegmentFcn.invoke(b.p, b3OffsetPos(b.p, b3MulSV(length, b3RotateVector(b.q, b3Vec3_axisZ))),
                b3_colorBlue, draw.context);
    }

    private static void drawDistanceJoint(b3DebugDraw draw, JointSlot joint, b3Pos pA, b3Pos pB) {
        b3Vec3 axis = b3Normalize(b3Sub(pB, pA));
        if (joint.minLength < joint.maxLength && joint.enableLimit) {
            b3Pos pMin = b3OffsetPos(pA, b3MulSV(joint.minLength, axis));
            b3Pos pMax = b3OffsetPos(pA, b3MulSV(joint.maxLength, axis));
            if (joint.minLength > B3_LINEAR_SLOP()) {
                draw.DrawPointFcn.invoke(pMin, 6, b3_colorLightGreen, draw.context);
            }
            if (joint.maxLength < B3_HUGE()) {
                draw.DrawPointFcn.invoke(pMax, 6, b3_colorRed, draw.context);
            }
            if (joint.minLength > B3_LINEAR_SLOP() && joint.maxLength < B3_HUGE()) {
                draw.DrawSegmentFcn.invoke(pMin, pMax, b3_colorGray, draw.context);
            }
        }
        draw.DrawSegmentFcn.invoke(pA, pB, b3_colorWhite, draw.context);
        draw.DrawPointFcn.invoke(pA, 4, b3_colorWhite, draw.context);
        draw.DrawPointFcn.invoke(pB, 4, b3_colorWhite, draw.context);
        if (joint.hertz > 0 && joint.enableSpring) {
            draw.DrawPointFcn.invoke(b3OffsetPos(pA, b3MulSV(joint.length, axis)), 4, b3_colorBlue,
                    draw.context);
        }
    }

    private static void drawPrismaticJoint(b3DebugDraw draw, JointSlot joint, b3WorldTransform a,
            b3WorldTransform b, float scale) {
        b3Matrix3 r = b3MakeMatrixFromQuat(a.q);
        float s = .2f * scale;
        draw.DrawSegmentFcn.invoke(a.p, b3OffsetPos(a.p, b3MulSV(s, r.cy)), b3_colorGreen, draw.context);
        draw.DrawSegmentFcn.invoke(a.p, b3OffsetPos(a.p, b3MulSV(s, r.cz)), b3_colorBlue, draw.context);
        b3Pos p1;
        b3Pos p2;
        if (joint.prismaticEnableLimit) {
            p1 = b3OffsetPos(a.p, b3MulSV(joint.prismaticLower, r.cx));
            p2 = b3OffsetPos(a.p, b3MulSV(joint.prismaticUpper, r.cx));
            draw.DrawSegmentFcn.invoke(p1, p2, b3_colorOrange, draw.context);
            draw.DrawPointFcn.invoke(p1, 10, b3_colorGreen, draw.context);
            draw.DrawPointFcn.invoke(p2, 10, b3_colorRed, draw.context);
        } else {
            p1 = b3OffsetPos(a.p, b3MulSV(-.5f * scale, r.cx));
            p2 = b3OffsetPos(a.p, b3MulSV(.5f * scale, r.cx));
            draw.DrawSegmentFcn.invoke(p1, p2, b3_colorOrange, draw.context);
        }
        draw.DrawPointFcn.invoke(b.p, 8, b3_colorViolet, draw.context);
    }

    private static void drawFrameAxes(b3DebugDraw draw, b3WorldTransform frame, float length) {
        draw.DrawSegmentFcn.invoke(frame.p,
                b3OffsetPos(frame.p, b3MulSV(length, b3RotateVector(frame.q, b3Vec3_axisX))), b3_colorRed,
                draw.context);
        draw.DrawSegmentFcn.invoke(frame.p,
                b3OffsetPos(frame.p, b3MulSV(length, b3RotateVector(frame.q, b3Vec3_axisY))), b3_colorGreen,
                draw.context);
        draw.DrawSegmentFcn.invoke(frame.p,
                b3OffsetPos(frame.p, b3MulSV(length, b3RotateVector(frame.q, b3Vec3_axisZ))), b3_colorBlue,
                draw.context);
    }

    private static void drawTwistWedge(b3DebugDraw draw, b3WorldTransform a, b3WorldTransform b, float lower,
            float upper, float radius) {
        b3Quat qb = b.q;
        if (b3DotQuat(a.q, qb) < 0) {
            qb = b3NegateQuat(qb);
        }
        b3Quat rel = b3InvMulQuat(a.q, qb);
        for (int i = 0; i < 16; ++i) {
            float t1 = i / 16f;
            float t2 = (i + 1) / 16f;
            float alpha1 = (1 - t1) * lower + t1 * upper;
            float alpha2 = (1 - t2) * lower + t2 * upper;
            b3Pos p1 = b3TransformWorldPoint(a,
                    new b3Vec3(radius * b3Cos(alpha1), radius * b3Sin(alpha1), 0));
            b3Pos p2 = b3TransformWorldPoint(a,
                    new b3Vec3(radius * b3Cos(alpha2), radius * b3Sin(alpha2), 0));
            if (i == 0) {
                draw.DrawSegmentFcn.invoke(a.p, p1, b3_colorCyan, draw.context);
            }
            if (i == 15) {
                draw.DrawSegmentFcn.invoke(p2, a.p, b3_colorCyan, draw.context);
            }
            draw.DrawSegmentFcn.invoke(p1, p2, b3_colorCyan, draw.context);
        }
        float angle = b3GetTwistAngle(rel);
        draw.DrawSegmentFcn.invoke(a.p,
                b3TransformWorldPoint(a, new b3Vec3(radius * b3Cos(angle), radius * b3Sin(angle), 0)),
                b3_colorYellow, draw.context);
    }

    private static void drawRevoluteJoint(b3DebugDraw draw, JointSlot joint, b3WorldTransform a,
            b3WorldTransform b, float scale) {
        drawFrameAxes(draw, a, .1f * scale);
        if (joint.revoluteEnableLimit) {
            drawTwistWedge(draw, a, b, joint.revoluteLowerAngle, joint.revoluteUpperAngle, .2f * scale);
        }
    }

    private static void drawSphericalJoint(b3DebugDraw draw, JointSlot joint, b3WorldTransform a,
            b3WorldTransform b, float scale) {
        drawFrameAxes(draw, a, .1f * scale);
        draw.DrawSegmentFcn.invoke(b.p,
                b3OffsetPos(b.p, b3MulSV(.2f * scale, b3RotateVector(b.q, b3Vec3_axisZ))), b3_colorOrange,
                draw.context);
        if (joint.sphericalEnableTwist) {
            drawTwistWedge(draw, a, b, joint.sphericalLowerTwist, joint.sphericalUpperTwist, .1f * scale);
        }
        if (joint.sphericalEnableCone) {
            float radius = .1f * scale;
            float coneRadius = radius * b3Sin(joint.sphericalConeAngle);
            float coneHeight = radius * b3Cos(joint.sphericalConeAngle);
            for (int i = 0; i < 16; ++i) {
                float p1 = 2f * i / 16f * B3_PI;
                float p2 = 2f * (i + 1) / 16f * B3_PI;
                b3Pos v1 = b3TransformWorldPoint(a,
                        new b3Vec3(coneRadius * b3Cos(p1), coneRadius * b3Sin(p1), coneHeight));
                b3Pos v2 = b3TransformWorldPoint(a,
                        new b3Vec3(coneRadius * b3Cos(p2), coneRadius * b3Sin(p2), coneHeight));
                draw.DrawSegmentFcn.invoke(a.p, v1, b3_colorCyan, draw.context);
                draw.DrawSegmentFcn.invoke(v1, v2, b3_colorCyan, draw.context);
            }
        }
    }

    private static void drawWheelJoint(b3DebugDraw draw, JointSlot joint, b3WorldTransform a,
            b3WorldTransform b, float scale) {
        b3Matrix3 ma = b3MakeMatrixFromQuat(a.q);
        b3Matrix3 mb = b3MakeMatrixFromQuat(b.q);
        draw.DrawSegmentFcn.invoke(a.p, b.p, b3_colorBlue, draw.context);
        if (joint.wheelEnableSuspensionLimit) {
            b3Pos lower = b3OffsetPos(a.p, b3MulSV(joint.wheelLowerSuspensionLimit, ma.cx));
            b3Pos upper = b3OffsetPos(a.p, b3MulSV(joint.wheelUpperSuspensionLimit, ma.cx));
            draw.DrawSegmentFcn.invoke(lower, upper, b3_colorGray, draw.context);
            draw.DrawSegmentFcn.invoke(b3OffsetPos(lower, b3MulSV(-.1f * scale, ma.cy)),
                    b3OffsetPos(lower, b3MulSV(.1f * scale, ma.cy)), b3_colorGreen, draw.context);
            draw.DrawSegmentFcn.invoke(b3OffsetPos(upper, b3MulSV(-.1f * scale, ma.cy)),
                    b3OffsetPos(upper, b3MulSV(.1f * scale, ma.cy)), b3_colorRed, draw.context);
        } else {
            draw.DrawSegmentFcn.invoke(b3OffsetPos(a.p, b3MulSV(-scale, ma.cx)),
                    b3OffsetPos(a.p, b3MulSV(scale, ma.cx)), b3_colorGray, draw.context);
        }
        if (joint.wheelEnableSteering && joint.wheelEnableSteeringLimit) {
            float radius = .5f * scale;
            float lower = joint.wheelLowerSteeringLimit;
            float upper = joint.wheelUpperSteeringLimit;
            b3WorldTransform frame = new b3WorldTransform(b.p, a.q);
            b3CosSin cs = b3ComputeCosSin(lower);
            b3Pos v1 = b3TransformWorldPoint(frame, new b3Vec3(0, -radius * cs.sine, radius * cs.cosine));
            for (int i = 0; i < 16; ++i) {
                float phi = (1 - (i + 1) / 16f) * lower + (i + 1) / 16f * upper;
                cs = b3ComputeCosSin(phi);
                b3Pos v2 = b3TransformWorldPoint(frame, new b3Vec3(0, -radius * cs.sine, radius * cs.cosine));
                if (i == 0) {
                    draw.DrawSegmentFcn.invoke(frame.p, v1, b3_colorCyan, draw.context);
                }
                if (i == 15) {
                    draw.DrawSegmentFcn.invoke(v2, frame.p, b3_colorCyan, draw.context);
                }
                draw.DrawSegmentFcn.invoke(v1, v2, b3_colorCyan, draw.context);
                v1 = v2;
            }
        }
        draw.DrawSegmentFcn.invoke(b3OffsetPos(b.p, b3MulSV(-.5f * scale, mb.cz)),
                b3OffsetPos(b.p, b3MulSV(.5f * scale, mb.cz)), b3_colorMagenta, draw.context);
        draw.DrawPointFcn.invoke(a.p, 5, b3_colorGray, draw.context);
        draw.DrawPointFcn.invoke(b.p, 5, b3_colorDimGray, draw.context);
    }

    static synchronized b3AABB getWorldBounds(b3WorldId id) {
        WorldSlot w = requireWorld(id);
        b3AABB result = new b3AABB();
        boolean have = false;
        for (int i = 0; i < b3_bodyTypeCount; ++i) {
            b3DynamicTree t = w.broadPhase.trees[i];
            if (t.proxyCount == 0) {
                continue;
            }
            b3AABB b = b3DynamicTree_GetRootBounds(t);
            result = have ? b3AABB_Union(result, b) : b.copy();
            have = true;
        }
        return result;
    }

    static synchronized b3TreeStats overlapWorldAabb(b3WorldId id, b3AABB aabb, b3QueryFilter filter,
            b3OverlapResultFcn callback, Object context) {
        return overlapWorldAabb(id, aabb, filter, callback, context, false);
    }

    static b3TreeStats overlapWorldAabbStatic(b3WorldId id, b3AABB aabb, b3QueryFilter filter,
            b3OverlapResultFcn callback, Object context) {
        return overlapWorldAabb(id, aabb, filter, callback, context, true);
    }

    private static b3TreeStats overlapWorldAabb(b3WorldId id, b3AABB aabb, b3QueryFilter filter,
            b3OverlapResultFcn callback, Object context, boolean staticOnly) {
        WorldSlot w = requireWorld(id);
        if (!b3IsValidAABB(aabb) || filter == null || callback == null) {
            throw new IllegalArgumentException("invalid overlap query");
        }
        B3RecordingPort.QueryCapture q = staticOnly || w.recording == null ? null
                : B3RecordingPort.beginQueryOverlapAabb(w.recording, id, aabb, filter);
        b3TreeStats total = new b3TreeStats();
        int treeCount = staticOnly ? b3_staticBody + 1 : b3_bodyTypeCount;
        for (int type = b3_staticBody; type < treeCount; ++type) {
            b3TreeStats s = b3DynamicTree_Query(w.broadPhase.trees[type], aabb, filter.maskBits, false,
                    (int proxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return true;
                        }
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        boolean result = callback.invoke(shapeId, context);
                        if (q != null) {
                            B3RecordingPort.captureOverlap(q, shapeId, result);
                        }
                        return result;
                    }, null);
            total.nodeVisits += s.nodeVisits;
            total.leafVisits += s.leafVisits;
        }
        if (q != null) {
            B3RecordingPort.finishQueryStats(q, 0xE8, total);
        }
        return total;
    }

    static synchronized b3TreeStats overlapWorldShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3OverlapResultFcn callback, Object context) {
        return overlapWorldShape(id, origin, proxy, filter, callback, context, false);
    }

    static b3TreeStats overlapWorldShapeStatic(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3OverlapResultFcn callback, Object context) {
        return overlapWorldShape(id, origin, proxy, filter, callback, context, true);
    }

    private static b3TreeStats overlapWorldShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3QueryFilter filter, b3OverlapResultFcn callback, Object context, boolean staticOnly) {
        WorldSlot w = requireWorld(id);
        if (!b3IsValidPosition(origin) || proxy == null || filter == null || callback == null) {
            throw new IllegalArgumentException("invalid overlap query");
        }
        B3RecordingPort.QueryCapture q = staticOnly || w.recording == null ? null
                : B3RecordingPort.beginQueryOverlapShape(w.recording, id, origin, proxy, filter);
        b3AABB bounds = b3OffsetAABB(b3MakeAABB(proxy.points, proxy.count, proxy.radius), origin);
        b3TreeStats total = new b3TreeStats();
        int treeCount = staticOnly ? b3_staticBody + 1 : b3_bodyTypeCount;
        for (int type = b3_staticBody; type < treeCount; ++type) {
            b3TreeStats s = b3DynamicTree_Query(w.broadPhase.trees[type], bounds, filter.maskBits, false,
                    (int treeProxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return true;
                        }
                        BodySlot body = w.bodies.get(shape.bodyIndex);
                        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
                        if (!overlapShape(shape, transform, proxy)) {
                            return true;
                        }
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        boolean result = callback.invoke(shapeId, context);
                        if (q != null) {
                            B3RecordingPort.captureOverlap(q, shapeId, result);
                        }
                        return result;
                    }, null);
            total.nodeVisits += s.nodeVisits;
            total.leafVisits += s.leafVisits;
        }
        if (q != null) {
            B3RecordingPort.finishQueryStats(q, 0xE9, total);
        }
        return total;
    }

    static synchronized b3TreeStats castWorldRay(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return castWorldRay(id, origin, translation, filter, callback, context, false);
    }

    static b3TreeStats castWorldRayStatic(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return castWorldRay(id, origin, translation, filter, callback, context, true);
    }

    private static b3TreeStats castWorldRay(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter, b3CastResultFcn callback, Object context, boolean staticOnly) {
        WorldSlot w = requireWorld(id);
        if (!b3IsValidPosition(origin) || !b3IsValidVec3(translation) || filter == null || callback == null) {
            throw new IllegalArgumentException("invalid ray query");
        }
        B3RecordingPort.QueryCapture q = staticOnly || w.recording == null ? null
                : B3RecordingPort.beginQueryCastRay(w.recording, id, origin, translation, filter);
        b3TreeStats total = new b3TreeStats();
        float[] fraction = { 1 };
        b3RayCastInput input = new b3RayCastInput(new b3Vec3(origin), translation, 1);
        int treeCount = staticOnly ? b3_staticBody + 1 : b3_bodyTypeCount;
        for (int type = b3_staticBody; type < treeCount; ++type) {
            b3TreeStats s = b3DynamicTree_RayCast(w.broadPhase.trees[type], input, filter.maskBits, false,
                    (b3RayCastInput ray, int proxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return ray.maxFraction;
                        }
                        BodySlot body = w.bodies.get(shape.bodyIndex);
                        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
                        b3RayCastInput local = new b3RayCastInput(new b3Vec3(), ray.translation,
                                ray.maxFraction);
                        b3CastOutput out = rayCastShape(shape, transform, local);
                        if (!out.hit) {
                            return ray.maxFraction;
                        }
                        b3Pos point = new b3Pos(origin.x + out.point.x, origin.y + out.point.y,
                                origin.z + out.point.z);
                        long material = shapeMaterialId(shape, out.materialIndex);
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        float f = callback.invoke(shapeId, point, out.normal, out.fraction, material,
                                out.triangleIndex, out.childIndex, context);
                        if (q != null) {
                            B3RecordingPort.captureCast(q, shapeId, point, out.normal, out.fraction, material,
                                    out.triangleIndex, out.childIndex, f);
                        }
                        if (f >= 0 && f <= 1) {
                            fraction[0] = f;
                        }
                        return f;
                    }, null);
            total.nodeVisits += s.nodeVisits;
            total.leafVisits += s.leafVisits;
            if (fraction[0] == 0) {
                break;
            }
            input.maxFraction = fraction[0];
        }
        if (q != null) {
            B3RecordingPort.finishQueryStats(q, 0xEA, total);
        }
        return total;
    }

    static synchronized b3RayResult castWorldRayClosest(b3WorldId id, b3Pos origin, b3Vec3 translation,
            b3QueryFilter filter) {
        WorldSlot w = requireWorld(id);
        if (!b3IsValidPosition(origin) || !b3IsValidVec3(translation) || filter == null) {
            throw new IllegalArgumentException("invalid closest ray query");
        }
        B3RecordingPort.QueryCapture q = w.recording == null ? null
                : B3RecordingPort.beginQueryCastRayClosest(w.recording, id, origin, translation, filter);
        b3Recording active = w.recording;
        if (active != null) {
            w.recording = null;
        }
        b3RayResult result = new b3RayResult();
        try {
            b3TreeStats stats = castWorldRay(id, origin, translation, filter,
                    (b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, long material, int triangle,
                            int child, Object context) -> {
                        if (fraction == 0) {
                            return -1;
                        }
                        result.shapeId = shape;
                        result.point = point;
                        result.normal = normal;
                        result.fraction = fraction;
                        result.userMaterialId = material;
                        result.triangleIndex = triangle;
                        result.childIndex = child;
                        result.hit = true;
                        return fraction;
                    }, null);
            result.nodeVisits = stats.nodeVisits;
            result.leafVisits = stats.leafVisits;
        } finally {
            w.recording = active;
        }
        if (q != null) {
            B3RecordingPort.finishQueryRayClosest(q, result);
        }
        return result;
    }

    static synchronized b3TreeStats castWorldShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return castWorldShape(id, origin, proxy, translation, filter, callback, context, false);
    }

    static b3TreeStats castWorldShapeStatic(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, b3CastResultFcn callback, Object context) {
        return castWorldShape(id, origin, proxy, translation, filter, callback, context, true);
    }

    private static b3TreeStats castWorldShape(b3WorldId id, b3Pos origin, b3ShapeProxy proxy,
            b3Vec3 translation, b3QueryFilter filter, b3CastResultFcn callback, Object context,
            boolean staticOnly) {
        WorldSlot w = requireWorld(id);
        if (!b3IsValidPosition(origin) || proxy == null || !b3IsValidVec3(translation) || filter == null
                || callback == null) {
            throw new IllegalArgumentException("invalid shape cast");
        }
        B3RecordingPort.QueryCapture q = staticOnly || w.recording == null ? null
                : B3RecordingPort.beginQueryCastShape(w.recording, id, origin, proxy, translation, filter);
        b3TreeStats total = new b3TreeStats();
        float[] fraction = { 1 };
        b3BoxCastInput treeInput = new b3BoxCastInput(
                b3OffsetAABB(b3MakeAABB(proxy.points, proxy.count, proxy.radius), origin), translation, 1);
        int treeCount = staticOnly ? b3_staticBody + 1 : b3_bodyTypeCount;
        for (int type = b3_staticBody; type < treeCount; ++type) {
            b3TreeStats s = b3DynamicTree_BoxCast(w.broadPhase.trees[type], treeInput, filter.maskBits, false,
                    (b3BoxCastInput box, int treeProxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return box.maxFraction;
                        }
                        BodySlot body = w.bodies.get(shape.bodyIndex);
                        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
                        b3ShapeCastInput input = new b3ShapeCastInput();
                        input.proxy = proxy;
                        input.translation = translation;
                        input.maxFraction = box.maxFraction;
                        b3CastOutput out = shapeCastShape(shape, transform, input);
                        if (!out.hit) {
                            return box.maxFraction;
                        }
                        b3Pos point = new b3Pos(origin.x + out.point.x, origin.y + out.point.y,
                                origin.z + out.point.z);
                        long material = shapeMaterialId(shape, out.materialIndex);
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        float f = callback.invoke(shapeId, point, out.normal, out.fraction, material,
                                out.triangleIndex, out.childIndex, context);
                        if (q != null) {
                            B3RecordingPort.captureCast(q, shapeId, point, out.normal, out.fraction, material,
                                    out.triangleIndex, out.childIndex, f);
                        }
                        if (f >= 0 && f <= 1) {
                            fraction[0] = f;
                        }
                        return f;
                    }, null);
            total.nodeVisits += s.nodeVisits;
            total.leafVisits += s.leafVisits;
            if (fraction[0] == 0) {
                break;
            }
            treeInput.maxFraction = fraction[0];
        }
        if (q != null) {
            B3RecordingPort.finishQueryStats(q, 0xEB, total);
        }
        return total;
    }

    static synchronized float castWorldMover(b3WorldId id, b3Pos origin, b3Capsule mover, b3Vec3 translation,
            b3QueryFilter filter, b3MoverFilterFcn callback, Object context) {
        WorldSlot w = requireWorld(id);
        if (origin == null || mover == null || translation == null || filter == null
                || !b3IsValidPosition(origin) || !b3IsValidVec3(translation)) {
            throw new IllegalArgumentException("invalid mover cast");
        }
        B3RecordingPort.QueryCapture q = w.recording == null ? null
                : B3RecordingPort.beginQueryCastMover(w.recording, id, origin, mover, translation, filter);
        float[] fraction = { 1.0f };
        b3Vec3 r = new b3Vec3(mover.radius, mover.radius, mover.radius);
        b3Vec3 lo = b3Sub(b3Min(mover.center1, mover.center2), r);
        b3Vec3 hi = b3Add(b3Max(mover.center1, mover.center2), r);
        b3BoxCastInput treeInput = new b3BoxCastInput(b3OffsetAABB(new b3AABB(lo, hi), origin), translation,
                1.0f);
        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { mover.center1, mover.center2 }, 2, mover.radius);
        for (int type = 0; type < b3_bodyTypeCount; ++type) {
            b3DynamicTree_BoxCast(w.broadPhase.trees[type], treeInput, filter.maskBits, false,
                    (b3BoxCastInput box, int treeProxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return fraction[0];
                        }
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        boolean accepted = callback == null || callback.invoke(shapeId, context);
                        if (q != null) {
                            B3RecordingPort.captureOverlap(q, shapeId, accepted);
                        }
                        if (!accepted) {
                            return fraction[0];
                        }
                        BodySlot body = w.bodies.get(shape.bodyIndex);
                        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
                        b3ShapeCastInput input = new b3ShapeCastInput();
                        input.proxy = proxy;
                        input.translation = translation;
                        input.maxFraction = box.maxFraction;
                        input.canEncroach = mover.radius > 0.0f;
                        b3CastOutput out = shapeCastShape(shape, transform, input);
                        if (out.fraction == 0.0f) {
                            return fraction[0];
                        }
                        fraction[0] = out.fraction;
                        return out.fraction;
                    }, null);
            if (fraction[0] == 0.0f) {
                break;
            }
            treeInput.maxFraction = fraction[0];
        }
        if (q != null) {
            B3RecordingPort.finishQueryMover(q, fraction[0]);
        }
        return fraction[0];
    }

    static synchronized void collideWorldMover(b3WorldId id, b3Pos origin, b3Capsule mover,
            b3QueryFilter filter, b3PlaneResultFcn callback, Object context) {
        WorldSlot w = requireWorld(id);
        if (origin == null || mover == null || filter == null || callback == null
                || !b3IsValidPosition(origin)) {
            throw new IllegalArgumentException("invalid mover collision");
        }
        b3Vec3 r = new b3Vec3(mover.radius, mover.radius, mover.radius);
        b3Vec3 lo = b3Sub(b3Min(mover.center1, mover.center2), r);
        b3Vec3 hi = b3Add(b3Max(mover.center1, mover.center2), r);
        b3AABB aabb = b3OffsetAABB(new b3AABB(lo, hi), origin);
        B3RecordingPort.QueryCapture q = w.recording == null ? null
                : B3RecordingPort.beginQueryCollideMover(w.recording, id, origin, mover, filter);
        for (int type = 0; type < b3_bodyTypeCount; ++type) {
            b3DynamicTree_Query(w.broadPhase.trees[type], aabb, filter.maskBits, false,
                    (int treeProxy, long userData, Object ignored) -> {
                        ShapeSlot shape = w.shapes.get((int) userData);
                        if (!shouldQueryCollide(shape.filter, filter)) {
                            return true;
                        }
                        BodySlot body = w.bodies.get(shape.bodyIndex);
                        b3Transform transform = new b3Transform(new b3Vec3(body.position.x - origin.x,
                                body.position.y - origin.y, body.position.z - origin.z), body.rotation);
                        b3PlaneResult[] planes = new b3PlaneResult[64];
                        for (int i = 0; i < planes.length; ++i) {
                            planes[i] = new b3PlaneResult();
                        }
                        int count = collideMoverShape(planes, shape, transform, mover);
                        if (count == 0) {
                            return true;
                        }
                        b3ShapeId shapeId = new b3ShapeId(shape.index + 1, w.index, shape.generation);
                        boolean result = callback.invoke(shapeId, planes, count, context);
                        if (q != null) {
                            B3RecordingPort.capturePlanes(q, shapeId, planes, count, result);
                        }
                        return result;
                    }, null);
        }
        if (q != null) {
            B3RecordingPort.finishQueryCollideMover(q);
        }
    }

    private static WorldSlot getWorldUnsafe(b3WorldId id) {
        if (id == null || id.index1 < 1 || id.index1 > WORLDS.capacity()) {
            return null;
        }
        WorldSlot world = WORLDS.get(id.index1 - 1);
        return world != null && world.generation == (id.generation & 0xFFFF) ? world : null;
    }

    private static WorldSlot requireWorld(b3WorldId id) {
        WorldSlot world = getWorldUnsafe(id);
        if (world == null) {
            throw new IllegalArgumentException("Invalid b3WorldId");
        }
        if (world.stagedStep != null && world.stagedStep.waiting) {
            throw new IllegalStateException("World step in progress");
        }
        return world;
    }

    private static BodySlot getBodyUnsafe(b3BodyId id) {
        if (id == null || id.world0 < 0 || id.world0 >= WORLDS.capacity() || id.index1 < 1) {
            return null;
        }
        WorldSlot world = WORLDS.get(id.world0);
        if (world == null) {
            return null;
        }
        int index = id.index1 - 1;
        if (index >= world.bodies.size()) {
            return null;
        }
        BodySlot body = world.bodies.get(index);
        return body != null && body.alive && body.generation == (id.generation & 0xFFFF) ? body : null;
    }

    private static BodySlot requireBody(b3BodyId id) {
        BodySlot body = getBodyUnsafe(id);
        if (body == null) {
            throw new IllegalArgumentException("Invalid b3BodyId");
        }
        WorldSlot world = WORLDS.get(id.world0);
        if (world.stagedStep != null && world.stagedStep.waiting) {
            throw new IllegalStateException("World step in progress");
        }
        return body;
    }

    private static ShapeSlot getShapeUnsafe(b3ShapeId id) {
        if (id == null || id.world0 < 0 || id.world0 >= WORLDS.capacity() || id.index1 < 1) {
            return null;
        }
        WorldSlot w = WORLDS.get(id.world0);
        if (w == null) {
            return null;
        }
        int index = id.index1 - 1;
        if (index >= w.shapes.size()) {
            return null;
        }
        ShapeSlot s = w.shapes.get(index);
        return s != null && s.alive && s.generation == (id.generation & 0xffff) ? s : null;
    }

    private static ShapeSlot requireShape(b3ShapeId id) {
        ShapeSlot s = getShapeUnsafe(id);
        if (s == null) {
            throw new IllegalArgumentException("Invalid b3ShapeId");
        }
        WorldSlot world = WORLDS.get(id.world0);
        if (world.stagedStep != null && world.stagedStep.waiting) {
            throw new IllegalStateException("World step in progress");
        }
        return s;
    }

    private static JointSlot getJointUnsafe(b3JointId id) {
        if (id == null || id.world0 < 0 || id.world0 >= WORLDS.capacity() || id.index1 < 1) {
            return null;
        }
        WorldSlot w = WORLDS.get(id.world0);
        if (w == null) {
            return null;
        }
        int index = id.index1 - 1;
        if (index >= w.joints.size()) {
            return null;
        }
        JointSlot j = w.joints.get(index);
        return j != null && j.alive && j.generation == (id.generation & 0xffff) ? j : null;
    }

    static synchronized void restoreTireNormal(b3JointId id, b3Vec3 normal) {
        ((B3TireJoint) requireJoint(id).extension).localNormal = normal;
    }

    static synchronized void restoreExtensionForReplay(b3JointId id, B3RecordingPort.WireReader reader,
            float massA, float massB, b3Matrix3 invA, b3Matrix3 invB, Softness constraint, boolean fixed) {
        JointSlot joint = requireJoint(id);
        joint.preparedInvMassA = massA;
        joint.preparedInvMassB = massB;
        joint.preparedInvIA = invA;
        joint.preparedInvIB = invB;
        joint.preparedConstraintSoftness = constraint;
        joint.preparedFixedRotation = fixed;
        joint.extension.fixed = fixed;
        joint.extension.readSnapshot(reader);
    }

    private static JointSlot requireJoint(b3JointId id) {
        JointSlot j = getJointUnsafe(id);
        if (j == null) {
            throw new IllegalArgumentException("Invalid b3JointId");
        }
        WorldSlot world = WORLDS.get(id.world0);
        if (world.stagedStep != null && world.stagedStep.waiting) {
            throw new IllegalStateException("World step in progress");
        }
        return j;
    }

    private static JointSlot requireDistanceJoint(b3JointId id) {
        JointSlot j = requireJoint(id);
        if (j.type != b3_distanceJoint) {
            throw new IllegalArgumentException("joint is not a distance joint");
        }
        return j;
    }

    private static void validateJointDef(b3JointDef def) {
        if (def == null || def.internalValue != B3_SECRET_COOKIE) {
            throw new IllegalArgumentException(
                    "joint definition must come from a b3Default joint definition");
        }
        if (def.bodyIdA == null || def.bodyIdB == null || B3_IS_NULL(def.bodyIdA) || B3_IS_NULL(def.bodyIdB)
                || def.bodyIdA.index1 == def.bodyIdB.index1 && def.bodyIdA.world0 == def.bodyIdB.world0) {
            throw new IllegalArgumentException("joint requires two distinct bodies");
        }
        if (def.localFrameA == null || def.localFrameB == null || !b3IsValidTransform(def.localFrameA)
                || !b3IsValidTransform(def.localFrameB) || !b3IsValidFloat(def.forceThreshold)
                || def.forceThreshold < 0 || !b3IsValidFloat(def.torqueThreshold) || def.torqueThreshold < 0
                || !b3IsValidFloat(def.constraintHertz) || def.constraintHertz < 0
                || !b3IsValidFloat(def.constraintDampingRatio) || def.constraintDampingRatio < 0) {
            throw new IllegalArgumentException("invalid joint definition");
        }
    }

    private static void validateDistanceJointDef(b3DistanceJointDef def) {
        if (def == null) {
            throw new IllegalArgumentException("null distance joint definition");
        }
        validateJointDef(def.base);
        if (!b3IsValidFloat(def.length) || def.length <= 0 || def.lowerSpringForce > def.upperSpringForce) {
            throw new IllegalArgumentException("invalid distance joint definition");
        }
    }

    private static void destroyContactsBetweenBodies(WorldSlot world, int bodyA, int bodyB) {
        for (int i = world.contacts.size() - 1; i >= 0; --i) {
            ContactSlot c = world.contacts.get(i);
            if (c == null || !c.alive) {
                continue;
            }
            ShapeSlot a = world.shapes.get(c.shapeA);
            ShapeSlot b = world.shapes.get(c.shapeB);
            if (a.bodyIndex == bodyA && b.bodyIndex == bodyB
                    || a.bodyIndex == bodyB && b.bodyIndex == bodyA) {
                destroyContact(world, i);
            }
        }
    }

    private static boolean bodiesConnectedNoCollide(WorldSlot world, int bodyA, int bodyB) {
        BodySlot a = world.bodies.get(bodyA);
        for (int i = 0; i < a.jointIndices.size(); ++i) {
            int index = a.jointIndices.get(i);
            JointSlot j = world.joints.get(index);
            if (j != null && j.alive && !j.collideConnected && (j.bodyA == bodyB || j.bodyB == bodyB)) {
                return true;
            }
        }
        return false;
    }

    private static void bufferBodyForPairs(WorldSlot world, BodySlot body) {
        if (!body.enabled) {
            return;
        }
        for (int index : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(index);
            B3BroadPhasePort.touchProxy(world.broadPhase, shape.proxyKey);
        }
    }

    private static b3ShapeId createShape(b3BodyId bodyId, b3ShapeDef def, int type, Object geometry) {
        validateShapeDef(def);
        BodySlot body = requireBody(bodyId);
        WorldSlot world = WORLDS.get(body.worldIndex);
        int index = b3AllocId(world.shapeIdPool);
        ShapeSlot old = index < world.shapes.size() ? world.shapes.get(index) : null;
        int generation = old == null ? 1 : (old.generation + 1) & 0xffff;
        ShapeSlot shape = new ShapeSlot(index, generation, world.index, body.index, type, geometry, def);
        if (ownsSnapshotMaterials(shape) && old != null) {
            shape.snapshotInlineMaterial = (ownsSnapshotMaterials(old) ? old.snapshotInlineMaterial
                    : old.material).copy();
        }
        if (type == b3_compoundShape) {
            world.compoundShapeCount++;
        }
        if (shape.sensor) {
            shape.sensorIndex = world.sensors.size();
            world.sensors.add(shape);
        }
        shape.nameId = addName(world, shape.name);
        shape.name = findName(world, shape.nameId);
        if (index == world.shapes.size()) {
            world.shapes.add(shape);
        } else {
            world.shapes.set(index, shape);
        }
        body.shapeIndices.add(0, index);
        if (body.enabled) {
            createShapeProxy(world, body, shape, def.invokeContactCreation && type != b3_compoundShape);
        }
        if (def.updateBodyMass) {
            updateBodyMass(world, body);
        } else {
            body.dirtyMass = true;
        }
        return new b3ShapeId(index + 1, world.index, generation);
    }

    private static void validateShapeDef(b3ShapeDef def) {
        if (def == null || def.internalValue != B3_SECRET_COOKIE) {
            throw new IllegalArgumentException("shape definition must come from b3DefaultShapeDef");
        }
        if (!b3IsValidFloat(def.density) || def.density < 0 || def.baseMaterial == null
                || !b3IsValidFloat(def.baseMaterial.friction) || def.baseMaterial.friction < 0
                || !b3IsValidFloat(def.baseMaterial.restitution) || def.baseMaterial.restitution < 0) {
            throw new IllegalArgumentException("invalid shape definition");
        }
    }

    private static void destroyShapeInternal(WorldSlot world, BodySlot body, int index) {
        ShapeSlot shape = world.shapes.get(index);
        if (shape == null || !shape.alive) {
            return;
        }
        for (int i = world.contacts.size() - 1; i >= 0; --i) {
            ContactSlot c = world.contacts.get(i);
            if (c != null && c.alive && (c.shapeA == index || c.shapeB == index)) {
                destroyContact(world, i);
            }
        }
        if (shape.sensor) {
            ShapeSlot moved = world.sensors.remove(world.sensors.size() - 1);
            if (moved != shape) {
                world.sensors.set(shape.sensorIndex, moved);
                moved.sensorIndex = shape.sensorIndex;
            }
            shape.sensorIndex = B3_NULL_INDEX;
        }
        destroyShapeProxy(world, shape);
        if (shape.userShape != null && world.destroyDebugShape != null) {
            world.destroyDebugShape.invoke(shape.userShape, world.userDebugShapeContext);
        }
        shape.userShape = null;
        releaseShapeGeometry(world, shape);
        body.shapeIndices.remove(Integer.valueOf(index));
        shape.alive = false;
        b3FreeId(world.shapeIdPool, index);
    }

    private static b3HullData acquireHull(WorldSlot world, b3HullData source, boolean owned) {
        java.util.ArrayList<HullEntry> bucket = world.hullDatabase.get(source.hash);
        if (bucket != null) {
            for (HullEntry entry : bucket) {
                if (b3CompareHullData(entry.hull, source)) {
                    entry.references++;
                    return entry.hull;
                }
            }
        }
        b3HullData shared = owned ? source : b3CloneHull(source);
        if (shared == null) {
            throw new IllegalArgumentException("invalid hull");
        }
        if (bucket == null) {
            bucket = new java.util.ArrayList<>();
            world.hullDatabase.put(source.hash, bucket);
        }
        HullEntry entry = new HullEntry(shared);
        bucket.add(entry);
        world.hullDatabaseByIdentity.put(shared, entry);
        return shared;
    }

    private static void releaseHull(WorldSlot world, b3HullData hull) {
        HullEntry entry = world.hullDatabaseByIdentity.get(hull);
        if (entry == null || entry.references <= 0) {
            throw new IllegalStateException("hull is not owned by this world");
        }
        if (--entry.references != 0) {
            return;
        }
        world.hullDatabaseByIdentity.remove(hull);
        java.util.ArrayList<HullEntry> bucket = world.hullDatabase.get(hull.hash);
        if (bucket == null || !bucket.remove(entry)) {
            throw new IllegalStateException("hull database is inconsistent");
        }
        if (bucket.isEmpty()) {
            world.hullDatabase.remove(hull.hash);
        }
    }

    private static void releaseShapeGeometry(WorldSlot world, ShapeSlot shape) {
        if (shape.type == b3_compoundShape) {
            world.compoundShapeCount--;
        }
        if (shape.type == b3_hullShape && shape.hull != null) {
            releaseHull(world, shape.hull);
            shape.hull = null;
        }
    }

    private static void createShapeProxy(WorldSlot world, BodySlot body, ShapeSlot shape, boolean force) {
        updateShapeAabbs(body, shape);
        shape.proxyKey = b3BroadPhase_CreateProxy(world.broadPhase, body.type, shape.fatAabb,
                shape.filter.categoryBits, shape.index, force);
    }

    private static void destroyShapeProxy(WorldSlot world, ShapeSlot shape) {
        if (shape.proxyKey != B3_NULL_INDEX) {
            b3BroadPhase_DestroyProxy(world.broadPhase, shape.proxyKey);
            shape.proxyKey = B3_NULL_INDEX;
        }
    }

    private static void resetShapeAfterGeometryChange(WorldSlot world, ShapeSlot shape) {
        for (int i = world.contacts.size() - 1; i >= 0; --i) {
            ContactSlot contact = world.contacts.get(i);
            if (contact != null && contact.alive
                    && (contact.shapeA == shape.index || contact.shapeB == shape.index)) {
                destroyContact(world, i);
            }
        }
        if (shape.userShape != null && world.destroyDebugShape != null) {
            world.destroyDebugShape.invoke(shape.userShape, world.userDebugShapeContext);
        }
        shape.userShape = null;
        BodySlot body = world.bodies.get(shape.bodyIndex);
        if (shape.proxyKey != B3_NULL_INDEX) {
            destroyShapeProxy(world, shape);
            createShapeProxy(world, body, shape, true);
        } else {
            updateShapeAabbs(body, shape);
        }
        if (body.type != b3_staticBody) {
            wakeConnected(world, body);
        }
    }

    private static void updateShapeAabbs(BodySlot body, ShapeSlot shape) {
        updateShapeAabbs(body, shape, SOLVER_SCRATCH.get());
    }

    private static void updateShapeAabbs(BodySlot body, ShapeSlot shape, SolverScratch scratch) {
        b3AABB box;
        if (shape.type == b3_hullShape) {
            box = scratch.computedAabb;
            computeHullAabbInto(box, shape.hull, body, scratch);
        } else {
            b3Transform xf = new b3Transform(body.position, body.rotation);
            if (shape.type == b3_sphereShape) {
                box = b3ComputeSphereAABB(shape.sphere, xf);
            } else if (shape.type == b3_capsuleShape) {
                box = b3ComputeCapsuleAABB(shape.capsule, xf);
            } else if (shape.type == b3_meshShape) {
                box = b3ComputeMeshAABB(shape.mesh.data, xf, shape.mesh.scale);
            } else if (shape.type == b3_heightShape) {
                box = b3ComputeHeightFieldAABB(shape.heightField, xf);
            } else {
                box = b3ComputeCompoundAABB(shape.compound, xf);
            }
        }
        float speculative = 4 * B3_LINEAR_SLOP();
        setExpandedAabb(shape.aabb, box, speculative);
        float margin = body.type == b3_staticBody ? speculative : shape.aabbMargin;
        setExpandedAabb(shape.fatAabb, shape.aabb, margin);
    }

    private static void computeHullAabbInto(b3AABB out, b3HullData hull, BodySlot body,
            SolverScratch scratch) {
        b3AABB local = hull.aabb;
        float localCenterX = .5f * (local.lowerBound.x + local.upperBound.x);
        float localCenterY = .5f * (local.lowerBound.y + local.upperBound.y);
        float localCenterZ = .5f * (local.lowerBound.z + local.upperBound.z);
        float extentX = .5f * (local.upperBound.x - local.lowerBound.x);
        float extentY = .5f * (local.upperBound.y - local.lowerBound.y);
        float extentZ = .5f * (local.upperBound.z - local.lowerBound.z);
        scratch.finalizeRotatedCenter.set(localCenterX, localCenterY, localCenterZ);
        rotateInto(scratch.finalizeLocalOmega, body.rotation, scratch.finalizeRotatedCenter, scratch);
        float centerX = body.position.x + scratch.finalizeLocalOmega.x;
        float centerY = body.position.y + scratch.finalizeLocalOmega.y;
        float centerZ = body.position.z + scratch.finalizeLocalOmega.z;
        makeMatrixFromQuatInto(scratch.rotationMatrix, body.rotation);
        b3Matrix3 matrix = scratch.rotationMatrix;
        float worldExtentX = b3AbsFloat(matrix.cx.x) * extentX + b3AbsFloat(matrix.cy.x) * extentY
                + b3AbsFloat(matrix.cz.x) * extentZ;
        float worldExtentY = b3AbsFloat(matrix.cx.y) * extentX + b3AbsFloat(matrix.cy.y) * extentY
                + b3AbsFloat(matrix.cz.y) * extentZ;
        float worldExtentZ = b3AbsFloat(matrix.cx.z) * extentX + b3AbsFloat(matrix.cy.z) * extentY
                + b3AbsFloat(matrix.cz.z) * extentZ;
        out.lowerBound.set(centerX - worldExtentX, centerY - worldExtentY, centerZ - worldExtentZ);
        out.upperBound.set(centerX + worldExtentX, centerY + worldExtentY, centerZ + worldExtentZ);
    }

    private static void setExpandedAabb(b3AABB out, b3AABB box, float amount) {
        out.lowerBound.set(box.lowerBound.x - amount, box.lowerBound.y - amount, box.lowerBound.z - amount);
        out.upperBound.set(box.upperBound.x + amount, box.upperBound.y + amount, box.upperBound.z + amount);
    }

    private static b3AABB expand(b3AABB box, float amount) {
        return new b3AABB(
                new b3Vec3(box.lowerBound.x - amount, box.lowerBound.y - amount, box.lowerBound.z - amount),
                new b3Vec3(box.upperBound.x + amount, box.upperBound.y + amount, box.upperBound.z + amount));
    }

    private static b3MassData computeShapeMass(ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            return b3ComputeSphereMass(shape.sphere, shape.density);
        }
        if (shape.type == b3_capsuleShape) {
            return b3ComputeCapsuleMass(shape.capsule, shape.density);
        }
        if (shape.type == b3_hullShape) {
            return b3ComputeHullMass(shape.hull, shape.density);
        }
        return new b3MassData();
    }

    private static void invalidateBodyContactTransforms(WorldSlot world, BodySlot body) {
        for (int index : body.contactIndices) {
            ContactSlot contact = world.contacts.get(index);
            if (contact != null && contact.alive) {
                contact.relativeTransformValid = false;
            }
        }
    }

    private static void updateBodyMass(WorldSlot world, BodySlot body) {
        b3Pos oldWorldCenter = body.worldCenter.copy();
        body.dirtyMass = false;
        body.mass = 0;
        body.inverseMass = 0;
        body.inertia = new b3Matrix3();
        body.localInverseInertia = new b3Matrix3();
        body.worldInverseInertia = new b3Matrix3();
        body.gyroInertia = new b3Matrix3();
        if (world.currentCrossSeeds != null) {
            body.enableGyroscopicTorque = false;
        }
        body.localCenter = new b3Vec3();
        body.worldCenter = body.position.copy();
        if (body.type != b3_dynamicBody || body.shapeIndices.isEmpty()) {
            if (world.currentCrossSeeds != null && body.type == b3_staticBody) {
                body.minExtent = B3_HUGE();
                body.maxExtent = new b3Vec3();
            } else {
                updateBodyExtents(world, body);
            }
            return;
        }
        invalidateBodyContactTransforms(world, body);
        java.util.ArrayList<b3MassData> masses = new java.util.ArrayList<>();
        for (int index : body.shapeIndices) {
            b3MassData m = computeShapeMass(world.shapes.get(index));
            masses.add(m);
            body.mass += m.mass;
            body.localCenter = b3MulAdd(body.localCenter, m.mass, m.center);
        }
        if (body.mass > 0) {
            body.inverseMass = 1 / body.mass;
            body.localCenter = b3MulSV(body.inverseMass, body.localCenter);
        }
        for (b3MassData m : masses) {
            if (m.mass == 0) {
                continue;
            }
            b3Vec3 offset = b3Sub(body.localCenter, m.center);
            body.inertia = b3AddMM(body.inertia, b3AddMM(m.inertia, b3Steiner(m.mass, offset)));
        }
        if (body.motionLocks.angularX && body.motionLocks.angularY && body.motionLocks.angularZ) {
            if (!world.revised) {
                body.inertia = new b3Matrix3();
            }
        } else if (b3Det(body.inertia) > 0) {
            body.localInverseInertia = b3InvertT(body.inertia);
            body.worldInverseInertia = rotateBodyInverseInertia(body.rotation, body.localInverseInertia);
        }
        updateGyroInertia(body);
        body.worldCenter = b3TransformWorldPoint(new b3WorldTransform(body.position, body.rotation),
                body.localCenter);
        updateBodyExtents(world, body);
        if (body.awake) {
            body.linearVelocity = b3Add(body.linearVelocity,
                    b3Cross(body.angularVelocity, b3Sub(body.worldCenter, oldWorldCenter)));
        }
    }

    private static void updateGyroInertia(BodySlot body) {
        WorldSlot world = WORLDS.get(body.worldIndex);
        if (world.currentCrossSeeds != null) {
            body.enableGyroscopicTorque = !(body.motionLocks.angularX && body.motionLocks.angularY
                    && body.motionLocks.angularZ) && B3BodyInertia.requiresGyroscopicTorque(body.inertia,
                            world.isotropicInertiaTolerance);
            body.gyroInertia.cx.set(body.inertia.cx);
            body.gyroInertia.cy.set(body.inertia.cy);
            body.gyroInertia.cz.set(body.inertia.cz);
        } else {
            invertMatrixInto(body.gyroInertia, body.localInverseInertia, SOLVER_SCRATCH.get());
        }
    }

    private static void updateBodyExtents(WorldSlot world, BodySlot body) {
        if (world.currentCrossSeeds != null) {
            body.minExtent = B3_HUGE();
            body.maxExtent = new b3Vec3();
            for (int shapeIndex : body.shapeIndices) {
                b3ShapeExtent extent = computeCurrentShapeExtent(world.shapes.get(shapeIndex),
                        body.localCenter);
                body.minExtent = b3MinFloat(body.minExtent, extent.minExtent);
                body.maxExtent = b3Max(body.maxExtent, extent.maxExtent);
            }
        } else {
            body.minExtent = body.shapeIndices.isEmpty() ? Float.MAX_VALUE
                    : computeBodyMinExtent(world, body);
            body.maxExtent = computeBodyMaxExtent(world, body);
        }
    }

    private static b3Vec3 b3FarthestPointOnAABB(b3AABB box, b3Vec3 point) {
        return new b3Vec3(
                point.x - box.lowerBound.x > box.upperBound.x - point.x ? box.lowerBound.x : box.upperBound.x,
                point.y - box.lowerBound.y > box.upperBound.y - point.y ? box.lowerBound.y : box.upperBound.y,
                point.z - box.lowerBound.z > box.upperBound.z - point.z ? box.lowerBound.z
                        : box.upperBound.z);
    }

    private static b3ShapeExtent computeCurrentShapeExtent(ShapeSlot shape, b3Vec3 center) {
        b3ShapeExtent extent = new b3ShapeExtent();
        if (shape.type == b3_sphereShape) {
            float r = shape.sphere.radius;
            extent.minExtent = r;
            extent.maxExtent = b3Add(b3Abs(b3Sub(shape.sphere.center, center)), new b3Vec3(r, r, r));
        } else if (shape.type == b3_capsuleShape) {
            float r = shape.capsule.radius;
            extent.minExtent = r;
            extent.maxExtent = b3Add(b3Max(b3Abs(b3Sub(shape.capsule.center1, center)),
                    b3Abs(b3Sub(shape.capsule.center2, center))), new b3Vec3(r, r, r));
        } else if (shape.type == b3_hullShape) {
            return b3ComputeHullExtent(shape.hull, center);
        } else if (shape.type == b3_meshShape || shape.type == b3_compoundShape) {
            b3AABB box = shape.type == b3_meshShape
                    ? b3ComputeMeshAABB(shape.mesh.data, b3Transform_identity, shape.mesh.scale)
                    : b3ComputeCompoundAABB(shape.compound, b3Transform_identity);
            extent.minExtent = b3MinFloat(b3Length(b3Sub(box.lowerBound, center)),
                    b3Length(b3Sub(box.upperBound, center)));
            extent.maxExtent = b3Abs(b3Sub(b3FarthestPointOnAABB(box, center), center));
        }
        return extent;
    }

    private static b3Matrix3 rotateBodyInverseInertia(b3Quat rotation, b3Matrix3 localInverseInertia) {
        b3Matrix3 matrix = b3MakeMatrixFromQuat(rotation);
        return b3MulMM(b3MulMM(matrix, localInverseInertia), b3Transpose(matrix));
    }

    private static float computeShapeMargin(ShapeSlot shape) {
        if (shape.type == b3_meshShape || shape.type == b3_heightShape || shape.type == b3_compoundShape) {
            return .05f * b3GetLengthUnitsPerMeter();
        }
        float extent;
        if (shape.type == b3_sphereShape) {
            extent = shape.sphere.radius;
        } else if (shape.type == b3_capsuleShape) {
            extent = .5f * b3Distance(shape.capsule.center1, shape.capsule.center2) + shape.capsule.radius;
        } else {
            extent = 0;
            for (b3Vec3 p : shape.hull.points) {
                extent = b3MaxFloat(extent, b3Distance(p, shape.hull.center));
            }
        }
        return b3MinFloat(.05f * b3GetLengthUnitsPerMeter(), .125f * extent);
    }

    private static void updateBroadPhasePairs(WorldSlot world) {
        if (world.broadPhase.trees[b3_dynamicBody].version == B3PairedTree.VERSION) {
            updateCurrentBroadPhasePairs(world);
            return;
        }
        b3BroadPhase bp = world.broadPhase;
        if (bp.moveArray.isEmpty()) {
            return;
        }

        java.util.List<Integer> moves = bp.moveArray;
        int moveCount = moves.size();
        if (world.broadPhasePairResults.length < moveCount) {
            int nextCapacity = world.broadPhasePairResults.length == 0 ? 16
                    : world.broadPhasePairResults.length;
            while (nextCapacity < moveCount) {
                nextCapacity = nextCapacity + (nextCapacity >> 1) + 1;
            }
            world.broadPhasePairResults = java.util.Arrays.copyOf(world.broadPhasePairResults,
                    nextCapacity);
        }
        java.util.ArrayList<int[]>[] results = world.broadPhasePairResults;
        for (int i = 0; i < moveCount; ++i) {
            if (results[i] == null) {
                results[i] = new java.util.ArrayList<>();
            } else {
                results[i].clear();
            }
        }

        parallelFor(world, moveCount, 64, (int start, int end, int workerIndex, Object context) -> {
            for (int i = start; i < end; ++i) {
                int key = moves.get(i);
                int queryType = B3_PROXY_TYPE(key);
                int queryId = B3_PROXY_ID(key);
                java.util.ArrayList<int[]> pairs = results[i];
                // Internal queries only read the tree AABB during this completed move stage. The
                // public getter must return a defensive copy, but making one here for every moved
                // proxy was one of the largest steady-state allocation sites in JFR.
                b3AABB bounds = bp.trees[queryType].nodes[queryId].aabb;
                int queryShape = (int) b3DynamicTree_GetUserData(bp.trees[queryType], queryId);
                if (queryType == b3_dynamicBody) {
                    queryPairs(world, pairs, key, queryShape, bounds, b3_kinematicBody);
                    queryPairs(world, pairs, key, queryShape, bounds, b3_staticBody);
                }
                queryPairs(world, pairs, key, queryShape, bounds, b3_dynamicBody);
            }
        }, null, "pairs");

        Object treeTask = null;
        if (world.taskCount < B3_MAX_TASKS) {
            treeTask = world.enqueueTask.invoke(B3WorldPort::rebuildBroadPhaseTrees, world,
                    world.userTaskContext, "rebuild tree");
            world.taskCount++;
        } else {
            rebuildBroadPhaseTrees(world);
        }

        for (int i = 0; i < moveCount; ++i) {
            java.util.ArrayList<int[]> pairs = results[i];
            for (int pairIndex = 0; pairIndex < pairs.size(); ++pairIndex) {
                int[] p = pairs.get(pairIndex);
                createContact(world, p[0], p[1], p[2]);
            }
        }
        for (int i = 0; i < moveCount; ++i) {
            int key = moves.get(i);
            b3ClearBit(bp.movedProxies[B3_PROXY_TYPE(key)], B3_PROXY_ID(key));
        }
        bp.moveArray.clear();

        if (treeTask != null) {
            world.finishTask.invoke(treeTask, world.userTaskContext);
        }
    }

    private static void updateCurrentBroadPhasePairs(WorldSlot world) {
        try {
            int movedCount = beginPairs(world);
            if (movedCount >= 0) {
                stageSelfPairs(world, movedCount);
                endPairs(world);
            }
        } finally {
            world.broadPhase.movedSiblings = null;
        }
    }

    private static int beginPairs(WorldSlot world) {
        b3BroadPhase broadPhase = world.broadPhase;
        b3DynamicTree dynamic = broadPhase.trees[b3_dynamicBody];
        b3DynamicTree kinematic = broadPhase.trees[b3_kinematicBody];
        b3DynamicTree statics = broadPhase.trees[b3_staticBody];
        if ((statics.nodes[0].flagIndex & B3PairedTree.MOVED) == 0
                && (kinematic.nodes[0].flagIndex & B3PairedTree.MOVED) == 0 && kinematic.dfsOrdered
                && (dynamic.nodes[0].flagIndex & B3PairedTree.MOVED) == 0 && dynamic.dfsOrdered) {
            return -1;
        }
        boolean checkCompounds = world.compoundShapeCount > 0;
        for (int i = 0; i < world.workerCount; i++) {
            CurrentPairWorker worker = world.currentPairWorkers[i];
            if (worker == null) {
                world.currentPairWorkers[i] = worker = new CurrentPairWorker(world);
            }
            worker.keyCount = worker.batchCount = 0;
            worker.worldHasCompounds = checkCompounds;
            worker.checkCompounds = checkCompounds;
        }
        int pairCapacity = Math.max(dynamic.nodeEnd / 2, 1);
        if (world.currentMovedSiblings.length < pairCapacity) {
            world.currentMovedSiblings = new int[pairCapacity + pairCapacity / 2];
        }
        broadPhase.movedSiblings = world.currentMovedSiblings;
        int movedCount = B3PairTraversal.gatherMovedSiblings(dynamic, broadPhase.movedSiblings);
        B3PairTraversal.Seeds seeds = world.currentCrossSeeds;
        int staticCount = B3PairTraversal.gatherCrossSeeds(dynamic, statics, seeds, 0);
        int kinematicCount = B3PairTraversal.gatherCrossSeeds(dynamic, kinematic, seeds, staticCount);
        parallelFor(world, staticCount + kinematicCount, 1,
                (int start, int end, int workerIndex, Object context) -> {
                    CurrentPairWorker worker = world.currentPairWorkers[workerIndex];
                    int staticEnd = Math.min(end, staticCount);
                    worker.checkCompounds = worker.worldHasCompounds;
                    for (int i = start; i < staticEnd; i++) {
                        B3PairTraversal.collideCrossPairs(dynamic, statics, seeds.first[i],
                                seeds.second[i],
                                worker);
                    }
                    worker.flush();
                    worker.checkCompounds = false;
                    for (int i = Math.max(start, staticCount); i < end; i++) {
                        B3PairTraversal.collideCrossPairs(dynamic, kinematic, seeds.first[i],
                                seeds.second[i],
                                worker);
                    }
                    worker.flush();
                }, null, "cross pairs");
        return movedCount;
    }

    private static void stageSelfPairs(WorldSlot world, int movedCount) {
        b3BroadPhase broadPhase = world.broadPhase;
        b3DynamicTree dynamic = broadPhase.trees[b3_dynamicBody];
        parallelFor(world, movedCount, 64, (int start, int end, int workerIndex, Object context) -> {
            CurrentPairWorker worker = world.currentPairWorkers[workerIndex];
            worker.checkCompounds = false;
            for (int i = start; i < end; i++) {
                int sibling = broadPhase.movedSiblings[i];
                B3PairTraversal.collideCrossPairs(dynamic, dynamic, sibling, sibling + 1, worker);
            }
            worker.flush();
        }, null, "self pairs");
    }

    private static void endPairs(WorldSlot world) {
        b3BroadPhase broadPhase = world.broadPhase;
        b3DynamicTree statics = broadPhase.trees[b3_staticBody];
        B3PairedTree.clearMoved(statics);
        if (world.stagedStep == null && world.taskCount < B3_MAX_TASKS) {
            world.userTreeTask = world.enqueueTask.invoke(B3WorldPort::rebuildBroadPhaseTrees, world,
                    world.userTaskContext, "rebuild tree");
            world.taskCount++;
        } else if (world.stagedStep == null) {
            rebuildBroadPhaseTrees(world);
        }
        int total = 0;
        for (int i = 0; i < world.workerCount; i++) {
            total = Math.addExact(total, world.currentPairWorkers[i].keyCount);
        }
        if (world.currentPairKeys.length < total) {
            world.currentPairKeys = new long[total + total / 2];
        }
        int cursor = 0;
        for (int i = 0; i < world.workerCount; i++) {
            CurrentPairWorker worker = world.currentPairWorkers[i];
            for (int key = 0; key < worker.keyCount; key++) {
                world.currentPairKeys[cursor++] = worker.keys[key] ^ Long.MIN_VALUE;
            }
        }
        java.util.Arrays.sort(world.currentPairKeys, 0, total);
        long previous = 0;
        for (int i = 0; i < total; i++) {
            long key = world.currentPairKeys[i] ^ Long.MIN_VALUE;
            boolean duplicate = i > 0 && key == previous;
            assert !duplicate : "duplicate broad-phase pair";
            if (duplicate) {
                continue;
            }
            previous = key;
            int shapeA = (int) ((key >>> (64 - B3_SHAPE_POWER)) & (B3_MAX_SHAPES - 1L));
            int shapeB = (int) ((key >>> (64 - 2 * B3_SHAPE_POWER)) & (B3_MAX_SHAPES - 1L));
            createContact(world, shapeA, shapeB, (int) (key & (B3_MAX_CHILD_SHAPES - 1L)));
        }
        broadPhase.movedSiblings = null;
    }

    private static void finishCurrentTreeTask(WorldSlot world) {
        Object task = world.userTreeTask;
        if (task == null) {
            return;
        }
        world.userTreeTask = null;
        world.finishTask.invoke(task, world.userTaskContext);
    }

    private static boolean shouldCreateCurrentPair(WorldSlot world, int shapeA, int shapeB) {
        ShapeSlot first = world.shapes.get(shapeA);
        ShapeSlot second = world.shapes.get(shapeB);
        if (first.bodyIndex == second.bodyIndex || first.sensor || second.sensor
                || !shouldShapesCollide(first.filter, second.filter)
                || bodiesConnectedNoCollide(world, first.bodyIndex, second.bodyIndex)) {
            return false;
        }
        if ((first.enableCustomFiltering || second.enableCustomFiltering)
                && world.customFilterCallback != null) {
            return world.customFilterCallback.invoke(new b3ShapeId(shapeA + 1, world.index, first.generation),
                    new b3ShapeId(shapeB + 1, world.index, second.generation), world.customFilterContext);
        }
        return true;
    }

    private static final class CurrentPairWorker
            implements B3PairTraversal.CandidateCallback, b3CompoundQueryFcn {
        final WorldSlot world;
        final int[] first = new int[32];
        final int[] second = new int[32];
        final int[] plainFirst = new int[32];
        final int[] plainSecond = new int[32];
        long[] keys = new long[64];
        int keyCount;
        int batchCount;
        int compoundShape;
        int otherShape;
        boolean checkCompounds;
        boolean worldHasCompounds;

        CurrentPairWorker(WorldSlot world) {
            this.world = world;
        }

        @Override
        public void add(int shapeA, int shapeB) {
            first[batchCount] = shapeA;
            second[batchCount++] = shapeB;
            if (batchCount == first.length) {
                flush();
            }
        }

        void append(long key) {
            if (keyCount == keys.length) {
                keys = java.util.Arrays.copyOf(keys, keys.length + keys.length / 2);
            }
            keys[keyCount++] = key;
        }

        void flush() {
            int count = batchCount;
            int plainCount = 0;
            batchCount = 0;
            for (int i = 0; i < count; i++) {
                if (checkCompounds && world.shapes.get(first[i]).type == b3_compoundShape) {
                    emitCompound(first[i], second[i]);
                } else if (checkCompounds && world.shapes.get(second[i]).type == b3_compoundShape) {
                    emitCompound(second[i], first[i]);
                } else {
                    plainFirst[plainCount] = first[i];
                    plainSecond[plainCount++] = second[i];
                }
            }
            for (int i = 0; i < plainCount; i++) {
                int a = plainFirst[i];
                int b = plainSecond[i];
                long key = b3ShapePairKey(a, b, 0);
                if (!b3ContainsKey(world.broadPhase.pairSet, key) && shouldCreateCurrentPair(world, a, b)) {
                    append(key);
                }
            }
        }

        void emitCompound(int compoundIndex, int otherIndex) {
            ShapeSlot compound = world.shapes.get(compoundIndex);
            ShapeSlot other = world.shapes.get(otherIndex);
            b3DynamicTree tree = world.broadPhase.trees[B3_PROXY_TYPE(other.proxyKey)];
            int proxy = B3_PROXY_ID(other.proxyKey);
            b3AABB otherBounds = tree.nodes[tree.proxies[proxy].node].aabb;
            BodySlot body = world.bodies.get(compound.bodyIndex);
            b3AABB localBounds = b3AABB_Transform(
                    b3InvertTransform(new b3Transform(body.position, body.rotation)), otherBounds);
            compoundShape = compoundIndex;
            otherShape = otherIndex;
            int start = keyCount;
            b3QueryCompound(compound.compound, localBounds, this, null);
            if (keyCount > start && !shouldCreateCurrentPair(world, compoundIndex, otherIndex)) {
                keyCount = start;
            }
        }

        @Override
        public boolean invoke(b3CompoundData compound, int child, Object context) {
            long key = b3ShapePairKey(compoundShape, otherShape, child);
            if (!b3ContainsKey(world.broadPhase.pairSet, key)) {
                append(key);
            }
            return true;
        }
    }

    private static void rebuildBroadPhaseTrees(Object context) {
        WorldSlot world = (WorldSlot) context;
        b3DynamicTree_Rebuild(world.broadPhase.trees[b3_dynamicBody], false);
        b3DynamicTree_Rebuild(world.broadPhase.trees[b3_kinematicBody], false);
    }

    private static void queryPairs(WorldSlot world, java.util.ArrayList<int[]> pairs, int queryKey,
            int queryShape, b3AABB bounds, int treeType) {
        PairQueryContext context = PAIR_QUERY_CONTEXT.get();
        context.world = world;
        context.pairs = pairs;
        context.queryKey = queryKey;
        context.queryShape = queryShape;
        context.bounds = bounds;
        context.treeType = treeType;
        b3DynamicTree_Query(world.broadPhase.trees[treeType], bounds, B3_DEFAULT_MASK_BITS, false,
                PAIR_QUERY_CALLBACK, context);
    }

    private static boolean queryPairCallback(int proxyId, long userData, Object value) {
        PairQueryContext context = (PairQueryContext) value;
        WorldSlot world = context.world;
        b3BroadPhase bp = world.broadPhase;
        int shapeIndex = (int) userData;
        if (shapeIndex == context.queryShape) {
            return true;
        }
        int proxyKey = B3_PROXY_KEY(proxyId, context.treeType);
        int queryType = B3_PROXY_TYPE(context.queryKey);
        if (queryType == b3_dynamicBody) {
            if (context.treeType == b3_dynamicBody && proxyKey < context.queryKey
                    && b3GetBit(bp.movedProxies[context.treeType], proxyId)) {
                return true;
            }
        } else {
            if (context.treeType != b3_dynamicBody) {
                throw new IllegalStateException();
            }
            if (b3GetBit(bp.movedProxies[context.treeType], proxyId)) {
                return true;
            }
        }
        ShapeSlot candidate = world.shapes.get(shapeIndex);
        if (candidate.type == b3_compoundShape) {
            BodySlot body = world.bodies.get(candidate.bodyIndex);
            b3AABB local = b3AABB_Transform(b3InvertTransform(new b3Transform(body.position, body.rotation)),
                    context.bounds);
            context.compoundShape = shapeIndex;
            b3DynamicTree_Query(candidate.compound.tree, local, B3_DEFAULT_MASK_BITS, false,
                    COMPOUND_PAIR_QUERY_CALLBACK, context);
        } else {
            considerPair(world, context.pairs, shapeIndex, context.queryShape, 0);
        }
        return true;
    }

    private static boolean queryCompoundPairCallback(int proxyId, long userData, Object value) {
        PairQueryContext context = (PairQueryContext) value;
        considerPair(context.world, context.pairs, context.compoundShape, context.queryShape, (int) userData);
        return true;
    }

    private static void considerPair(WorldSlot world, java.util.ArrayList<int[]> pairs, int shapeIndex,
            int queryShape, int childIndex) {
        if (b3ContainsKey(world.broadPhase.pairSet, b3ShapePairKey(shapeIndex, queryShape, childIndex))) {
            return;
        }
        ShapeSlot a = world.shapes.get(shapeIndex);
        ShapeSlot b = world.shapes.get(queryShape);
        if (a.bodyIndex == b.bodyIndex || a.sensor || b.sensor || !shouldShapesCollide(a.filter, b.filter)
                || bodiesConnectedNoCollide(world, a.bodyIndex, b.bodyIndex)) {
            return;
        }
        BodySlot ba = world.bodies.get(a.bodyIndex);
        BodySlot bb = world.bodies.get(b.bodyIndex);
        if (ba.type != b3_dynamicBody && bb.type != b3_dynamicBody) {
            return;
        }
        if ((a.enableCustomFiltering || b.enableCustomFiltering) && world.customFilterCallback != null) {
            b3ShapeId idA = new b3ShapeId(a.index + 1, world.index, a.generation);
            b3ShapeId idB = new b3ShapeId(b.index + 1, world.index, b.generation);
            if (!world.customFilterCallback.invoke(idA, idB, world.customFilterContext)) {
                return;
            }
        }
        pairs.add(0, new int[] { shapeIndex, queryShape, childIndex });
    }

    private static boolean shouldShapesCollide(b3Filter a, b3Filter b) {
        if (a.groupIndex == b.groupIndex && a.groupIndex != 0) {
            return a.groupIndex > 0;
        }
        return (a.maskBits & b.categoryBits) != 0 && (a.categoryBits & b.maskBits) != 0;
    }

    private static void createContact(WorldSlot world, int ai, int bi, int child) {
        ShapeSlot a = world.shapes.get(ai);
        ShapeSlot b = world.shapes.get(bi);
        if (!contactSupported(a.type, b.type)) {
            return;
        }
        if (!contactPrimary(a.type, b.type)) {
            int t = ai;
            ai = bi;
            bi = t;
            a = world.shapes.get(ai);
            b = world.shapes.get(bi);
        }
        int index = b3AllocId(world.contactIdPool);
        ContactSlot old = index < world.contacts.size() ? world.contacts.get(index) : null;
        long generation = old == null ? 1 : (old.generation + 1) & 0xffffffffL;
        ContactSlot c = new ContactSlot(index, generation, world.index, ai, bi, child);
        c.enableContactEvents = a.enableContactEvents || b.enableContactEvents;
        float radiusA = a.type == b3_sphereShape ? a.sphere.radius
                : a.type == b3_capsuleShape ? a.capsule.radius : 0.0f;
        float radiusB = b.type == b3_sphereShape ? b.sphere.radius
                : b.type == b3_capsuleShape ? b.capsule.radius : 0.0f;
        c.rollingResistance = b3MaxFloat(a.materials[0].rollingResistance, b.materials[0].rollingResistance)
                * b3MaxFloat(radiusA, radiusB);
        if (index == world.contacts.size()) {
            world.contacts.add(c);
        } else {
            world.contacts.set(index, c);
        }
        world.bodies.get(a.bodyIndex).contactIndices.add(0, index);
        world.bodies.get(b.bodyIndex).contactIndices.add(0, index);
        b3AddKey(world.broadPhase.pairSet, b3ShapePairKey(ai, bi, child));
    }

    private static boolean contactSupported(int a, int b) {
        if (a == b3_compoundShape && isConvexType(b) || b == b3_compoundShape && isConvexType(a)) {
            return true;
        }
        if ((a == b3_meshShape || a == b3_heightShape) && isConvexType(b)) {
            return true;
        }
        if ((b == b3_meshShape || b == b3_heightShape) && isConvexType(a)) {
            return true;
        }
        return (a == b && (a == b3_sphereShape || a == b3_capsuleShape || a == b3_hullShape))
                || (a == b3_capsuleShape && b == b3_sphereShape)
                || (a == b3_sphereShape && b == b3_capsuleShape)
                || (a == b3_hullShape && (b == b3_sphereShape || b == b3_capsuleShape))
                || (b == b3_hullShape && (a == b3_sphereShape || a == b3_capsuleShape));
    }

    private static boolean isConvexType(int type) {
        return type == b3_sphereShape || type == b3_capsuleShape || type == b3_hullShape;
    }

    private static boolean contactPrimary(int a, int b) {
        if (a == b3_compoundShape) {
            return true;
        }
        if (b == b3_compoundShape) {
            return false;
        }
        if (a == b3_meshShape || a == b3_heightShape) {
            return true;
        }
        if (b == b3_meshShape || b == b3_heightShape) {
            return false;
        }
        if (a == b) {
            return true;
        }
        if (a == b3_capsuleShape && b == b3_sphereShape) {
            return true;
        }
        if (a == b3_hullShape && (b == b3_sphereShape || b == b3_capsuleShape)) {
            return true;
        }
        return false;
    }

    private static void destroyContact(WorldSlot world, int index) {
        destroyContact(world, index, false);
    }

    private static void destroyContact(WorldSlot world, int index, boolean wakeBodies) {
        if (index < 0 || index >= world.contacts.size()) {
            return;
        }
        ContactSlot c = world.contacts.get(index);
        if (c == null || !c.alive) {
            return;
        }
        ShapeSlot a = world.shapes.get(c.shapeA);
        ShapeSlot b = world.shapes.get(c.shapeB);
        boolean wasTouching = c.touching;
        if (c.touching) {
            unlinkContact(world, c);
        }
        if (c.touching && c.enableContactEvents) {
            world.contactEndEvents.add(contactEnd(world, c, a, b));
        }
        b3RemoveKey(world.broadPhase.pairSet, b3ShapePairKey(c.shapeA, c.shapeB, c.childIndex));
        world.bodies.get(a.bodyIndex).contactIndices.remove(Integer.valueOf(index));
        world.bodies.get(b.bodyIndex).contactIndices.remove(Integer.valueOf(index));
        c.alive = false;
        c.touching = false;
        c.graphColor = B3_NULL_INDEX;
        c.manifolds = null;
        c.meshTriangles = null;
        c.meshCaches.clear();
        b3FreeId(world.contactIdPool, index);
        if (wakeBodies && wasTouching) {
            BodySlot ba = world.bodies.get(a.bodyIndex);
            BodySlot bb = world.bodies.get(b.bodyIndex);
            if (ba.enabled && ba.type != b3_staticBody && !ba.awake) {
                wakeConnected(world, ba);
            }
            if (bb.enabled && bb.type != b3_staticBody && !bb.awake) {
                wakeConnected(world, bb);
            }
        }
    }

    private static ContactSlot getContactUnsafe(b3ContactId id) {
        if (id == null || id.world0 < 0 || id.world0 >= WORLDS.capacity() || id.index1 < 1) {
            return null;
        }
        WorldSlot w = WORLDS.get(id.world0);
        if (w == null) {
            return null;
        }
        int i = id.index1 - 1;
        if (i >= w.contacts.size()) {
            return null;
        }
        ContactSlot c = w.contacts.get(i);
        return c != null && c.alive && c.generation == (id.generation & 0xffffffffL) ? c : null;
    }

    private static ContactSlot requireContact(b3ContactId id) {
        ContactSlot c = getContactUnsafe(id);
        if (c == null) {
            throw new IllegalArgumentException("Invalid b3ContactId");
        }
        return c;
    }

    private static void updateContacts(WorldSlot world) {
        beginContacts(world, false);
        endContacts(world);
    }

    private static void beginContacts(WorldSlot world, boolean deferRecycledUpdate) {
        world.recycledContactCount = 0;
        java.util.ArrayList<ContactUpdateResult> results = world.contactUpdateResults;
        results.clear();
        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive) {
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            // Freeze the awake contact list before callbacks can wake other islands.
            // Sleeping manifolds must retain their last separation until the next awake collide stage.
            if (!(bodyA.enabled && bodyA.type != b3_staticBody && bodyA.awake)
                    && !(bodyB.enabled && bodyB.type != b3_staticBody && bodyB.awake)) {
                continue;
            }
            ContactUpdateResult result = contact.updateResult;
            result.reset(contact.touching);
            contact.graphTransitionWasTouching = contact.touching;
            contact.graphTransitionPending = true;
            results.add(result);
        }
        if (results.isEmpty()) {
            return;
        }

        parallelFor(world, results.size(), 20, (int start, int end, int workerIndex, Object context) -> {
            SolverScratch scratch = SOLVER_SCRATCH.get();
            for (int resultIndex = start; resultIndex < end; ++resultIndex) {
                ContactUpdateResult result = results.get(resultIndex);
                ContactSlot contact = result.contact;
                ShapeSlot shapeA = world.shapes.get(contact.shapeA);
                ShapeSlot shapeB = world.shapes.get(contact.shapeB);
                result.shapeA = shapeA;
                result.shapeB = shapeB;
                if (!b3AABB_Overlaps(shapeA.fatAabb, shapeB.fatAabb)) {
                    result.disjoint = true;
                    continue;
                }
                BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
                BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
                result.bodyA = bodyA;
                result.bodyB = bodyB;
                b3WorldTransform transformA = scratch.worldTransformA;
                b3WorldTransform transformB = scratch.worldTransformB;
                setWorldTransform(transformA, bodyA);
                setWorldTransform(transformB, bodyB);
                contact.recycleHint = false;
                contact.deferredSeparation = false;
                if (tryRecycleContact(world, contact, shapeA, shapeB, bodyA, transformA, bodyB, transformB,
                        result.wasTouching, scratch)) {
                    contact.recycleHint = world.revised;
                    if (contact.manifolds != null && contact.manifolds.length > 0) {
                        if (deferRecycledUpdate && contact.touching) {
                            contact.deferredSeparation = true;
                        } else {
                            updateRecycledManifolds(world, contact, bodyA, bodyB, scratch);
                        }
                    }
                    result.recycled = true;
                    continue;
                }

                copyQuatInto(contact.cachedRotationA, bodyA.rotation);
                copyQuatInto(contact.cachedRotationB, bodyB.rotation);
                b3Transform relativePose = scratch.relativePose;
                invMulWorldTransformsInto(relativePose, transformA, transformB, scratch);
                contact.cachedRelativePose.p.set(relativePose.p);
                copyQuatInto(contact.cachedRelativePose.q, relativePose.q);
                contact.relativeTransformValid = true;
                computeContactManifold(world, contact, shapeA, shapeB, transformA, transformB, relativePose);
                if (contact.manifolds != null) {
                    b3Vec3 centerA = scratch.centerA;
                    b3Vec3 centerB = scratch.centerB;
                    rotateInto(centerA, transformA.q, bodyA.localCenter, scratch);
                    rotateInto(centerB, transformB.q, bodyB.localCenter, scratch);
                    for (b3Manifold manifold : contact.manifolds) {
                        for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                            b3ManifoldPoint point = manifold.points[pointIndex];
                            point.anchorA.set(point.anchorA.x - centerA.x, point.anchorA.y - centerA.y,
                                    point.anchorA.z - centerA.z);
                            point.anchorB.set(point.anchorB.x - centerB.x, point.anchorB.y - centerB.y,
                                    point.anchorB.z - centerB.z);
                            point.baseSeparation = point.separation;
                        }
                    }
                }
            }
        }, null, "collide");
    }

    private static void endContacts(WorldSlot world) {
        java.util.ArrayList<ContactUpdateResult> results = world.contactUpdateResults;
        if (world.revised && !results.isEmpty()) {
            java.util.Arrays.fill(world.manifoldCounts, 0);
            world.satCalls = 0;
            world.satHits = 0;
        }

        for (ContactUpdateResult result : results) {
            ContactSlot contact = result.contact;
            if (result.disjoint) {
                contact.graphTransitionPending = false;
                destroyContact(world, contact.index);
                continue;
            }
            if (world.revised) {
                int count = contact.manifolds == null ? 0 : contact.manifolds.length;
                if (count > 0) {
                    ++world.manifoldCounts[Math.min(count, B3.B3_MAX_MANIFOLDS) - 1];
                }
                if (world.stagedStep != null && world.stagedStep.dt > 0) {
                    world.satCalls += result.satCalls;
                    world.satHits += result.satHits;
                }
            }
            if (result.recycled) {
                world.recycledContactCount++;
                contact.graphTransitionPending = false;
                continue;
            }
            if (!result.wasTouching && contact.touching) {
                linkContact(world, contact);
            } else if (result.wasTouching && !contact.touching) {
                unlinkContact(world, contact);
            }
            if (contact.touching &&
                    ((result.bodyA.type != b3_staticBody && result.bodyA.awake) ||
                            (result.bodyB.type != b3_staticBody && result.bodyB.awake))) {
                if (result.bodyA.type != b3_staticBody && !result.bodyA.awake) {
                    wakeConnected(world, result.bodyA);
                }
                if (result.bodyB.type != b3_staticBody && !result.bodyB.awake) {
                    wakeConnected(world, result.bodyB);
                }
            }
            if (contact.enableContactEvents && !result.wasTouching && contact.touching) {
                world.contactBeginEvents.add(contactBegin(world, contact, result.shapeA, result.shapeB));
            } else if (contact.enableContactEvents && result.wasTouching && !contact.touching) {
                world.contactEndEvents.add(contactEnd(world, contact, result.shapeA, result.shapeB));
            }
            contact.graphTransitionPending = false;
        }
    }

    private static boolean tryRecycleContact(WorldSlot world, ContactSlot contact, ShapeSlot shapeA,
            ShapeSlot shapeB,
            BodySlot bodyA, b3WorldTransform transformA,
            BodySlot bodyB, b3WorldTransform transformB,
            boolean wasTouching, SolverScratch recycleScratch) {
        if (world.contactRecycleDistance <= 0.0f || !contact.relativeTransformValid ||
                !bodyA.contactRecycling || !bodyB.contactRecycling ||
                !shapeA.enableSpeculativeContact || !shapeB.enableSpeculativeContact) {
            return false;
        }
        boolean meshContact = shapeA.type == b3_meshShape || shapeA.type == b3_heightShape;
        if (shapeA.type == b3_compoundShape) {
            b3ChildShape child = b3GetCompoundChild(shapeA.compound, contact.childIndex);
            meshContact = child.type == b3_meshShape;
        }
        boolean fast = (bodyA.simTransientFlags & B3_IS_FAST) != 0
                || (bodyB.simTransientFlags & B3_IS_FAST) != 0;
        if (fast && (world.currentCrossSeeds != null || meshContact)) {
            return false;
        }

        float recycleTolerance = wasTouching ? world.contactRecycleDistance
                : b3MinFloat(world.contactRecycleDistance, 4.0f * B3_LINEAR_SLOP());
        float angleA = b3DotQuat(transformA.q, contact.cachedRotationA);
        float angleB = b3DotQuat(transformB.q, contact.cachedRotationB);
        float angularDistance = b3MinFloat(angleA * angleA, angleB * angleB);
        b3Transform relativePose = recycleScratch.relativePose;
        recycleScratch.relativeDelta.set(transformB.p.x - transformA.p.x,
                transformB.p.y - transformA.p.y, transformB.p.z - transformA.p.z);
        invRotateInto(relativePose.p, transformA.q, recycleScratch.relativeDelta, recycleScratch);
        invMulQuatInto(relativePose.q, transformA.q, transformB.q, recycleScratch);
        float relativeDx = contact.cachedRelativePose.p.x - relativePose.p.x;
        float relativeDy = contact.cachedRelativePose.p.y - relativePose.p.y;
        float relativeDz = contact.cachedRelativePose.p.z - relativePose.p.z;
        float distSquared = relativeDx * relativeDx + relativeDy * relativeDy + relativeDz * relativeDz;
        if (angularDistance <= 0.99240388f || distSquared >= recycleTolerance * recycleTolerance) {
            return false;
        }
        float distance = (float) Math.sqrt(distSquared);
        float slack = recycleTolerance - distance;
        b3Vec3 maxExtentA = bodyA.type == b3_staticBody ? SOLVER_ZERO : bodyA.maxExtent;
        b3Vec3 maxExtentB = bodyB.type == b3_staticBody ? SOLVER_ZERO : bodyB.maxExtent;
        b3Vec3 maxExtent = recycleScratch.maxExtent;
        maxExtent.set(b3MaxFloat(maxExtentA.x, maxExtentB.x), b3MaxFloat(maxExtentA.y, maxExtentB.y),
                b3MaxFloat(maxExtentA.z, maxExtentB.z));
        b3Quat relativeRotation = recycleScratch.relativeRotation;
        invMulQuatInto(relativeRotation, contact.cachedRelativePose.q, relativePose.q, recycleScratch);
        float absX = b3AbsFloat(relativeRotation.v.x);
        float absY = b3AbsFloat(relativeRotation.v.y);
        float absZ = b3AbsFloat(relativeRotation.v.z);
        float arcX = absY * maxExtent.z + absZ * maxExtent.y;
        float arcY = absZ * maxExtent.x + absX * maxExtent.z;
        float arcZ = absX * maxExtent.y + absY * maxExtent.x;
        if (4.0f * (arcX * arcX + arcY * arcY + arcZ * arcZ) >= slack * slack) {
            return false;
        }

        return true;
    }

    private static void updateRecycledManifolds(WorldSlot world, ContactSlot contact, BodySlot bodyA,
            BodySlot bodyB, SolverScratch recycleScratch) {
        b3Quat deltaA = recycleScratch.deltaA;
        b3Quat deltaB = recycleScratch.deltaB;
        recycleScratch.conjugate.v.set(-contact.cachedRotationA.v.x,
                -contact.cachedRotationA.v.y, -contact.cachedRotationA.v.z);
        recycleScratch.conjugate.s = contact.cachedRotationA.s;
        mulQuatInto(deltaA, bodyA.rotation, recycleScratch.conjugate, recycleScratch);
        recycleScratch.conjugate.v.set(-contact.cachedRotationB.v.x,
                -contact.cachedRotationB.v.y, -contact.cachedRotationB.v.z);
        recycleScratch.conjugate.s = contact.cachedRotationB.s;
        mulQuatInto(deltaB, bodyB.rotation, recycleScratch.conjugate, recycleScratch);
        b3Matrix3 matrixA = recycleScratch.recycleMatrixA;
        b3Matrix3 matrixB = recycleScratch.recycleMatrixB;
        makeMatrixFromQuatInto(matrixA, deltaA);
        makeMatrixFromQuatInto(matrixB, deltaB);
        b3Vec3 deltaCenter = recycleScratch.deltaCenter;
        deltaCenter.set(bodyB.worldCenter.x - bodyA.worldCenter.x,
                bodyB.worldCenter.y - bodyA.worldCenter.y, bodyB.worldCenter.z - bodyA.worldCenter.z);
        for (b3Manifold manifold : contact.manifolds) {
            for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                b3ManifoldPoint point = manifold.points[pointIndex];
                b3Vec3 rA = recycleScratch.recycleRA;
                b3Vec3 rB = recycleScratch.recycleRB;
                mulMatrixVectorInto(rA, matrixA, point.anchorA);
                mulMatrixVectorInto(rB, matrixB, point.anchorB);
                float dpX = deltaCenter.x + (rB.x - rA.x);
                float dpY = deltaCenter.y + (rB.y - rA.y);
                float dpZ = deltaCenter.z + (rB.z - rA.z);
                point.separation = point.baseSeparation +
                        (dpX * manifold.normal.x + dpY * manifold.normal.y + dpZ * manifold.normal.z);
                if (world.currentCrossSeeds != null) {
                    point.normalVelocity = 0;
                }
                point.persisted = true;
            }
        }
    }

    private static void computeContactManifold(WorldSlot world, ContactSlot contact, ShapeSlot shapeA,
            ShapeSlot shapeB, b3WorldTransform transformA,
            b3WorldTransform transformB, b3Transform relative) {
        contact.relativeTransformValid = true;
        if (shapeA.type == b3_compoundShape) {
            computeCompoundContactManifold(world, contact, shapeA, shapeB);
            return;
        }
        if (shapeA.type == b3_meshShape || shapeA.type == b3_heightShape) {
            computeMeshContactManifolds(world, contact, shapeA, shapeB);
            return;
        }
        SolverScratch scratch = SOLVER_SCRATCH.get();
        b3LocalManifold local = scratch.localManifold;
        local.pointCount = 0;
        if (shapeA.type == b3_sphereShape) {
            b3CollideSpheres(local, 32, shapeA.sphere, shapeB.sphere, relative);
        } else if (shapeA.type == b3_capsuleShape) {
            if (shapeB.type == b3_sphereShape) {
                b3CollideCapsuleAndSphere(local, 32, shapeA.capsule, shapeB.sphere, relative);
            } else {
                b3CollideCapsules(local, 32, shapeA.capsule, shapeB.capsule, relative);
            }
        } else if (shapeB.type == b3_sphereShape) {
            b3CollideHullAndSphere(local, 32, shapeA.hull, shapeB.sphere, relative, contact.simplexCache);
        } else if (shapeB.type == b3_capsuleShape) {
            if (world.currentCrossSeeds != null) {
                B3ConvexManifold.collideCurrentHullAndCapsule(local, 32, shapeA.hull, shapeB.capsule,
                        relative, contact.simplexCache);
            } else {
                b3CollideHullAndCapsule(local, 32, shapeA.hull, shapeB.capsule, relative,
                        contact.simplexCache);
            }
        } else if (world.currentCrossSeeds != null) {
            B3ConvexManifold.collideCurrentHulls(local, 32, shapeA.hull, shapeB.hull, relative,
                    contact.satCache);
            contact.updateResult.countAxisTest(contact.satCache);
        } else {
            b3CollideHulls(local, 32, shapeA.hull, shapeB.hull, relative, contact.satCache);
        }
        if (local.pointCount == 0) {
            contact.manifolds = null;
            contact.touching = false;
            contact.enableHitEvents = false;
            return;
        }
        b3Manifold old = contact.manifolds != null && contact.manifolds.length > 0 ? contact.manifolds[0]
                : null;
        int oldPointCount = old == null ? 0 : old.pointCount;
        for (int i = 0; i < oldPointCount; ++i) {
            b3ManifoldPoint point = old.points[i];
            scratch.oldFeatureIds[i] = point.featureId;
            scratch.oldNormalImpulses[i] = point.normalImpulse;
            scratch.oldTotalNormalImpulses[i] = point.totalNormalImpulse;
            scratch.oldNormalVelocities[i] = point.normalVelocity;
        }
        b3Matrix3 matrixA = scratch.rotationMatrix;
        makeMatrixFromQuatInto(matrixA, transformA.q);
        b3Manifold manifold = old == null ? new b3Manifold() : old;
        manifold.pointCount = local.pointCount;
        mulMatrixVectorInto(manifold.normal, matrixA, local.normal);
        float offsetX = transformA.p.x - transformB.p.x;
        float offsetY = transformA.p.y - transformB.p.y;
        float offsetZ = transformA.p.z - transformB.p.z;
        for (int i = 0; i < local.pointCount; ++i) {
            b3LocalManifoldPoint source = local.points[i];
            b3ManifoldPoint target = manifold.points[i];
            mulMatrixVectorInto(target.anchorA, matrixA, source.point);
            target.anchorB.set(target.anchorA.x + offsetX, target.anchorA.y + offsetY,
                    target.anchorA.z + offsetZ);
            target.separation = source.separation;
            target.baseSeparation = 0.0f;
            target.normalImpulse = 0.0f;
            target.totalNormalImpulse = 0.0f;
            target.normalVelocity = 0.0f;
            target.featureId = b3MakeFeatureId(source.pair);
            target.triangleIndex = B3_NULL_INDEX;
            target.persisted = false;
            for (int j = 0; j < oldPointCount; ++j) {
                if (scratch.oldFeatureIds[j] == target.featureId) {
                    target.normalImpulse = scratch.oldNormalImpulses[j];
                    target.totalNormalImpulse = scratch.oldTotalNormalImpulses[j];
                    target.normalVelocity = scratch.oldNormalVelocities[j];
                    target.persisted = true;
                    break;
                }
            }
        }
        for (int i = local.pointCount; i < B3_MAX_MANIFOLD_POINTS; ++i) {
            b3ManifoldPoint point = manifold.points[i];
            point.anchorA.set(0.0f, 0.0f, 0.0f);
            point.anchorB.set(0.0f, 0.0f, 0.0f);
            point.separation = 0.0f;
            point.baseSeparation = 0.0f;
            point.normalImpulse = 0.0f;
            point.totalNormalImpulse = 0.0f;
            point.normalVelocity = 0.0f;
            point.featureId = 0;
            point.triangleIndex = 0;
            point.persisted = false;
        }
        if (world.preSolveCallback != null && (shapeA.enablePreSolveEvents || shapeB.enablePreSolveEvents)) {
            b3Pos point = b3OffsetPos(transformA.p, manifold.points[0].anchorA);
            b3ShapeId idA = new b3ShapeId(shapeA.index + 1, world.index, shapeA.generation);
            b3ShapeId idB = new b3ShapeId(shapeB.index + 1, world.index, shapeB.generation);
            if (!world.preSolveCallback.invoke(idA, idB, point, manifold.normal.copy(),
                    world.preSolveContext)) {
                contact.manifolds = null;
                contact.touching = false;
                contact.enableHitEvents = false;
                contact.relativeTransformValid = false;
                return;
            }
        }
        if (old == null) {
            contact.manifolds = new b3Manifold[] { manifold };
        } else {
            contact.manifolds[0] = manifold;
        }
        contact.touching = true;
        contact.enableHitEvents = shapeA.enableHitEvents || shapeB.enableHitEvents;
        updateContactMaterial(world, contact, shapeA, shapeB);
    }

    private static void computeCompoundContactManifold(WorldSlot world, ContactSlot contact,
            ShapeSlot compoundShape, ShapeSlot shapeB) {
        b3ChildShape child = b3GetCompoundChild(compoundShape.compound, contact.childIndex);
        if (child.type == b3_meshShape) {
            BodySlot compoundBody = world.bodies.get(compoundShape.bodyIndex);
            b3WorldTransform worldA = new b3WorldTransform(compoundBody.position, compoundBody.rotation);
            b3WorldTransform childWorld = b3MulWorldTransforms(worldA, child.transform);
            b3ShapeDef def = b3DefaultShapeDef();
            def.materials = compoundShape.materials;
            def.materialCount = compoundShape.materials.length;
            ShapeSlot meshChild = new ShapeSlot(compoundShape.index, compoundShape.generation,
                    compoundShape.worldIndex, compoundShape.bodyIndex, b3_meshShape, child.mesh, def);
            meshChild.enableHitEvents = compoundShape.enableHitEvents;
            if (world.currentCrossSeeds != null) {
                meshChild.enableSpeculativeContact = compoundShape.enableSpeculativeContact;
            }
            computeMeshContactManifolds(world, contact, meshChild, shapeB,
                    new b3Transform(childWorld.p, childWorld.q), child.materialIndices);
            if (contact.touching) {
                b3Vec3 offset = b3RotateVector(worldA.q, child.transform.p);
                for (b3Manifold manifold : contact.manifolds) {
                    for (int i = 0; i < manifold.pointCount; ++i) {
                        manifold.points[i].anchorA = b3Add(manifold.points[i].anchorA, offset);
                    }
                }
            }
            return;
        }
        BodySlot compoundBody = world.bodies.get(compoundShape.bodyIndex);
        BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
        b3WorldTransform worldA = new b3WorldTransform(compoundBody.position, compoundBody.rotation);
        b3WorldTransform worldB = new b3WorldTransform(bodyB.position, bodyB.rotation);
        b3WorldTransform childWorld = child.type == b3_hullShape
                ? b3MulWorldTransforms(worldA, child.transform)
                : worldA;
        boolean childPrimary = contactPrimary(child.type, shapeB.type);
        int typeA = childPrimary ? child.type : shapeB.type;
        int typeB = childPrimary ? shapeB.type : child.type;
        b3WorldTransform xfA = childPrimary ? childWorld : worldB;
        b3WorldTransform xfB = childPrimary ? worldB : childWorld;
        b3Transform relative = b3InvMulWorldTransforms(xfA, xfB);
        b3LocalManifold local = SOLVER_SCRATCH.get().localManifold;
        local.pointCount = 0;
        if (typeA == b3_sphereShape) {
            b3CollideSpheres(local, 32, childPrimary ? child.sphere : shapeB.sphere,
                    childPrimary ? shapeB.sphere : child.sphere, relative);
        } else if (typeA == b3_capsuleShape) {
            b3Capsule capsule = childPrimary ? child.capsule : shapeB.capsule;
            if (typeB == b3_sphereShape) {
                b3CollideCapsuleAndSphere(local, 32, capsule, childPrimary ? shapeB.sphere : child.sphere,
                        relative);
            } else {
                b3CollideCapsules(local, 32, capsule, childPrimary ? shapeB.capsule : child.capsule,
                        relative);
            }
        } else {
            b3HullData hull = childPrimary ? child.hull : shapeB.hull;
            if (typeB == b3_sphereShape) {
                b3CollideHullAndSphere(local, 32, hull, childPrimary ? shapeB.sphere : child.sphere, relative,
                        contact.simplexCache);
            } else if (typeB == b3_capsuleShape) {
                if (world.currentCrossSeeds != null) {
                    B3ConvexManifold.collideCurrentHullAndCapsule(local, 32, hull,
                            childPrimary ? shapeB.capsule : child.capsule, relative, contact.simplexCache);
                } else {
                    b3CollideHullAndCapsule(local, 32, hull, childPrimary ? shapeB.capsule : child.capsule,
                            relative, contact.simplexCache);
                }
            } else if (world.currentCrossSeeds != null) {
                B3ConvexManifold.collideCurrentHulls(local, 32, hull, childPrimary ? shapeB.hull : child.hull,
                        relative, contact.satCache);
                contact.updateResult.countAxisTest(contact.satCache);
            } else {
                b3CollideHulls(local, 32, hull, childPrimary ? shapeB.hull : child.hull, relative,
                        contact.satCache);
            }
        }
        if (local.pointCount == 0) {
            contact.manifolds = null;
            contact.touching = false;
            contact.enableHitEvents = false;
            return;
        }
        if (world.currentCrossSeeds == null) {
            if (local.normal.x == 0) {
                local.normal.x = 0;
            }
            if (local.normal.y == 0) {
                local.normal.y = 0;
            }
            if (local.normal.z == 0) {
                local.normal.z = 0;
            }
        }
        b3Matrix3 currentMatrix = world.currentCrossSeeds != null ? b3MakeMatrixFromQuat(xfA.q) : null;
        b3Manifold old = contact.manifolds != null && contact.manifolds.length > 0 ? contact.manifolds[0]
                : null;
        b3Manifold manifold = new b3Manifold();
        manifold.pointCount = local.pointCount;
        manifold.normal = currentMatrix == null ? b3RotateVector(xfA.q, local.normal)
                : b3MulMV(currentMatrix, local.normal);
        if (old != null) {
            manifold.frictionImpulse = old.frictionImpulse.copy();
            manifold.rollingImpulse = old.rollingImpulse.copy();
            manifold.twistImpulse = old.twistImpulse;
        }
        for (int i = 0; i < local.pointCount; ++i) {
            b3LocalManifoldPoint source = local.points[i];
            b3ManifoldPoint target = manifold.points[i];
            target.anchorA = currentMatrix == null ? b3RotateVector(xfA.q, source.point)
                    : b3MulMV(currentMatrix, source.point);
            target.anchorB = b3Add(target.anchorA,
                    new b3Vec3(xfA.p.x - xfB.p.x, xfA.p.y - xfB.p.y, xfA.p.z - xfB.p.z));
            target.separation = source.separation;
            target.featureId = b3MakeFeatureId(source.pair);
            target.triangleIndex = B3_NULL_INDEX;
            if (old != null) {
                for (int j = 0; j < old.pointCount; ++j) {
                    b3ManifoldPoint previous = old.points[j];
                    if (previous.featureId == target.featureId) {
                        target.normalImpulse = previous.normalImpulse;
                        target.persisted = true;
                        break;
                    }
                }
            }
        }
        if (!childPrimary) {
            manifold.normal = b3Neg(manifold.normal);
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3Vec3 swap = manifold.points[i].anchorA;
                manifold.points[i].anchorA = manifold.points[i].anchorB;
                manifold.points[i].anchorB = swap;
            }
        }
        b3Pos currentPreSolvePoint = world.currentCrossSeeds != null
                ? b3OffsetPos(xfA.p, manifold.points[0].anchorA)
                : null;
        b3Vec3 offset = b3RotateVector(worldA.q, child.transform.p);
        for (int i = 0; i < manifold.pointCount; ++i) {
            manifold.points[i].anchorA = b3Add(manifold.points[i].anchorA, offset);
        }
        b3SurfaceMaterial materialA = compoundShape.materials[child.materialIndices[0]];
        b3SurfaceMaterial materialB = shapeB.materials[0];
        b3SurfaceMaterial primaryMaterial = childPrimary ? materialA : materialB;
        b3SurfaceMaterial secondaryMaterial = childPrimary ? materialB : materialA;
        contact.friction = world.frictionCallback.invoke(primaryMaterial.friction,
                primaryMaterial.userMaterialId, secondaryMaterial.friction, secondaryMaterial.userMaterialId);
        contact.restitution = world.restitutionCallback.invoke(primaryMaterial.restitution,
                primaryMaterial.userMaterialId, secondaryMaterial.restitution,
                secondaryMaterial.userMaterialId);
        float radiusA = child.type == b3_sphereShape ? child.sphere.radius
                : child.type == b3_capsuleShape ? child.capsule.radius : .25f * child.hull.innerRadius;
        float radiusB = shapeB.type == b3_sphereShape ? shapeB.sphere.radius
                : shapeB.type == b3_capsuleShape ? shapeB.capsule.radius : .25f * shapeB.hull.innerRadius;
        contact.rollingResistance = b3MaxFloat(materialA.rollingResistance, materialB.rollingResistance)
                * b3MaxFloat(radiusA, radiusB);
        b3Vec3 childTangent = b3RotateVector(childWorld.q, materialA.tangentVelocity);
        b3Vec3 otherTangent = b3RotateVector(worldB.q, materialB.tangentVelocity);
        contact.tangentVelocity = childPrimary ? b3Sub(childTangent, otherTangent)
                : b3Sub(otherTangent, childTangent);
        if (world.preSolveCallback != null
                && (compoundShape.enablePreSolveEvents || shapeB.enablePreSolveEvents)) {
            b3Pos point = b3OffsetPos(worldA.p, manifold.points[0].anchorA);
            b3ShapeId idA = new b3ShapeId(compoundShape.index + 1, world.index, compoundShape.generation);
            b3ShapeId idB = new b3ShapeId(shapeB.index + 1, world.index, shapeB.generation);
            if (world.currentCrossSeeds != null) {
                point = currentPreSolvePoint;
                if (!childPrimary) {
                    b3ShapeId swap = idA;
                    idA = idB;
                    idB = swap;
                }
            }
            if (!world.preSolveCallback.invoke(idA, idB, point, manifold.normal.copy(),
                    world.preSolveContext)) {
                contact.manifolds = null;
                contact.touching = false;
                contact.relativeTransformValid = false;
                return;
            }
        }
        contact.manifolds = new b3Manifold[] { manifold };
        contact.touching = true;
        contact.enableHitEvents = compoundShape.enableHitEvents || shapeB.enableHitEvents;
    }

    private static void computeMeshContactManifolds(WorldSlot world, ContactSlot contact, ShapeSlot shapeA,
            ShapeSlot shapeB) {
        BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
        computeMeshContactManifolds(world, contact, shapeA, shapeB,
                new b3Transform(bodyA.position, bodyA.rotation), null);
    }

    private static void computeMeshContactManifolds(WorldSlot world, ContactSlot contact, ShapeSlot shapeA,
            ShapeSlot shapeB, b3Transform xfA, int[] materialMap) {
        BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
        b3Transform xfB = new b3Transform(bodyB.position, bodyB.rotation);
        if (!b3AABB_Contains(contact.meshQueryBounds, shapeB.aabb)) {
            contact.meshQueryBounds = expand(shapeB.aabb,
                    .05f * b3GetLengthUnitsPerMeter() + 4.0f * B3_LINEAR_SLOP());
            b3AABB localBounds = b3AABB_Transform(b3InvertTransform(xfA), contact.meshQueryBounds);
            if (contact.meshTriangles == null) {
                contact.meshTriangles = new MeshTriangleCollector();
            }
            MeshTriangleCollector triangles = contact.meshTriangles;
            triangles.count = 0;
            triangles.dynamic = world.enableDynamicMeshContacts;
            if (shapeA.type == b3_meshShape) {
                b3QueryMesh(shapeA.mesh, localBounds, triangles, null);
            } else {
                b3QueryHeightField(shapeA.heightField, localBounds, triangles, null);
            }
            java.util.Arrays.sort(triangles.indices, 0, triangles.count);
            contact.meshCaches.entrySet().removeIf(
                    (java.util.Map.Entry<Integer, B3WorldPort.TriangleContactCache> entry) -> java.util.Arrays
                            .binarySearch(triangles.indices,
                                    0, triangles.count, entry.getKey()) < 0);
            for (int i = 0; i < triangles.count; i++) {
                int index = triangles.indices[i];
                if (!contact.meshCaches.containsKey(index)) {
                    contact.meshCaches.put(index, new TriangleContactCache());
                }
            }
        }

        b3Transform aToB = b3InvMulTransforms(xfB, xfA);
        java.util.ArrayList<MeshCluster> clusters;
        if (world.enableMeshGhostFiltering) {
            clusters = B3MeshContacts.collect(shapeA.mesh, shapeA.heightField, shapeB.hull, shapeB.sphere,
                    shapeB.capsule, aToB, contact.meshCaches,
                    shapeA.enableSpeculativeContact && shapeB.enableSpeculativeContact,
                    true, (bodyB.simTransientFlags & B3_IS_FAST) != 0, B3.B3_MAX_MANIFOLDS,
                    contact.updateResult);
        } else {
            clusters = legacyMeshClusters(world, contact, shapeA, shapeB, bodyB, aToB);
        }
        if (clusters.isEmpty()) {
            contact.manifolds = null;
            contact.touching = false;
            contact.enableHitEvents = false;
            return;
        }

        b3Manifold[] old = contact.manifolds;
        b3Manifold[] newManifolds = new b3Manifold[clusters.size()];
        boolean[] consumed = old == null ? new boolean[0] : new boolean[old.length];
        b3Matrix3 matrixB = b3MakeMatrixFromQuat(xfB.q);
        b3Vec3 offsetA = new b3Vec3(xfB.p.x - xfA.p.x, xfB.p.y - xfA.p.y, xfB.p.z - xfA.p.z);
        for (int i = 0; i < clusters.size(); ++i) {
            MeshCluster cluster = clusters.get(i);
            b3Manifold manifold = new b3Manifold();
            manifold.pointCount = cluster.points.size();
            manifold.normal = b3MulMV(matrixB, cluster.manifoldNormal);
            b3Manifold matched = null;
            int matchedIndex = B3_NULL_INDEX;
            float best = .995f;
            if (old != null) {
                for (int j = 0; j < old.length; ++j) {
                    if (consumed[j]) {
                        continue;
                    }
                    float dot = b3Dot(old[j].normal, manifold.normal);
                    if (dot > best) {
                        best = dot;
                        matched = old[j];
                        matchedIndex = j;
                    }
                }
            }
            if (matchedIndex != B3_NULL_INDEX) {
                consumed[matchedIndex] = true;
            }
            if (matched != null) {
                manifold.frictionImpulse = matched.frictionImpulse.copy();
                manifold.rollingImpulse = matched.rollingImpulse.copy();
                manifold.twistImpulse = matched.twistImpulse;
            }
            for (int j = 0; j < cluster.points.size(); ++j) {
                b3LocalManifoldPoint source = cluster.points.get(j);
                b3ManifoldPoint target = manifold.points[j];
                target.anchorB = b3MulMV(matrixB, source.point);
                target.anchorA = b3Add(target.anchorB, offsetA);
                target.separation = source.separation - B3_LINEAR_SLOP();
                target.featureId = b3MakeFeatureId(source.pair);
                target.triangleIndex = source.triangleIndex;
                target.triangleFeature = source.triangleFeature;
                target.meshFlags = source.meshFlags;
                if (matched != null) {
                    for (int k = 0; k < matched.pointCount; ++k) {
                        b3ManifoldPoint previous = matched.points[k];
                        if (target.featureId == previous.featureId
                                && target.triangleIndex == previous.triangleIndex) {
                            target.normalImpulse = previous.normalImpulse;
                            target.persisted = true;
                            break;
                        }
                    }
                }
            }
            newManifolds[i] = manifold;
        }
        contact.manifolds = newManifolds;
        contact.touching = true;
        contact.enableHitEvents = shapeA.enableHitEvents || shapeB.enableHitEvents;

        b3SurfaceMaterial materialB = shapeB.materials[0];
        float friction = 0;
        float restitution = 0;
        float samples = 0;
        b3Vec3 tangentA = new b3Vec3();
        for (b3Manifold manifold : newManifolds) {
            for (int i = 0; i < manifold.pointCount; ++i) {
                int triangle = manifold.points[i].triangleIndex;
                int materialIndex = shapeA.type == b3_meshShape
                        ? (shapeA.mesh.data.materialIndices[triangle] & 255)
                        : (shapeA.heightField.materialIndices[triangle >> 1] & 255);
                if (materialMap != null) {
                    materialIndex = materialMap[b3ClampInt(materialIndex, 0, materialMap.length - 1)];
                }
                materialIndex = b3ClampInt(materialIndex, 0, shapeA.materials.length - 1);
                b3SurfaceMaterial material = shapeA.materials[materialIndex];
                friction += world.frictionCallback.invoke(material.friction, material.userMaterialId,
                        materialB.friction, materialB.userMaterialId);
                restitution += world.restitutionCallback.invoke(material.restitution, material.userMaterialId,
                        materialB.restitution, materialB.userMaterialId);
                tangentA = b3Add(tangentA, material.tangentVelocity);
                samples += 1.0f;
            }
        }
        if (samples > 0) {
            float inv = 1.0f / samples;
            contact.friction = inv * friction;
            contact.restitution = inv * restitution;
            tangentA = b3MulSV(inv, tangentA);
        }
        float radius = shapeB.type == b3_sphereShape ? shapeB.sphere.radius
                : shapeB.type == b3_capsuleShape ? shapeB.capsule.radius : shapeB.hull.innerRadius;
        contact.rollingResistance = materialB.rollingResistance * radius;
        contact.tangentVelocity = b3Sub(b3RotateVector(xfA.q, tangentA),
                b3RotateVector(xfB.q, materialB.tangentVelocity));
    }

    private static java.util.ArrayList<MeshCluster> legacyMeshClusters(WorldSlot world, ContactSlot contact,
            ShapeSlot shapeA, ShapeSlot shapeB, BodySlot bodyB, b3Transform aToB) {
        b3Matrix3 relative = b3MakeMatrixFromQuat(aToB.q);
        if (contact.meshTriangles == null) {
            contact.meshTriangles = new MeshTriangleCollector();
        }
        java.util.ArrayList<b3LocalManifold> accepted = new java.util.ArrayList<>();
        java.util.ArrayList<b3LocalManifold> tentative = new java.util.ArrayList<>();
        FoundFeatures found = new FoundFeatures();
        int manifoldSlot = 0;
        for (java.util.Map.Entry<Integer, TriangleContactCache> entry : contact.meshCaches.entrySet()) {
            int triangleIndex = entry.getKey();
            b3Triangle triangle = shapeA.type == b3_meshShape ? b3GetMeshTriangle(shapeA.mesh, triangleIndex)
                    : b3GetHeightFieldTriangle(shapeA.heightField, triangleIndex);
            b3Vec3[] v = b3Vec3.array(3);
            for (int i = 0; i < 3; ++i) {
                v[i] = b3Add(b3MulMV(relative, triangle.vertices[i]), aToB.p);
            }
            if (world.currentCrossSeeds != null && shapeB.type == b3_hullShape) {
                float margin = shapeA.enableSpeculativeContact && shapeB.enableSpeculativeContact
                        ? 4.0f * B3_LINEAR_SLOP()
                        : 0.0f;
                if (!triangleBoundsOverlap(v, shapeB.hull.aabb, margin)) {
                    entry.getValue().sat.clear();
                    continue;
                }
            }
            b3LocalManifold manifold = contact.meshTriangles.manifold(manifoldSlot++);
            manifold.triangleFlags = triangle.flags;
            TriangleContactCache cache = entry.getValue();
            if (world.currentCrossSeeds != null) {
                if (shapeB.type == b3_capsuleShape) {
                    b3CollideTriangleAndCapsule(manifold, 32, v, shapeB.capsule, cache.simplex);
                } else if (shapeB.type == b3_hullShape) {
                    // A fast hull can rotate through a cached edge axis between steps.
                    if ((bodyB.simTransientFlags & B3_IS_FAST) != 0 && cache.sat.type == b3_edgePairAxis) {
                        cache.sat.clear();
                    }
                    b3CollideTriangleAndHull(manifold, 32, v[0], v[1], v[2], triangle.flags, shapeB.hull,
                            cache.sat, shapeA.enableSpeculativeContact && shapeB.enableSpeculativeContact);
                } else {
                    b3CollideTriangleAndSphere(manifold, 32, v, shapeB.sphere);
                }
            } else if (shapeB.type == b3_capsuleShape) {
                b3CollideCapsuleAndTriangle(manifold, 32, shapeB.capsule, v, cache.simplex);
            } else if (shapeB.type == b3_hullShape) {
                b3CollideHullAndTriangle(manifold, 32, shapeB.hull, v[0], v[1], v[2], triangle.flags,
                        cache.sat, shapeA.enableSpeculativeContact && shapeB.enableSpeculativeContact);
            } else {
                b3CollideSphereAndTriangle(manifold, 32, shapeB.sphere, v);
            }
            if (manifold.pointCount == 0) {
                continue;
            }
            manifold.triangleIndex = triangleIndex;
            manifold.triangleNormal = b3Normalize(b3Cross(b3Sub(v[1], v[0]), b3Sub(v[2], v[0])));
            manifold.i1 = triangle.i1;
            manifold.i2 = triangle.i2;
            manifold.i3 = triangle.i3;
            if (manifold.feature == b3_featureTriangleFace) {
                found.addTriangle(manifold);
                accepted.add(manifold);
            } else if (manifold.feature == b3_featureHullFace) {
                float cosine = b3Dot(manifold.triangleNormal, manifold.normal);
                float separation = manifold.points[0].separation;
                for (int i = 1; i < manifold.pointCount; ++i) {
                    separation = b3MinFloat(separation, manifold.points[i].separation);
                }
                if (cosine > 0.5f || separation < -2.0f * B3_LINEAR_SLOP()) {
                    found.addTriangle(manifold);
                    accepted.add(manifold);
                } else {
                    tentative.add(manifold);
                }
            } else {
                tentative.add(manifold);
            }
        }
        if (shapeB.type == b3_sphereShape) {
            if (world.currentCrossSeeds != null) {
                sortTentativeTriangles(tentative, 0, tentative.size() - 1);
            } else {
                tentative.sort((b3LocalManifold a, b3LocalManifold b) -> Float.compare(a.squaredDistance,
                        b.squaredDistance));
            }
            for (b3LocalManifold manifold : tentative) {
                boolean e1 = found.addEdge(manifold.i1, manifold.i2);
                boolean e2 = found.addEdge(manifold.i2, manifold.i3);
                boolean e3 = found.addEdge(manifold.i3, manifold.i1);
                boolean v1 = found.addVertex(manifold.i1);
                boolean v2 = found.addVertex(manifold.i2);
                boolean v3 = found.addVertex(manifold.i3);
                boolean include = manifold.feature == b3_featureEdge1 ? e1
                        : manifold.feature == b3_featureEdge2 ? e2
                                : manifold.feature == b3_featureEdge3 ? e3
                                        : manifold.feature == b3_featureVertex1 ? v1
                                                : manifold.feature == b3_featureVertex2 ? v2
                                                        : manifold.feature == b3_featureVertex3 && v3;
                if (include) {
                    accepted.add(manifold);
                }
            }
        } else {
            for (b3LocalManifold manifold : tentative) {
                int flags = manifold.triangleFlags;
                if ((flags & b3_allFlatEdges) == b3_allFlatEdges) {
                    continue;
                }
                if ((flags & b3_flatEdge1) == b3_flatEdge1 && found.hasEdge(manifold.i1, manifold.i2)) {
                    continue;
                }
                if ((flags & b3_flatEdge2) == b3_flatEdge2 && found.hasEdge(manifold.i2, manifold.i3)) {
                    continue;
                }
                if ((flags & b3_flatEdge3) == b3_flatEdge3 && found.hasEdge(manifold.i3, manifold.i1)) {
                    continue;
                }
                accepted.add(manifold);
            }
        }
        java.util.ArrayList<MeshCluster> clusters = new java.util.ArrayList<>();
        for (b3LocalManifold manifold : accepted) {
            MeshCluster cluster = null;
            for (MeshCluster candidate : clusters) {
                if (b3Dot(candidate.manifoldNormal, manifold.normal) > 0.996f
                        && b3Dot(candidate.triangleNormal, manifold.triangleNormal) > 0.996f) {
                    cluster = candidate;
                    break;
                }
            }
            if (cluster == null) {
                cluster = new MeshCluster(manifold.normal, manifold.triangleNormal);
                clusters.add(cluster);
            }
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3LocalManifoldPoint point = new b3LocalManifoldPoint(manifold.points[i]);
                point.triangleIndex = manifold.triangleIndex;
                cluster.points.add(point);
            }
        }
        for (MeshCluster cluster : clusters) {
            cluster.points = reduceMeshPoints(cluster.points, cluster.triangleNormal, false);
        }

        return clusters;
    }

    static boolean triangleBoundsOverlap(b3Vec3[] vertices, b3AABB bounds, float margin) {
        b3Vec3 a = vertices[0];
        b3Vec3 b = vertices[1];
        b3Vec3 c = vertices[2];
        return !(b3MaxFloat(a.x, b3MaxFloat(b.x, c.x)) + margin < bounds.lowerBound.x
                || b3MinFloat(a.x, b3MinFloat(b.x, c.x)) - margin > bounds.upperBound.x
                || b3MaxFloat(a.y, b3MaxFloat(b.y, c.y)) + margin < bounds.lowerBound.y
                || b3MinFloat(a.y, b3MinFloat(b.y, c.y)) - margin > bounds.upperBound.y
                || b3MaxFloat(a.z, b3MaxFloat(b.z, c.z)) + margin < bounds.lowerBound.z
                || b3MinFloat(a.z, b3MinFloat(b.z, c.z)) - margin > bounds.upperBound.z);
    }

    // Preserve upstream's ordering of equal-distance triangles before ghost reduction.
    // Adapted from Alexey Tourbin's qsort.h; see META-INF/LICENSE-qsort.txt.
    private static void sortTentativeTriangles(java.util.ArrayList<b3LocalManifold> triangles, int left,
            int right) {
        while (right - left + 1 >= 16) {
            int middle = left + ((right - left) >> 1);
            int second = left + 1;
            if (triangles.get(middle).squaredDistance < triangles.get(second).squaredDistance) {
                if (triangles.get(right).squaredDistance < triangles.get(middle).squaredDistance) {
                    java.util.Collections.swap(triangles, second, right);
                } else {
                    java.util.Collections.swap(triangles, second, middle);
                    if (triangles.get(right).squaredDistance < triangles.get(middle).squaredDistance) {
                        java.util.Collections.swap(triangles, middle, right);
                    }
                }
            } else if (triangles.get(right).squaredDistance < triangles.get(middle).squaredDistance) {
                java.util.Collections.swap(triangles, middle, right);
                if (triangles.get(middle).squaredDistance < triangles.get(second).squaredDistance) {
                    java.util.Collections.swap(triangles, second, middle);
                }
            }
            java.util.Collections.swap(triangles, left, middle);
            int i = left + 1;
            int j = right;
            while (true) {
                do {
                    ++i;
                } while (triangles.get(i).squaredDistance < triangles.get(left).squaredDistance);
                do {
                    --j;
                } while (triangles.get(left).squaredDistance < triangles.get(j).squaredDistance);
                if (i >= j) {
                    break;
                }
                java.util.Collections.swap(triangles, i, j);
            }
            i = j + 1;
            java.util.Collections.swap(triangles, left, j);
            --j;
            if (j - left >= right - i) {
                if (i != right) {
                    sortTentativeTriangles(triangles, i, right);
                }
                right = j;
            } else {
                if (left != j) {
                    sortTentativeTriangles(triangles, left, j);
                }
                left = i;
            }
        }
        for (int i = left + 1; i <= right; ++i) {
            for (int j = i; j > left
                    && triangles.get(j).squaredDistance < triangles.get(j - 1).squaredDistance; --j) {
                java.util.Collections.swap(triangles, j, j - 1);
            }
        }
    }

    static java.util.ArrayList<b3LocalManifoldPoint> reduceMeshPoints(
            java.util.ArrayList<b3LocalManifoldPoint> points, b3Vec3 normal, boolean revised) {
        if (points.size() <= 1) {
            return points;
        }
        b3Vec3 u = b3Perp(normal);
        b3Vec3 v = b3Cross(normal, u);
        b3Vec3 origin = points.get(0).point;
        MeshPoint2D[] work = new MeshPoint2D[points.size()];
        for (int i = 0; i < work.length; ++i) {
            b3Vec3 d = b3Sub(points.get(i).point, origin);
            work[i] = new MeshPoint2D(new b3Vec2(b3Dot(d, u), b3Dot(d, v)), points.get(i).separation, i);
        }
        int count = revised && work.length > 64 ? trimInterior(work) : work.length;
        int[] selected = cullMeshPoints(work, count, revised);
        if (revised) {
            retainDeepest(selected, points, origin, u, v);
        }
        java.util.ArrayList<b3LocalManifoldPoint> result = new java.util.ArrayList<>();
        for (int index : selected) {
            result.add(points.get(index));
        }
        return result;
    }

    private static int[] cullMeshPoints(MeshPoint2D[] p, int count, boolean revised) {
        float tol = .25f * B3_LINEAR_SLOP();
        float tol2 = tol * tol;
        float separationTol = B3_LINEAR_SLOP();
        float bestScore = 0;
        float bestSeparation = Float.MAX_VALUE;
        int best1 = B3_NULL_INDEX;
        int best2 = B3_NULL_INDEX;
        if (revised && count > 256) {
            int start = 0;
            float score = 0.92106099f * p[0].p.x + 0.38941834f * p[0].p.y;
            for (int i = 1; i < count; ++i) {
                float next = 0.92106099f * p[i].p.x + 0.38941834f * p[i].p.y;
                if (betterCull(next, p[i].separation, score, p[start].separation, tol, separationTol)) {
                    start = i;
                    score = next;
                }
            }
            best1 = farthest(p, count, start, tol2, separationTol);
            best2 = farthest(p, count, best1, tol2, separationTol);
            float dx = p[best1].p.x - p[best2].p.x;
            float dy = p[best1].p.y - p[best2].p.y;
            bestScore = dx * dx + dy * dy;
        } else {
            for (int i = 0; i < count; ++i) {
                for (int j = i + 1; j < count; ++j) {
                    float dx = p[j].p.x - p[i].p.x;
                    float dy = p[j].p.y - p[i].p.y;
                    float score = dx * dx + dy * dy;
                    float separation = p[i].separation + p[j].separation;
                    if (betterCull(score, separation, bestScore, bestSeparation, tol2, separationTol)) {
                        best1 = i;
                        best2 = j;
                        bestScore = score;
                        bestSeparation = separation;
                    }
                }
            }
        }
        if (bestScore < tol2) {
            int deepest = 0;
            for (int i = 1; i < count; ++i) {
                if (p[i].separation < p[deepest].separation) {
                    deepest = i;
                }
            }
            return new int[] { p[deepest].original };
        }
        MeshPoint2D f0 = p[best1];
        MeshPoint2D f1 = p[best2];
        if (!revised) {
            p[best2] = p[count - 1];
            p[best1] = p[count - 2];
            count -= 2;
        }
        if (count == (revised ? 2 : 0)) {
            return new int[] { f0.original, f1.original };
        }
        b3Vec2 a = f0.p;
        b3Vec2 b = f1.p;
        b3Vec2 ba = new b3Vec2(b.x - a.x, b.y - a.y);
        bestScore = 0;
        bestSeparation = Float.MAX_VALUE;
        int best = B3_NULL_INDEX;
        float signedBest = 0;
        for (int i = 0; i < count; ++i) {
            if (revised && (i == best1 || i == best2)) {
                continue;
            }
            float signed = ba.x * (p[i].p.y - a.y) - ba.y * (p[i].p.x - a.x);
            float score = b3AbsFloat(signed);
            if (betterCull(score, p[i].separation, bestScore, bestSeparation, tol2, separationTol)) {
                signedBest = signed;
                bestScore = score;
                bestSeparation = p[i].separation;
                best = i;
            }
        }
        if (best == B3_NULL_INDEX) {
            return new int[] { f0.original, f1.original };
        }
        MeshPoint2D f2 = p[best];
        if (count == (revised ? 3 : 1)) {
            return new int[] { f0.original, f1.original, f2.original };
        }
        int best3 = best;
        if (!revised) {
            p[best] = p[count - 1];
            count--;
        }
        b3Vec2 c = f2.p;
        if (signedBest < 0) {
            b3Vec2 swap = b;
            b = c;
            c = swap;
            ba = new b3Vec2(b.x - a.x, b.y - a.y);
        }
        b3Vec2 cb = new b3Vec2(c.x - b.x, c.y - b.y);
        b3Vec2 ac = new b3Vec2(a.x - c.x, a.y - c.y);
        bestScore = 0;
        bestSeparation = Float.MAX_VALUE;
        best = B3_NULL_INDEX;
        for (int i = 0; i < count; ++i) {
            if (revised && (i == best1 || i == best2 || i == best3)) {
                continue;
            }
            b3Vec2 q = p[i].p;
            float u1 = (q.x - a.x) * ba.y - (q.y - a.y) * ba.x;
            float u2 = (q.x - b.x) * cb.y - (q.y - b.y) * cb.x;
            float u3 = (q.x - c.x) * ac.y - (q.y - c.y) * ac.x;
            float score = b3MaxFloat(u1, b3MaxFloat(u2, u3));
            if (betterCull(score, p[i].separation, bestScore, bestSeparation, tol2, separationTol)) {
                bestScore = score;
                bestSeparation = p[i].separation;
                best = i;
            }
        }
        if (best == B3_NULL_INDEX) {
            return new int[] { f0.original, f1.original, f2.original };
        }
        return new int[] { f0.original, f1.original, f2.original, p[best].original };
    }

    private static int trimInterior(MeshPoint2D[] points) {
        MeshPoint2D[] extremes = new MeshPoint2D[8];
        float[] best = new float[8];
        java.util.Arrays.fill(best, -Float.MAX_VALUE);
        float[] scores = new float[8];
        for (MeshPoint2D point : points) {
            b3Vec2 p = point.p;
            scores[0] = p.x;
            scores[1] = p.x + p.y;
            scores[2] = p.y;
            scores[3] = p.y - p.x;
            for (int k = 0; k < 8; ++k) {
                float score = k < 4 ? scores[k] : -scores[k - 4];
                if (score > best[k]) {
                    best[k] = score;
                    extremes[k] = point;
                }
            }
        }
        float[] offsets = new float[8];
        b3Vec2[] normals = new b3Vec2[8];
        int edges = 0;
        for (int i = 0; i < 8; ++i) {
            b3Vec2 a = extremes[i].p;
            b3Vec2 b = extremes[(i + 1) & 7].p;
            b3Vec2 n = new b3Vec2(a.y - b.y, b.x - a.x);
            float length = (float) Math.sqrt(n.x * n.x + n.y * n.y);
            if (length != 0) {
                normals[edges] = n;
                offsets[edges++] = n.x * a.x + n.y * a.y + 0.25f * B3_LINEAR_SLOP() * length;
            }
        }
        if (edges < 3) {
            return points.length;
        }
        int count = 0;
        for (MeshPoint2D point : points) {
            for (int k = 0; k < edges; k++) {
                b3Vec2 n = normals[k];
                if (n.x * point.p.x + n.y * point.p.y <= offsets[k]) {
                    points[count++] = point;
                    break;
                }
            }
        }
        return count;
    }

    private static int farthest(MeshPoint2D[] p, int count, int from, float tol, float separationTol) {
        int best = -1;
        float score = 0;
        float depth = Float.MAX_VALUE;
        for (int i = 0; i < count; ++i) {
            if (i == from) {
                continue;
            }
            float dx = p[i].p.x - p[from].p.x;
            float dy = p[i].p.y - p[from].p.y;
            float distance = dx * dx + dy * dy;
            if (betterCull(distance, p[i].separation, score, depth, tol, separationTol)) {
                best = i;
                score = distance;
                depth = p[i].separation;
            }
        }
        return best;
    }

    private static void retainDeepest(int[] selected, java.util.ArrayList<b3LocalManifoldPoint> points,
            b3Vec3 origin, b3Vec3 u, b3Vec3 v) {
        int deepest = 0;
        for (int i = 1; i < points.size(); ++i) {
            if (points.get(i).separation < points.get(deepest).separation) {
                deepest = i;
            }
        }
        float kept = Float.MAX_VALUE;
        for (int index : selected) {
            if (index == deepest) {
                return;
            }
            kept = Math.min(kept, points.get(index).separation);
        }
        float separation = points.get(deepest).separation;
        if (separation <= 0 || separation >= kept - B3_LINEAR_SLOP()) {
            return;
        }
        int replace = 0;
        float bestArea = -1;
        b3Vec2[] ring = new b3Vec2[selected.length];
        for (int candidate = 0; candidate < selected.length; candidate++) {
            for (int i = 0; i < selected.length; i++) {
                int index = i == candidate ? deepest : selected[i];
                b3Vec3 d = b3Sub(points.get(index).point, origin);
                ring[i] = new b3Vec2(b3Dot(d, u), b3Dot(d, v));
            }
            float area = 0;
            for (int i = 0; i < ring.length; i++) {
                for (int j = i + 1; j < ring.length; j++) {
                    for (int k = j + 1; k < ring.length; k++) {
                        float cross = (ring[j].x - ring[i].x) * (ring[k].y - ring[i].y)
                                - (ring[j].y - ring[i].y) * (ring[k].x - ring[i].x);
                        area = Math.max(area, Math.abs(cross));
                    }
                }
            }
            if (area > bestArea) {
                bestArea = area;
                replace = candidate;
            }
        }
        selected[replace] = deepest;
    }

    private static boolean betterCull(float score, float separation, float bestScore, float bestSeparation,
            float scoreTolerance, float separationTolerance) {
        if (score > bestScore + scoreTolerance) {
            return true;
        }
        if (score < bestScore - scoreTolerance) {
            return false;
        }
        return separation < bestSeparation - separationTolerance;
    }

    private static b3ContactBeginTouchEvent contactBegin(WorldSlot w, ContactSlot c, ShapeSlot a,
            ShapeSlot b) {
        b3ContactBeginTouchEvent e = new b3ContactBeginTouchEvent();
        e.shapeIdA = new b3ShapeId(a.index + 1, w.index, a.generation);
        e.shapeIdB = new b3ShapeId(b.index + 1, w.index, b.generation);
        e.contactId = new b3ContactId(c.index + 1, w.index, c.generation);
        return e;
    }

    private static b3ContactEndTouchEvent contactEnd(WorldSlot w, ContactSlot c, ShapeSlot a, ShapeSlot b) {
        b3ContactEndTouchEvent e = new b3ContactEndTouchEvent();
        e.shapeIdA = new b3ShapeId(a.index + 1, w.index, a.generation);
        e.shapeIdB = new b3ShapeId(b.index + 1, w.index, b.generation);
        e.contactId = new b3ContactId(c.index + 1, w.index, c.generation);
        return e;
    }

    private static void updateSensors(WorldSlot world) {
        endSensors(world, beginSensors(world));
    }

    private static java.util.List<SensorUpdateResult> beginSensors(WorldSlot world) {
        java.util.ArrayList<SensorUpdateResult> results = new java.util.ArrayList<>();
        for (ShapeSlot sensor : world.sensors) {
            results.add(new SensorUpdateResult(sensor));
        }
        parallelFor(world, results.size(), 16, (int start, int end, int workerIndex, Object context) -> {
            for (int i = start; i < end; ++i) {
                SensorUpdateResult result = results.get(i);
                ShapeSlot sensor = result.sensor;
                java.util.TreeMap<Integer, Integer> old = new java.util.TreeMap<>(sensor.sensorOverlaps);
                java.util.TreeMap<Integer, Integer> next = new java.util.TreeMap<>(
                        sensor.continuousSensorHits);
                sensor.continuousSensorHits.clear();
                BodySlot sensorBody = world.bodies.get(sensor.bodyIndex);
                if (sensorBody.enabled && sensor.enableSensorEvents) {
                    if (world.currentCrossSeeds != null) {
                        CurrentSensorQuery query = new CurrentSensorQuery(world, sensor, next);
                        for (int type = 0; type < b3_bodyTypeCount; type++) {
                            b3DynamicTree_Query(world.broadPhase.trees[type], sensor.aabb,
                                    sensor.filter.maskBits, false, query, null);
                        }
                    } else {
                        for (ShapeSlot visitor : world.shapes) {
                            if (visitor == null || !visitor.alive || visitor.index == sensor.index ||
                                    visitor.bodyIndex == sensor.bodyIndex ||
                                    bodiesConnectedNoCollide(world, sensor.bodyIndex, visitor.bodyIndex) ||
                                    !visitor.enableSensorEvents ||
                                    !shouldShapesCollide(sensor.filter, visitor.filter) ||
                                    !b3AABB_Overlaps(sensor.aabb, visitor.aabb)) {
                                continue;
                            }
                            if ((sensor.enableCustomFiltering || visitor.enableCustomFiltering) &&
                                    world.customFilterCallback != null) {
                                b3ShapeId sensorId = new b3ShapeId(sensor.index + 1, world.index,
                                        sensor.generation);
                                b3ShapeId visitorId = new b3ShapeId(visitor.index + 1, world.index,
                                        visitor.generation);
                                if (!world.customFilterCallback.invoke(sensorId, visitorId,
                                        world.customFilterContext)) {
                                    continue;
                                }
                            }
                            if (overlapSensor(world, sensor, visitor)) {
                                next.put(visitor.index, visitor.generation);
                            }
                        }
                    }
                }
                result.oldOverlaps = old;
                result.nextOverlaps = next;
            }
        }, null, "sensors");
        return results;
    }

    private static void endSensors(WorldSlot world, java.util.List<SensorUpdateResult> results) {

        for (SensorUpdateResult result : results) {
            ShapeSlot sensor = result.sensor;
            java.util.TreeMap<Integer, Integer> old = result.oldOverlaps;
            java.util.TreeMap<Integer, Integer> next = result.nextOverlaps;
            sensor.sensorPreviousOverlaps = old;
            sensor.sensorOverlaps = next;
            b3ShapeId sensorId = new b3ShapeId(sensor.index + 1, world.index, sensor.generation);
            for (java.util.Map.Entry<Integer, Integer> entry : old.entrySet()) {
                if (next.containsKey(entry.getKey()) && next.get(entry.getKey()).equals(entry.getValue())) {
                    continue;
                }
                b3SensorEndTouchEvent event = new b3SensorEndTouchEvent();
                event.sensorShapeId = sensorId;
                event.visitorShapeId = new b3ShapeId(entry.getKey() + 1, world.index, entry.getValue());
                world.sensorEndEvents.add(event);
            }
            for (java.util.Map.Entry<Integer, Integer> entry : next.entrySet()) {
                if (old.containsKey(entry.getKey()) && old.get(entry.getKey()).equals(entry.getValue())) {
                    continue;
                }
                b3SensorBeginTouchEvent event = new b3SensorBeginTouchEvent();
                event.sensorShapeId = sensorId;
                event.visitorShapeId = new b3ShapeId(entry.getKey() + 1, world.index, entry.getValue());
                world.sensorBeginEvents.add(event);
            }
        }
    }

    private static final class CurrentSensorQuery implements b3TreeQueryCallbackFcn {
        final WorldSlot world;
        final ShapeSlot sensor;
        final java.util.TreeMap<Integer, Integer> overlaps;

        CurrentSensorQuery(WorldSlot world, ShapeSlot sensor, java.util.TreeMap<Integer, Integer> overlaps) {
            this.world = world;
            this.sensor = sensor;
            this.overlaps = overlaps;
        }

        @Override
        public boolean invoke(int proxyId, long userData, Object ignored) {
            ShapeSlot visitor = world.shapes.get((int) userData);
            if (visitor.bodyIndex == sensor.bodyIndex || !isConvex(visitor) || !visitor.enableSensorEvents
                    || !shouldShapesCollide(sensor.filter, visitor.filter)) {
                return true;
            }
            if ((sensor.enableCustomFiltering || visitor.enableCustomFiltering)
                    && world.customFilterCallback != null
                    && !world.customFilterCallback.invoke(shapeId(sensor), shapeId(visitor),
                            world.customFilterContext)) {
                return true;
            }
            if (overlapSensor(world, sensor, visitor)) {
                overlaps.put(visitor.index, visitor.generation);
            }
            return true;
        }
    }

    private static boolean overlapSensor(WorldSlot w, ShapeSlot sensor, ShapeSlot visitor) {
        BodySlot sb = w.bodies.get(sensor.bodyIndex);
        BodySlot vb = w.bodies.get(visitor.bodyIndex);
        if (isConvex(visitor)) {
            b3Transform rel = b3InvMulTransforms(new b3Transform(sb.position, sb.rotation),
                    new b3Transform(vb.position, vb.rotation));
            b3ShapeProxy p = shapeProxy(visitor);
            b3Vec3[] points = new b3Vec3[p.count];
            for (int i = 0; i < p.count; ++i) {
                points[i] = b3TransformPoint(rel, p.points[i]);
            }
            return overlapShape(sensor, b3Transform_identity, new b3ShapeProxy(points, p.count, p.radius));
        }
        if (isConvex(sensor)) {
            b3Transform rel = b3InvMulTransforms(new b3Transform(vb.position, vb.rotation),
                    new b3Transform(sb.position, sb.rotation));
            b3ShapeProxy p = shapeProxy(sensor);
            b3Vec3[] points = new b3Vec3[p.count];
            for (int i = 0; i < p.count; ++i) {
                points[i] = b3TransformPoint(rel, p.points[i]);
            }
            return overlapShape(visitor, b3Transform_identity, new b3ShapeProxy(points, p.count, p.radius));
        }
        return false;
    }

    private static boolean isConvex(ShapeSlot shape) {
        return shape.type == b3_sphereShape || shape.type == b3_capsuleShape || shape.type == b3_hullShape;
    }

    private static b3ShapeProxy shapeProxy(ShapeSlot s) {
        if (s.type == b3_sphereShape) {
            return new b3ShapeProxy(new b3Vec3[] { s.sphere.center.copy() }, 1, s.sphere.radius);
        }
        if (s.type == b3_capsuleShape) {
            return new b3ShapeProxy(new b3Vec3[] { s.capsule.center1.copy(), s.capsule.center2.copy() }, 2,
                    s.capsule.radius);
        }
        if (s.type != b3_hullShape) {
            throw new IllegalArgumentException("shape is not convex");
        }
        b3Vec3[] p = new b3Vec3[s.hull.vertexCount];
        for (int i = 0; i < p.length; ++i) {
            p[i] = s.hull.points[i].copy();
        }
        return new b3ShapeProxy(p, p.length, 0);
    }

    private static boolean shouldQueryCollide(b3Filter shape, b3QueryFilter query) {
        return (shape.categoryBits & query.maskBits) != 0 && (shape.maskBits & query.categoryBits) != 0;
    }

    private static long shapeMaterialId(ShapeSlot shape, int index) {
        int safe = b3ClampInt(index, 0, shape.materials.length - 1);
        return shape.materials[safe].userMaterialId;
    }

    private static boolean overlapShape(ShapeSlot shape, b3Transform transform, b3ShapeProxy proxy) {
        if (shape.type == b3_sphereShape) {
            return b3OverlapSphere(shape.sphere, transform, proxy);
        }
        if (shape.type == b3_capsuleShape) {
            return b3OverlapCapsule(shape.capsule, transform, proxy);
        }
        if (shape.type == b3_hullShape) {
            return b3OverlapHull(shape.hull, transform, proxy);
        }
        if (shape.type == b3_meshShape) {
            return b3OverlapMesh(shape.mesh, transform, proxy);
        }
        if (shape.type == b3_heightShape) {
            return b3OverlapHeightField(shape.heightField, transform, proxy);
        }
        return b3OverlapCompound(shape.compound, transform, proxy);
    }

    private static b3CastOutput rayCastShape(ShapeSlot shape, b3Transform transform, b3RayCastInput input) {
        b3RayCastInput local = new b3RayCastInput(b3InvTransformPoint(transform, input.origin),
                b3InvRotateVector(transform.q, input.translation), input.maxFraction);
        b3CastOutput out;
        if (shape.type == b3_sphereShape) {
            out = b3RayCastSphere(shape.sphere, local);
        } else if (shape.type == b3_capsuleShape) {
            out = b3RayCastCapsule(shape.capsule, local);
        } else if (shape.type == b3_hullShape) {
            out = b3RayCastHull(shape.hull, local);
        } else if (shape.type == b3_meshShape) {
            out = b3RayCastMesh(shape.mesh, local);
        } else if (shape.type == b3_heightShape) {
            out = b3RayCastHeightField(shape.heightField, local);
        } else {
            out = b3RayCastCompound(shape.compound, local);
        }
        out.point = b3TransformPoint(transform, out.point);
        out.normal = b3RotateVector(transform.q, out.normal);
        return out;
    }

    private static b3CastOutput shapeCastShape(ShapeSlot shape, b3Transform transform,
            b3ShapeCastInput input) {
        b3Vec3[] points = new b3Vec3[input.proxy.count];
        for (int i = 0; i < points.length; ++i) {
            points[i] = b3InvTransformPoint(transform, input.proxy.points[i]);
        }
        b3ShapeCastInput local = new b3ShapeCastInput();
        local.proxy = new b3ShapeProxy(points, points.length, input.proxy.radius);
        local.translation = b3InvRotateVector(transform.q, input.translation);
        local.maxFraction = input.maxFraction;
        local.canEncroach = input.canEncroach;
        b3CastOutput out;
        if (shape.type == b3_sphereShape) {
            out = b3ShapeCastSphere(shape.sphere, local);
        } else if (shape.type == b3_capsuleShape) {
            out = b3ShapeCastCapsule(shape.capsule, local);
        } else if (shape.type == b3_hullShape) {
            out = b3ShapeCastHull(shape.hull, local);
        } else if (shape.type == b3_meshShape) {
            out = b3ShapeCastMesh(shape.mesh, local);
        } else if (shape.type == b3_heightShape) {
            out = b3ShapeCastHeightField(shape.heightField, local);
        } else {
            out = b3ShapeCastCompound(shape.compound, local);
        }
        out.point = b3TransformPoint(transform, out.point);
        out.normal = b3RotateVector(transform.q, out.normal);
        return out;
    }

    private static int collideMoverShape(b3PlaneResult[] planes, ShapeSlot shape, b3Transform transform,
            b3Capsule mover) {
        b3Capsule local = new b3Capsule(b3InvTransformPoint(transform, mover.center1),
                b3InvTransformPoint(transform, mover.center2), mover.radius);
        int count;
        if (shape.type == b3_sphereShape) {
            count = b3CollideMoverAndSphere(planes[0], shape.sphere, local);
        } else if (shape.type == b3_capsuleShape) {
            count = b3CollideMoverAndCapsule(planes[0], shape.capsule, local);
        } else if (shape.type == b3_hullShape) {
            count = b3CollideMoverAndHull(planes[0], shape.hull, local);
        } else if (shape.type == b3_meshShape) {
            count = b3CollideMoverAndMesh(planes, planes.length, shape.mesh, local);
        } else if (shape.type == b3_heightShape) {
            count = b3CollideMoverAndHeightField(planes, planes.length, shape.heightField, local);
        } else {
            count = b3CollideMoverAndCompound(planes, planes.length, shape.compound, local);
        }
        for (int i = 0; i < count; ++i) {
            planes[i].plane.normal = b3RotateVector(transform.q, planes[i].plane.normal);
            planes[i].point = b3TransformPoint(transform, planes[i].point);
            planes[i].materialIndex = b3ClampInt(planes[i].materialIndex, 0, shape.materials.length - 1);
        }
        return count;
    }

    private static void solveWorld(WorldSlot world, float dt, int subStepCount) {
        world.profilePrepareConstraints = 0.0f;
        world.profileWarmStart = 0.0f;
        world.profileSolveImpulses = 0.0f;
        world.profileRelaxImpulses = 0.0f;
        world.profileApplyRestitution = 0.0f;
        world.profileStoreImpulses = 0.0f;
        float h = dt / subStepCount;
        float invH = subStepCount / dt;
        world.lastInvH = invH;
        world.lastInvDt = 1.0f / dt;
        int bodyCapacity = world.bodies.size();
        if (world.activeSolverStates.length < bodyCapacity) {
            world.activeSolverStates = java.util.Arrays.copyOf(world.activeSolverStates, bodyCapacity);
            world.solverStatePool = java.util.Arrays.copyOf(world.solverStatePool, bodyCapacity);
        }
        SolverState[] states = world.activeSolverStates;
        java.util.Arrays.fill(states, null);
        int awakeBodyCount = 0;
        for (BodySlot body : world.bodies) {
            if (body == null || !body.alive || !body.enabled || body.type == b3_staticBody
                    || (body.type == b3_dynamicBody && !body.awake)) {
                continue;
            }
            SolverState state = world.solverStatePool[body.index];
            if (state == null) {
                state = new SolverState();
                world.solverStatePool[body.index] = state;
            }
            state.reset(body);
            // Capture before the first velocity integration, including gravity and damping.
            state.initialLinear.set(body.linearVelocity);
            state.initialAngular.set(body.angularVelocity);
            states[body.index] = state;
            ++awakeBodyCount;
        }

        if (world.currentCrossSeeds != null) {
            for (JointSlot joint : world.joints) {
                if (joint == null || !joint.alive || joint.type != b3_filterJoint) {
                    continue;
                }
                BodySlot a = world.bodies.get(joint.bodyA);
                BodySlot b = world.bodies.get(joint.bodyB);
                if (a.enabled && b.enabled && (states[a.index] != null || states[b.index] != null)) {
                    joint.preparedConstraintSoftness = makeSoft(
                            b3MinFloat(joint.constraintHertz, .25f * invH), joint.constraintDampingRatio, h);
                }
            }
        }

        if (world.stagedStep != null) {
            SolverState[] active = new SolverState[awakeBodyCount];
            int index = 0;
            for (SolverState state : states) {
                if (state != null) {
                    active[index++] = state;
                }
            }
            world.stagedStep.active = active;
        }
        float contactHertz = b3MinFloat(world.contactHertz, 0.125f * invH);
        Softness contactSoftness = makeSoft(contactHertz, world.contactDampingRatio, h);
        Softness staticSoftness = makeSoft(2.0f * contactHertz, 0.5f * world.contactDampingRatio, h);
        java.util.ArrayList<ContactSlot> contactCandidates = gatherContactCandidates(world, states,
                world.solverContactCandidates);
        java.util.ArrayList<JointSlot> jointCandidates = gatherJointCandidates(world, states,
                world.solverJointCandidates);
        SnapshotGraph snapshotGraph = canUsePersistentContactGraph(contactCandidates, jointCandidates)
                ? null
                : buildSnapshotGraph(world);
        Object splitIslandTask = startPendingIslandSplit(world);

        int workers = world.enableAdaptiveSolverWorkers && world.workerCount > 1
                ? selectSolverWorkers(world, awakeBodyCount, snapshotGraph, contactCandidates)
                : world.workerCount;
        runPersistentSolverTasks(world, workers, states, snapshotGraph, contactCandidates, jointCandidates,
                contactSoftness, staticSoftness, h, invH, dt, subStepCount);
        if (world.stagedStep != null) {
            return;
        }
        if (splitIslandTask != null) {
            world.finishTask.invoke(splitIslandTask, world.userTaskContext);
        }
        finishCurrentTreeTask(world);
        finalizeBodies(world, states, dt);
        beginBullets(world, states, dt);
        endSolve(world, states);
    }

    private static void endSolve(WorldSlot world, SolverState[] states) {
        endBullets(world, states);
        sleepReadyComponents(world, states);
        generateHitEvents(world);
        world.stepIndex++;
    }

    private static void collectJointEvents(WorldSlot world,
            java.util.List<PreparedJoint> constraints) {
        for (PreparedJoint prepared : constraints) {
            JointSlot joint = prepared.joint;
            if (joint.eventReported || joint.forceThreshold == Float.MAX_VALUE
                    && joint.torqueThreshold == Float.MAX_VALUE) {
                continue;
            }
            float force = b3Length(getJointConstraintForce(world, joint));
            float torque = b3Length(getJointConstraintTorque(world, joint));
            if (force >= joint.forceThreshold || torque >= joint.torqueThreshold) {
                b3JointEvent event = new b3JointEvent();
                event.jointId = new b3JointId(joint.index + 1, world.index, joint.generation);
                event.userData = joint.userData;
                world.jointEvents.add(event);
                joint.eventReported = true;
            }
        }
    }

    static Softness makeSoft(float hertz, float dampingRatio, float h) {
        if (hertz == 0.0f) {
            return new Softness();
        }
        float omega = 2.0f * B3_PI * hertz;
        float a1 = 2.0f * dampingRatio + h * omega;
        float a2 = h * omega * a1;
        float a3 = 1.0f / (1.0f + a2);
        return new Softness(omega / a1, a2 * a3, a3);
    }

    private static java.util.ArrayList<JointSlot> gatherJointCandidates(WorldSlot world, SolverState[] states,
            java.util.ArrayList<JointSlot> result) {
        result.clear();
        result.ensureCapacity(world.joints.size());
        for (JointSlot joint : world.joints) {
            if (joint == null || !joint.alive || joint.type == b3_filterJoint) {
                continue;
            }
            BodySlot a = world.bodies.get(joint.bodyA);
            BodySlot b = world.bodies.get(joint.bodyB);
            if (!a.enabled || !b.enabled || states[a.index] == null && states[b.index] == null) {
                continue;
            }
            result.add(joint);
        }
        return result;
    }

    private static java.util.ArrayList<PreparedJoint> prepareJoints(WorldSlot world, SolverState[] states,
            float h, Softness contactSoftness, Softness staticSoftness,
            java.util.List<JointSlot> candidates) {
        java.util.ArrayList<PreparedJoint> result = new java.util.ArrayList<>(candidates.size());
        for (JointSlot joint : candidates) {
            BodySlot a = world.bodies.get(joint.bodyA);
            BodySlot b = world.bodies.get(joint.bodyB);
            SolverState sa = states[a.index];
            SolverState sb = states[b.index];
            PreparedJoint prepared = new PreparedJoint();
            prepared.type = joint.type;
            prepared.joint = joint;
            if (joint.extension != null) {
                if (joint.type == B3.b3_motionLockJoint) {
                    B3MotionLockJoint lock = (B3MotionLockJoint) joint.extension;
                    lock.softness = makeSoft(b3MinFloat(joint.constraintHertz, 0.25f / h),
                            joint.constraintDampingRatio, h);
                } else if (joint.type == B3.b3_tireJoint) {
                    B3TireJoint tire = (B3TireJoint) joint.extension;
                    tire.contact = sa == null ? staticSoftness : contactSoftness;
                    tire.contactSpeed = world.contactSpeed;
                }
                B3JointSolver solver = joint.extension;
                solver.prepare(a, b, sa, sb, joint.localFrameA, joint.localFrameB,
                        world.enableWarmStarting, h);
                if (world.revised) {
                    solver.indexA = sa != null ? a.localIndex : B3_NULL_INDEX;
                    solver.indexB = sb != null ? b.localIndex : B3_NULL_INDEX;
                    joint.preparedInvMassA = solver.massA;
                    joint.preparedInvMassB = solver.massB;
                    if (joint.type != B3.b3_moverJoint) {
                        joint.preparedInvIA = solver.inertiaA;
                        joint.preparedInvIB = solver.inertiaB;
                    }
                    joint.preparedFixedRotation = solver.fixed;
                    joint.preparedConstraintSoftness = makeSoft(b3MinFloat(joint.constraintHertz, 0.25f / h),
                            joint.constraintDampingRatio, h);
                }
            } else if (joint.type == b3_distanceJoint) {
                prepared.distance = prepareDistanceJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_motorJoint) {
                prepared.motor = prepareMotorJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_parallelJoint) {
                prepared.parallel = prepareParallelJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_weldJoint) {
                prepared.weld = prepareWeldJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_sphericalJoint) {
                prepared.spherical = prepareSphericalJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_revoluteJoint) {
                prepared.revolute = prepareRevoluteJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_prismaticJoint) {
                prepared.prismatic = preparePrismaticJoint(world, joint, a, b, sa, sb, h);
            } else if (joint.type == b3_wheelJoint) {
                prepared.wheel = prepareWheelJoint(world, joint, a, b, sa, sb, h);
            } else {
                continue;
            }
            result.add(prepared);
        }
        return result;
    }

    private static DistanceConstraint prepareDistanceJoint(WorldSlot world, JointSlot joint, BodySlot bodyA,
            BodySlot bodyB, SolverState stateA, SolverState stateB, float h) {
        DistanceConstraint c = new DistanceConstraint();
        c.joint = joint;
        c.bodyA = bodyA;
        c.bodyB = bodyB;
        c.stateA = stateA;
        c.stateB = stateB;
        c.invMassA = bodyA.type == b3_dynamicBody ? bodyA.inverseMass : 0;
        c.invMassB = bodyB.type == b3_dynamicBody ? bodyB.inverseMass : 0;
        c.invIA = bodyA.type == b3_dynamicBody ? bodyA.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = bodyB.type == b3_dynamicBody ? bodyB.worldInverseInertia.copy() : new b3Matrix3();
        c.anchorA = b3RotateVector(bodyA.rotation, b3Sub(joint.localFrameA.p, bodyA.localCenter));
        c.anchorB = b3RotateVector(bodyB.rotation, b3Sub(joint.localFrameB.p, bodyB.localCenter));
        c.deltaCenter = b3Sub(bodyB.worldCenter, bodyA.worldCenter);
        b3Vec3 separation = b3Add(c.deltaCenter, b3Sub(c.anchorB, c.anchorA));
        b3Vec3 axis = b3Normalize(separation);
        b3Vec3 crA = b3Cross(c.anchorA, axis);
        b3Vec3 crB = b3Cross(c.anchorB, axis);
        float k = c.invMassA + c.invMassB + b3Dot(crA, b3MulMV(c.invIA, crA))
                + b3Dot(crB, b3MulMV(c.invIB, crB));
        c.axialMass = k > 0 ? 1.0f / k : 0;
        c.distanceSoftness = makeSoft(joint.hertz, joint.dampingRatio, h);
        c.constraintSoftness = makeSoft(b3MinFloat(joint.constraintHertz, 0.25f / h),
                joint.constraintDampingRatio, h);
        joint.distancePrepared = true;
        joint.preparedIndexA = bodyA.setIndex == B3_AWAKE_SET ? bodyA.localIndex : B3_NULL_INDEX;
        joint.preparedIndexB = bodyB.setIndex == B3_AWAKE_SET ? bodyB.localIndex : B3_NULL_INDEX;
        joint.preparedInvMassA = c.invMassA;
        joint.preparedInvMassB = c.invMassB;
        joint.preparedInvIA = c.invIA.copy();
        joint.preparedInvIB = c.invIB.copy();
        joint.preparedAnchorA = c.anchorA.copy();
        joint.preparedAnchorB = c.anchorB.copy();
        joint.preparedDeltaCenter = c.deltaCenter.copy();
        joint.preparedDistanceSoftness = new Softness(c.distanceSoftness.biasRate,
                c.distanceSoftness.massScale, c.distanceSoftness.impulseScale);
        joint.preparedConstraintSoftness = new Softness(c.constraintSoftness.biasRate,
                c.constraintSoftness.massScale, c.constraintSoftness.impulseScale);
        joint.preparedAxialMass = c.axialMass;
        if (!world.enableWarmStarting) {
            joint.impulse = 0.0f;
            joint.lowerImpulse = 0.0f;
            joint.upperImpulse = 0.0f;
            joint.motorImpulse = 0.0f;
        } else {
            // A disabled feature must not apply its previous impulse during warm start.
            boolean soft = joint.enableSpring && (joint.minLength < joint.maxLength || !joint.enableLimit);
            if (soft && joint.hertz <= 0.0f) {
                joint.impulse = 0.0f;
            }
            if (!soft || !joint.enableLimit) {
                joint.lowerImpulse = 0.0f;
                joint.upperImpulse = 0.0f;
            }
            if (!soft || !joint.enableMotor) {
                joint.motorImpulse = 0.0f;
            }
        }
        return c;
    }

    private static void warmStartJoints(java.util.List<PreparedJoint> constraints) {
        warmStartJoints(constraints, 0, constraints.size());
    }

    private static void warmStartJoints(java.util.List<PreparedJoint> constraints, int start, int end) {
        for (int i = start; i < end; ++i) {
            PreparedJoint p = constraints.get(i);
            if (p.joint.extension != null) {
                p.joint.extension.warmStart();
            } else if (p.type == b3_distanceJoint) {
                warmStartDistanceJoint(p.distance);
            } else if (p.type == b3_motorJoint) {
                warmStartMotorJoint(p.motor);
            } else if (p.type == b3_parallelJoint) {
                warmStartParallelJoint(p.parallel);
            } else if (p.type == b3_weldJoint) {
                warmStartWeldJoint(p.weld);
            } else if (p.type == b3_sphericalJoint) {
                warmStartSphericalJoint(p.spherical);
            } else if (p.type == b3_revoluteJoint) {
                warmStartRevoluteJoint(p.revolute);
            } else if (p.type == b3_prismaticJoint) {
                warmStartPrismaticJoint(p.prismatic);
            } else if (p.type == b3_wheelJoint) {
                warmStartWheelJoint(p.wheel);
            }
        }
    }

    private static void warmStartDistanceJoint(DistanceConstraint c) {
        JointSlot j = c.joint;
        b3Vec3 rA = b3RotateVector(c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation, c.anchorA);
        b3Vec3 rB = b3RotateVector(c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation, c.anchorB);
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 separation = b3Add(c.deltaCenter, b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)));
        b3Vec3 axis = b3Normalize(separation);
        applyDistanceImpulse(c, rA, rB,
                b3MulSV(j.impulse + j.lowerImpulse - j.upperImpulse + j.motorImpulse, axis));
    }

    private static void solveJoints(java.util.List<PreparedJoint> constraints, float h, float invH,
            boolean useBias) {
        solveJoints(constraints, 0, constraints.size(), h, invH, useBias);
    }

    private static void solveJoints(java.util.List<PreparedJoint> constraints, int start, int end, float h,
            float invH, boolean useBias) {
        for (int i = start; i < end; ++i) {
            PreparedJoint p = constraints.get(i);
            if (p.joint.extension != null) {
                p.joint.extension.solve(h, useBias);
            } else if (p.type == b3_distanceJoint) {
                solveDistanceJoint(p.distance, h, invH, useBias);
            } else if (p.type == b3_motorJoint) {
                solveMotorJoint(p.motor, h);
            } else if (p.type == b3_parallelJoint) {
                solveParallelJoint(p.parallel, h);
            } else if (p.type == b3_weldJoint) {
                solveWeldJoint(p.weld, useBias);
            } else if (p.type == b3_sphericalJoint) {
                solveSphericalJoint(p.spherical, h, invH, useBias);
            } else if (p.type == b3_revoluteJoint) {
                solveRevoluteJoint(p.revolute, h, invH, useBias);
            } else if (p.type == b3_prismaticJoint) {
                solvePrismaticJoint(p.prismatic, h, invH, useBias);
            } else if (p.type == b3_wheelJoint) {
                solveWheelJoint(p.wheel, h, invH, useBias);
            }
        }
    }

    private static boolean canUsePersistentContactGraph(
            java.util.ArrayList<ContactSlot> contacts, java.util.ArrayList<JointSlot> joints) {
        if (!joints.isEmpty()) {
            return false;
        }
        long previousOrder = Long.MIN_VALUE;
        for (int i = 0; i < contacts.size(); ++i) {
            ContactSlot contact = contacts.get(i);
            if (contact.graphColor < 0 || contact.graphColor >= B3_GRAPH_COLOR_COUNT
                    || contact.graphOrder < previousOrder) {
                return false;
            }
            previousOrder = contact.graphOrder;
        }
        return true;
    }

    private static SolverGraph buildSolverGraph(WorldSlot world, SnapshotGraph graph,
            java.util.List<ContactConstraint> contacts, java.util.List<PreparedJoint> joints) {
        SolverGraph result = world.solverGraph;
        result.reset();
        if (graph == null) {
            for (int i = 0; i < contacts.size(); ++i) {
                ContactConstraint contact = contacts.get(i);
                int color = contact.contact.graphColor;
                ShapeSlot shapeA = world.shapes.get(contact.contact.shapeA);
                ShapeSlot shapeB = world.shapes.get(contact.contact.shapeB);
                contact.wide = color < B3_GRAPH_COLOR_COUNT - 1
                        && (world.currentCrossSeeds != null || isConvex(shapeA) && isConvex(shapeB));
                result.contacts[color].add(contact);
            }
            result.seal();
            return result;
        }
        PreparedJoint[] jointById = new PreparedJoint[world.joints.size()];
        for (PreparedJoint joint : joints) {
            jointById[joint.joint.index] = joint;
        }
        ContactConstraint[] contactById = new ContactConstraint[world.contacts.size()];
        for (ContactConstraint contact : contacts) {
            contactById[contact.contact.index] = contact;
        }
        for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
            for (int jointId : graph.jointsByColor[color]) {
                PreparedJoint joint = jointById[jointId];
                if (joint != null) {
                    result.joints[color].add(joint);
                }
            }
            for (int contactId : graph.convexContactsByColor[color]) {
                ContactConstraint contact = contactById[contactId];
                if (contact != null) {
                    contact.wide = true;
                    result.contacts[color].add(contact);
                }
            }
            for (int contactId : graph.contactsByColor[color]) {
                ContactConstraint contact = contactById[contactId];
                if (contact != null) {
                    contact.wide = world.currentCrossSeeds != null && color < B3_GRAPH_COLOR_COUNT - 1;
                    result.contacts[color].add(contact);
                }
            }
        }
        result.seal();
        return result;
    }

    private static boolean isConvexContact(ContactSlot contact, ShapeSlot shapeA, ShapeSlot shapeB) {
        return isConvex(shapeB) && (isConvex(shapeA) || shapeA.type == b3_compoundShape
                && b3GetCompoundChild(shapeA.compound, contact.childIndex).type != b3_meshShape);
    }

    private static int selectSolverWorkers(WorldSlot world, int awakeBodyCount, SnapshotGraph graph,
            java.util.List<ContactSlot> contacts) {
        int[] counts = world.solverContactCounts;
        if (graph == null) {
            // Persistent graphs have contacts only. Count convex and mesh batches separately.
            java.util.Arrays.fill(counts, 0);
            for (int i = 0; i < contacts.size(); ++i) {
                ContactSlot contact = contacts.get(i);
                boolean convex = isConvexContact(contact, world.shapes.get(contact.shapeA),
                        world.shapes.get(contact.shapeB));
                ++counts[2 * contact.graphColor + (convex ? 0 : 1)];
            }
        }

        int width = SOLVER_BACKEND.wideWidth();
        int activeColors = 0;
        int constraints = 0;
        // The last color contains overflow constraints, which are always solved serially.
        for (int color = 0; color < B3_GRAPH_COLOR_COUNT - 1; ++color) {
            int convex = graph == null ? counts[2 * color] : graph.convexContactsByColor[color].size();
            int mesh = graph == null ? counts[2 * color + 1] : graph.contactsByColor[color].size();
            int joints = graph == null ? 0 : graph.jointsByColor[color].size();
            if (convex + mesh + joints > 0) {
                ++activeColors;
                constraints += joints + (convex + width - 1) / width + (mesh + width - 1) / width;
            }
        }
        return computeSolverWorkerCount(awakeBodyCount / 32, constraints / 4, activeColors,
                world.workerCount);
    }

    static int computeSolverWorkerCount(int bodyBlocks, int graphBlocks, int activeColors, int maxWorkers) {
        // Two body stages per substep and warm start, solve and relaxation per active color.
        int stages = 2 + 3 * activeColors;
        long blocks = 2L * bodyBlocks + 3L * graphBlocks;
        int workers = 1;
        while (workers < maxWorkers && workers * workers * stages < blocks) {
            ++workers;
        }
        return workers;
    }

    private static void runPersistentSolverTasks(WorldSlot world, int workerCount, SolverState[] states,
            SnapshotGraph snapshotGraph,
            java.util.ArrayList<ContactSlot> contactCandidates,
            java.util.ArrayList<JointSlot> jointCandidates,
            Softness contactSoftness, Softness staticSoftness,
            float h, float invH, float dt, int subStepCount) {
        for (int i = 0; i < workerCount; ++i) {
            if (world.contactConstraintPools[i] == null) {
                world.contactConstraintPools[i] = new ContactConstraintPool();
            }
            world.contactConstraintPools[i].reset();
        }
        if (world.solverContactResults.length != contactCandidates.size()) {
            world.solverContactResults = new ContactConstraint[contactCandidates.size()];
        }
        if (world.solverJointResults.length != jointCandidates.size()) {
            world.solverJointResults = new PreparedJoint[jointCandidates.size()];
        }
        ContactConstraint[] contactResults = world.solverContactResults;
        PreparedJoint[] jointResults = world.solverJointResults;
        world.solverStageCursor = 0;
        SolverTaskShared shared = new SolverTaskShared(world, workerCount, (SolverTaskShared coordinator) -> {
            long phaseTicks = b3GetTicks();
            runSolverStage(coordinator, contactCandidates.size(), 4,
                    (int start, int end, int workerIndex) -> {
                        int preparedCount = prepareContacts(world, states, contactSoftness, staticSoftness,
                                contactCandidates, start, end, world.contactConstraintPools[workerIndex],
                                contactResults);
                        if (preparedCount != end - start) {
                            throw new IllegalStateException("contact preparation range mismatch");
                        }
                    });
            runSolverStage(coordinator, jointCandidates.size(), 4, (int start, int end, int workerIndex) -> {
                java.util.ArrayList<PreparedJoint> range = prepareJoints(world, states, h,
                        contactSoftness, staticSoftness, jointCandidates.subList(start, end));
                if (range.size() != end - start) {
                    throw new IllegalStateException("joint preparation range mismatch");
                }
                for (int i = 0; i < range.size(); ++i) {
                    jointResults[start + i] = range.get(i);
                }
            });

            java.util.List<ContactConstraint> contactConstraints = java.util.Arrays.asList(contactResults);
            java.util.List<PreparedJoint> jointConstraints = java.util.Arrays.asList(jointResults);
            SolverGraph graph = buildSolverGraph(world, snapshotGraph, contactConstraints, jointConstraints);
            SOLVER_BACKEND.beginStep();
            boolean useBodyStore = SOLVER_BACKEND.supportsPersistentBodyStore()
                    && graph.canUsePersistentBodyStore();
            world.lastSolverUsedPersistentBodyStore = useBodyStore;
            if (useBodyStore) {
                world.solverBodyStore.begin(states);
            }
            graph.prepareContacts(SOLVER_BACKEND, world.solverBodyStore, useBodyStore);
            int wideAlignment = SOLVER_BACKEND.wideWidth();
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT - 1; ++color) {
                ContactConstraint[] colorContacts = graph.contactArrays[color];
                int directCount = 0;
                while (directCount < colorContacts.length && colorContacts[directCount].directWide) {
                    ++directCount;
                }
                if (directCount == 0) {
                    continue;
                }
                Object prepared = graph.preparedContacts[color];
                runSolverStageAligned(coordinator, directCount, wideAlignment, wideAlignment,
                        (int start, int end, int workerIndex) -> SOLVER_BACKEND.prepareContactRange(prepared,
                                start, end));
            }
            world.profilePrepareConstraints += b3GetMilliseconds(phaseTicks);
            int overflow = B3_GRAPH_COLOR_COUNT - 1;
            for (int subStep = 0; subStep < subStepCount; ++subStep) {
                runSolverStage(coordinator, states.length, 32,
                        (int start, int end, int workerIndex) -> integrateVelocitiesRange(world, states,
                                world.solverBodyStore, useBodyStore, h,
                                start, end));

                phaseTicks = b3GetTicks();
                warmStartJoints(graph.joints[overflow]);
                SOLVER_BACKEND.warmStartContacts(graph.preparedContacts[overflow], 0,
                        graph.contactArrays[overflow].length);
                for (int color = 0; color < overflow; ++color) {
                    java.util.List<PreparedJoint> joints = graph.joints[color];
                    ContactConstraint[] contacts = graph.contactArrays[color];
                    Object prepared = graph.preparedContacts[color];
                    runConstraintSolverStage(coordinator, joints, contacts,
                            (java.util.List<B3WorldPort.PreparedJoint> jointRange, int contactStart,
                                    int contactEnd) -> {
                                warmStartJoints(jointRange);
                                SOLVER_BACKEND.warmStartContacts(prepared, contactStart, contactEnd);
                            });
                }
                world.profileWarmStart += b3GetMilliseconds(phaseTicks);

                phaseTicks = b3GetTicks();
                solveJoints(graph.joints[overflow], h, invH, true);
                SOLVER_BACKEND.solveContacts(world, graph.preparedContacts[overflow], 0,
                        graph.contactArrays[overflow].length, invH, true);
                for (int color = 0; color < overflow; ++color) {
                    java.util.List<PreparedJoint> joints = graph.joints[color];
                    ContactConstraint[] contacts = graph.contactArrays[color];
                    Object prepared = graph.preparedContacts[color];
                    runConstraintSolverStage(coordinator, joints, contacts,
                            (java.util.List<B3WorldPort.PreparedJoint> jointRange, int contactStart,
                                    int contactEnd) -> {
                                solveJoints(jointRange, h, invH, true);
                                SOLVER_BACKEND.solveContacts(world, prepared, contactStart, contactEnd, invH,
                                        true);
                            });
                }
                world.profileSolveImpulses += b3GetMilliseconds(phaseTicks);

                collectJointEvents(world, jointConstraints);
                runSolverStage(coordinator, states.length, 32,
                        (int start, int end, int workerIndex) -> integratePositionsRange(world, states,
                                world.solverBodyStore, useBodyStore, h, dt,
                                start, end));

                phaseTicks = b3GetTicks();
                solveJoints(graph.joints[overflow], h, invH, false);
                SOLVER_BACKEND.solveContacts(world, graph.preparedContacts[overflow], 0,
                        graph.contactArrays[overflow].length, invH, false);
                for (int color = 0; color < overflow; ++color) {
                    java.util.List<PreparedJoint> joints = graph.joints[color];
                    ContactConstraint[] contacts = graph.contactArrays[color];
                    Object prepared = graph.preparedContacts[color];
                    runConstraintSolverStage(coordinator, joints, contacts,
                            (java.util.List<B3WorldPort.PreparedJoint> jointRange, int contactStart,
                                    int contactEnd) -> {
                                solveJoints(jointRange, h, invH, false);
                                SOLVER_BACKEND.solveContacts(world, prepared, contactStart, contactEnd, invH,
                                        false);
                            });
                }
                world.profileRelaxImpulses += b3GetMilliseconds(phaseTicks);
            }

            phaseTicks = b3GetTicks();
            int restitutionIterations = 1;
            if (world.currentCrossSeeds != null) {
                boolean anyRestitution = false;
                for (ContactSlot contact : contactCandidates) {
                    anyRestitution |= contact.restitution > 0;
                }
                restitutionIterations = anyRestitution ? world.restitutionIterations : 0;
            }
            for (int iteration = 0; iteration < restitutionIterations; ++iteration) {
                SOLVER_BACKEND.applyRestitution(world, graph.preparedContacts[overflow], 0,
                        graph.contactArrays[overflow].length);
                for (int color = 0; color < overflow; ++color) {
                    ContactConstraint[] contacts = graph.contactArrays[color];
                    Object prepared = graph.preparedContacts[color];
                    runSolverStageAligned(coordinator, contacts.length, wideAlignment, wideAlignment,
                            (int start, int end, int workerIndex) -> SOLVER_BACKEND.applyRestitution(world,
                                    prepared,
                                    start, end));
                }
            }
            world.profileApplyRestitution += b3GetMilliseconds(phaseTicks);
            phaseTicks = b3GetTicks();
            SOLVER_BACKEND.storeImpulses(graph.preparedContacts[overflow], 0,
                    graph.contactArrays[overflow].length);
            for (int color = 0; color < overflow; ++color) {
                ContactConstraint[] contacts = graph.contactArrays[color];
                Object prepared = graph.preparedContacts[color];
                runSolverStageAligned(coordinator, contacts.length, wideAlignment, wideAlignment,
                        (int start, int end, int workerIndex) -> SOLVER_BACKEND.storeImpulses(prepared, start,
                                end));
            }
            if (useBodyStore) {
                world.solverBodyStore.finish(states);
            }
            world.profileStoreImpulses += b3GetMilliseconds(phaseTicks);
        });

        if (world.stagedStep != null) {
            world.stagedStep.solver = shared;
            java.util.concurrent.atomic.AtomicInteger next = new java.util.concurrent.atomic.AtomicInteger();
            for (int i = 0; i < workerCount; i++) {
                // Any task can start first, even on a single-threaded executor.
                world.stagedStep.add(B3.b3_taskSolver, (Object context) -> {
                    int worker = next.getAndIncrement();
                    runSolverWorker(new SolverWorkerTask((SolverTaskShared) context, worker));
                }, shared);
            }
            return;
        }

        Object[] handles = new Object[workerCount];
        SolverWorkerTask main = new SolverWorkerTask(shared, 0);
        for (int i = 0; i < workerCount; ++i) {
            if (world.taskCount < B3_MAX_TASKS) {
                SolverWorkerTask task = i == 0 ? main : new SolverWorkerTask(shared, i);
                handles[i] = world.enqueueTask.invoke(B3WorldPort::runSolverWorker, task,
                        world.userTaskContext, "solve[" + i + "]");
                world.taskCount++;
            } else {
                break;
            }
        }

        runSolverWorker(main);
        for (Object handle : handles) {
            if (handle != null) {
                world.finishTask.invoke(handle, world.userTaskContext);
            }
        }
        throwSolverFailure(shared.failure.get());
    }

    private static void runConstraintSolverStage(SolverTaskShared shared,
            java.util.List<PreparedJoint> joints,
            ContactConstraint[] contacts,
            ConstraintRangeCallback callback) {
        int jointCount = joints.size();
        if (jointCount > 0) {
            runSolverStage(shared, jointCount, 4,
                    (int start, int end, int workerIndex) -> callback.invoke(joints.subList(start, end), 0,
                            0));
        }
        int wideAlignment = SOLVER_BACKEND.wideWidth();
        if (contacts.length > 0) {
            runSolverStageAligned(shared, contacts.length, wideAlignment, wideAlignment,
                    (int start, int end, int workerIndex) -> callback.invoke(
                            java.util.Collections.emptyList(), start,
                            end));
        }
    }

    private static void runSolverStageAligned(SolverTaskShared shared, int itemCount, int minRange,
            int alignment, SolverStageCallback callback) {
        if (itemCount <= 0) {
            return;
        }
        if (shared.workerCount == 1) {
            callback.invoke(0, itemCount, 0);
            return;
        }
        int maxBlockCount = 4 * shared.workerCount;
        int blockSize = itemCount <= minRange * maxBlockCount ? minRange
                : (itemCount + maxBlockCount - 1) / maxBlockCount;
        blockSize = ((blockSize + alignment - 1) / alignment) * alignment;
        int blockCount = (itemCount + blockSize - 1) / blockSize;
        SolverStageWork stage = obtainSolverStage(shared.world, itemCount, blockCount, blockSize, callback);
        executeSolverStage(shared, stage);
    }

    private static void runSolverStage(SolverTaskShared shared, int itemCount, int minRange,
            SolverStageCallback callback) {
        if (itemCount <= 0) {
            return;
        }
        if (shared.workerCount == 1) {
            callback.invoke(0, itemCount, 0);
            return;
        }
        int maxBlockCount = 4 * shared.workerCount;
        int blockSize = itemCount <= minRange * maxBlockCount ? minRange
                : (itemCount + maxBlockCount - 1) / maxBlockCount;
        int blockCount = (itemCount + blockSize - 1) / blockSize;
        SolverStageWork stage = obtainSolverStage(shared.world, itemCount, blockCount, blockSize, callback);
        executeSolverStage(shared, stage);
    }

    private static SolverStageWork obtainSolverStage(WorldSlot world, int itemCount, int blockCount,
            int blockSize, SolverStageCallback callback) {
        int cursor = world.solverStageCursor++;
        SolverStageWork stage;
        if (cursor == world.solverStagePool.size()) {
            stage = new SolverStageWork();
            world.solverStagePool.add(stage);
        } else {
            stage = world.solverStagePool.get(cursor);
        }
        stage.reset(itemCount, blockCount, blockSize, callback);
        return stage;
    }

    private static void executeSolverStage(SolverTaskShared shared, SolverStageWork stage) {
        shared.stage = stage;
        shared.stageVersion++;
        helpSolverStage(shared, stage, 0);
        while (stage.remaining.get() != 0) {
            Thread.onSpinWait();
        }
        throwSolverFailure(shared.failure.get());
    }

    private static void runSolverWorker(Object taskContext) {
        SolverWorkerTask task = (SolverWorkerTask) taskContext;
        SolverTaskShared shared = task.shared;
        if (task.workerIndex == 0) {
            if (!shared.mainClaimed.compareAndSet(false, true)) {
                return;
            }
            try {
                shared.body.invoke(shared);
            } catch (Throwable failure) {
                shared.failure.compareAndSet(null, failure);
            } finally {
                shared.done = true;
            }
            return;
        }

        int version = 0;
        while (!shared.done) {
            int nextVersion = shared.stageVersion;
            if (nextVersion == version) {
                Thread.onSpinWait();
                continue;
            }
            version = nextVersion;
            SolverStageWork stage = shared.stage;
            helpSolverStage(shared, stage, task.workerIndex);
        }
    }

    private static void helpSolverStage(SolverTaskShared shared, SolverStageWork stage, int workerIndex) {
        for (;;) {
            int block = stage.nextBlock.getAndIncrement();
            if (block >= stage.blockCount) {
                return;
            }
            try {
                if (shared.failure.get() == null) {
                    int start = block * stage.blockSize;
                    int end = b3MinInt(start + stage.blockSize, stage.itemCount);
                    stage.callback.invoke(start, end, workerIndex);
                }
            } catch (Throwable failure) {
                shared.failure.compareAndSet(null, failure);
            } finally {
                stage.remaining.decrementAndGet();
            }
        }
    }

    private static void throwSolverFailure(Throwable failure) {
        if (failure == null) {
            return;
        }
        if (failure instanceof RuntimeException) {
            throw (RuntimeException) failure;
        }
        if (failure instanceof Error) {
            throw (Error) failure;
        }
        throw new IllegalStateException("Box3D solver task failed", failure);
    }

    private static void solveDistanceJoint(DistanceConstraint c, float h, float invH, boolean useBias) {
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Vec3 rA = b3RotateVector(c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation, c.anchorA);
        b3Vec3 rB = b3RotateVector(c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation, c.anchorB);
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 separation = b3Add(c.deltaCenter, b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)));
        float length = b3Length(separation);
        b3Vec3 axis = b3Normalize(separation);
        if (j.enableSpring && (j.minLength < j.maxLength || !j.enableLimit)) {
            if (j.hertz > 0) {
                b3Vec3 vr = b3Add(b3Sub(vB, vA), b3Sub(b3Cross(wB, rB), b3Cross(wA, rA)));
                float cdot = b3Dot(axis, vr);
                float bias = c.distanceSoftness.biasRate * (length - j.length);
                float old = j.impulse;
                float impulse = -c.distanceSoftness.massScale * c.axialMass * (cdot + bias)
                        - c.distanceSoftness.impulseScale * old;
                j.impulse = b3ClampFloat(old + impulse, j.lowerSpringForce * h, j.upperSpringForce * h);
                DistanceVelocity result = applyDistanceImpulse(vA, wA, vB, wB, c, rA, rB,
                        b3MulSV(j.impulse - old, axis));
                vA = result.vA;
                wA = result.wA;
                vB = result.vB;
                wB = result.wB;
            }
            if (j.enableLimit) {
                b3Vec3 vr = b3Add(b3Sub(vB, vA), b3Sub(b3Cross(wB, rB), b3Cross(wA, rA)));
                float cdot = b3Dot(axis, vr);
                float C = length - j.minLength;
                float bias = 0;
                float massScale = 1;
                float impulseScale = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    massScale = c.constraintSoftness.massScale;
                    impulseScale = c.constraintSoftness.impulseScale;
                }
                float impulse = -massScale * c.axialMass * (cdot + bias) - impulseScale * j.lowerImpulse;
                float next = b3MaxFloat(0, j.lowerImpulse + impulse);
                impulse = next - j.lowerImpulse;
                j.lowerImpulse = next;
                DistanceVelocity lower = applyDistanceImpulse(vA, wA, vB, wB, c, rA, rB,
                        b3MulSV(impulse, axis));
                vA = lower.vA;
                wA = lower.wA;
                vB = lower.vB;
                wB = lower.wB;
                vr = b3Add(b3Sub(vA, vB), b3Sub(b3Cross(wA, rA), b3Cross(wB, rB)));
                cdot = b3Dot(axis, vr);
                C = j.maxLength - length;
                bias = 0;
                massScale = 1;
                impulseScale = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    massScale = c.constraintSoftness.massScale;
                    impulseScale = c.constraintSoftness.impulseScale;
                }
                impulse = -massScale * c.axialMass * (cdot + bias) - impulseScale * j.upperImpulse;
                next = b3MaxFloat(0, j.upperImpulse + impulse);
                impulse = next - j.upperImpulse;
                j.upperImpulse = next;
                DistanceVelocity upper = applyDistanceImpulse(vA, wA, vB, wB, c, rA, rB,
                        b3MulSV(-impulse, axis));
                vA = upper.vA;
                wA = upper.wA;
                vB = upper.vB;
                wB = upper.wB;
            }
            if (j.enableMotor) {
                b3Vec3 vr = b3Add(b3Sub(vB, vA), b3Sub(b3Cross(wB, rB), b3Cross(wA, rA)));
                float cdot = b3Dot(axis, vr);
                float old = j.motorImpulse;
                float impulse = c.axialMass * (j.motorSpeed - cdot);
                float maxImpulse = h * j.maxMotorForce;
                j.motorImpulse = b3ClampFloat(old + impulse, -maxImpulse, maxImpulse);
                DistanceVelocity motor = applyDistanceImpulse(vA, wA, vB, wB, c, rA, rB,
                        b3MulSV(j.motorImpulse - old, axis));
                vA = motor.vA;
                wA = motor.wA;
                vB = motor.vB;
                wB = motor.wB;
            }
        } else {
            b3Vec3 vr = b3Add(b3Sub(vB, vA), b3Sub(b3Cross(wB, rB), b3Cross(wA, rA)));
            float cdot = b3Dot(axis, vr);
            float C = length - j.length;
            float bias = 0;
            float massScale = 1;
            float impulseScale = 0;
            if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                massScale = c.constraintSoftness.massScale;
                impulseScale = c.constraintSoftness.impulseScale;
            }
            float impulse = -massScale * c.axialMass * (cdot + bias) - impulseScale * j.impulse;
            j.impulse += impulse;
            DistanceVelocity rigid = applyDistanceImpulse(vA, wA, vB, wB, c, rA, rB, b3MulSV(impulse, axis));
            vA = rigid.vA;
            wA = rigid.wA;
            vB = rigid.vB;
            wB = rigid.wB;
        }
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static void applyDistanceImpulse(DistanceConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 P) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulAdd(c.stateA.linearVelocity, -c.invMassA, P);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity, b3MulMV(c.invIA, b3Cross(rA, P)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, P);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity, b3MulMV(c.invIB, b3Cross(rB, P)));
        }
    }

    private static DistanceVelocity applyDistanceImpulse(b3Vec3 vA, b3Vec3 wA, b3Vec3 vB, b3Vec3 wB,
            DistanceConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 P) {
        DistanceVelocity out = new DistanceVelocity();
        out.vA = b3MulAdd(vA, -c.invMassA, P);
        out.wA = b3Sub(wA, b3MulMV(c.invIA, b3Cross(rA, P)));
        out.vB = b3MulAdd(vB, c.invMassB, P);
        out.wB = b3Add(wB, b3MulMV(c.invIB, b3Cross(rB, P)));
        return out;
    }

    private static MotorConstraint prepareMotorJoint(WorldSlot world, JointSlot joint, BodySlot bodyA,
            BodySlot bodyB, SolverState stateA, SolverState stateB, float h) {
        MotorConstraint c = new MotorConstraint();
        c.joint = joint;
        c.bodyA = bodyA;
        c.bodyB = bodyB;
        c.stateA = stateA;
        c.stateB = stateB;
        c.invMassA = bodyA.type == b3_dynamicBody ? bodyA.inverseMass : 0;
        c.invMassB = bodyB.type == b3_dynamicBody ? bodyB.inverseMass : 0;
        c.invIA = bodyA.type == b3_dynamicBody ? bodyA.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = bodyB.type == b3_dynamicBody ? bodyB.worldInverseInertia.copy() : new b3Matrix3();
        c.frameA = new b3Transform(
                b3RotateVector(bodyA.rotation, b3Sub(joint.localFrameA.p, bodyA.localCenter)),
                b3MulQuat(bodyA.rotation, joint.localFrameA.q));
        c.frameB = new b3Transform(
                b3RotateVector(bodyB.rotation, b3Sub(joint.localFrameB.p, bodyB.localCenter)),
                b3MulQuat(bodyB.rotation, joint.localFrameB.q));
        c.deltaCenter = b3Sub(bodyB.worldCenter, bodyA.worldCenter);
        c.linearSpring = makeSoft(joint.linearHertz, joint.linearDampingRatio, h);
        c.angularSpring = makeSoft(joint.angularHertz, joint.angularDampingRatio, h);
        b3Matrix3 invInertiaSum = b3AddMM(c.invIA, c.invIB);
        c.angularMass = b3InvertMatrix(invInertiaSum);
        joint.motorPrepared = true;
        joint.preparedIndexA = bodyA.setIndex == B3_AWAKE_SET ? bodyA.localIndex : B3_NULL_INDEX;
        joint.preparedIndexB = bodyB.setIndex == B3_AWAKE_SET ? bodyB.localIndex : B3_NULL_INDEX;
        joint.preparedInvMassA = c.invMassA;
        joint.preparedInvMassB = c.invMassB;
        joint.preparedInvIA = c.invIA.copy();
        joint.preparedInvIB = c.invIB.copy();
        joint.preparedConstraintSoftness = makeSoft(b3MinFloat(joint.constraintHertz, .25f / h),
                joint.constraintDampingRatio, h);
        joint.preparedFixedRotation = b3Det(invInertiaSum) < 1000f * Float.MIN_NORMAL;
        joint.preparedMotorFrameA = c.frameA.copy();
        joint.preparedMotorFrameB = c.frameB.copy();
        joint.preparedDeltaCenter = c.deltaCenter.copy();
        joint.preparedMotorLinearSoftness = new Softness(c.linearSpring.biasRate, c.linearSpring.massScale,
                c.linearSpring.impulseScale);
        joint.preparedMotorAngularSoftness = new Softness(c.angularSpring.biasRate, c.angularSpring.massScale,
                c.angularSpring.impulseScale);
        joint.preparedMotorAngularMass = c.angularMass.copy();
        boolean warm = world.enableWarmStarting;
        if (!warm || joint.maxVelocityForce <= 0.0f) {
            joint.linearVelocityImpulse.set(0, 0, 0);
        }
        if (!warm || joint.maxSpringForce <= 0.0f || joint.linearHertz <= 0.0f) {
            joint.linearSpringImpulse.set(0, 0, 0);
        }
        if (!warm || joint.preparedFixedRotation || joint.maxVelocityTorque <= 0.0f) {
            joint.angularVelocityImpulse.set(0, 0, 0);
        }
        if (!warm || joint.preparedFixedRotation || joint.maxSpringTorque <= 0.0f
                || joint.angularHertz <= 0.0f) {
            joint.angularSpringImpulse.set(0, 0, 0);
        }
        return c;
    }

    private static void warmStartMotorJoint(MotorConstraint c) {
        JointSlot j = c.joint;
        b3Quat dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 rA = b3RotateVector(dqA, c.frameA.p);
        b3Vec3 rB = b3RotateVector(dqB, c.frameB.p);
        b3Vec3 linearImpulse = b3Add(j.linearVelocityImpulse, j.linearSpringImpulse);
        b3Vec3 angularImpulse = b3Add(j.angularVelocityImpulse, j.angularSpringImpulse);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, linearImpulse);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity,
                    b3MulMV(c.invIA, b3Add(b3Cross(rA, linearImpulse), angularImpulse)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, linearImpulse);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity,
                    b3MulMV(c.invIB, b3Add(b3Cross(rB, linearImpulse), angularImpulse)));
        }
    }

    private static void solveMotorJoint(MotorConstraint c, float h) {
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Quat quatA = b3MulQuat(dqA, c.frameA.q);
        b3Quat quatB = b3MulQuat(dqB, c.frameB.q);
        if (b3DotQuat(quatA, quatB) < 0) {
            quatB = b3NegateQuat(quatB);
        }
        b3Quat relQ = b3InvMulQuat(quatA, quatB);
        if (j.maxSpringTorque > 0 && j.angularHertz > 0) {
            b3Vec3 deltaRotation = b3DeltaQuatToRotation(relQ, b3Quat_identity);
            b3Vec3 error = b3Neg(b3RotateVector(quatA, deltaRotation));
            b3Vec3 bias = b3MulSV(c.angularSpring.biasRate, error);
            b3Vec3 cdot = b3Sub(wB, wA);
            b3Vec3 old = j.angularSpringImpulse;
            b3Vec3 impulse = b3MulSub(
                    b3MulSV(-c.angularSpring.massScale, b3MulMV(c.angularMass, b3Add(cdot, bias))),
                    c.angularSpring.impulseScale, old);
            j.angularSpringImpulse = clampImpulse(b3Add(old, impulse), h * j.maxSpringTorque);
            impulse = b3Sub(j.angularSpringImpulse, old);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        if (j.maxVelocityTorque > 0) {
            b3Vec3 cdot = b3Sub(b3Sub(wB, wA), j.angularVelocityTarget);
            b3Vec3 impulse = b3Neg(b3MulMV(c.angularMass, cdot));
            b3Vec3 old = j.angularVelocityImpulse;
            j.angularVelocityImpulse = clampImpulse(b3Add(old, impulse), h * j.maxVelocityTorque);
            impulse = b3Sub(j.angularVelocityImpulse, old);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        b3Vec3 rA = b3RotateVector(dqA, c.frameA.p);
        b3Vec3 rB = b3RotateVector(dqB, c.frameB.p);
        if (j.maxSpringForce > 0 && j.linearHertz > 0) {
            b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
            b3Vec3 error = b3Add(b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)), c.deltaCenter);
            b3Vec3 bias = b3MulSV(c.linearSpring.biasRate, error);
            b3Vec3 cdot = b3Sub(b3Add(vB, b3Cross(wB, rB)), b3Add(vA, b3Cross(wA, rA)));
            b3Vec3 solution = solvePointConstraint(j, c.invMassA, c.invMassB, c.invIA, c.invIB, rA, rB,
                    b3Add(cdot, bias));
            b3Vec3 old = j.linearSpringImpulse;
            b3Vec3 impulse = b3MulSub(b3MulSV(-c.linearSpring.massScale, solution),
                    c.linearSpring.impulseScale, old);
            j.linearSpringImpulse = clampImpulse(b3Add(j.linearSpringImpulse, impulse), h * j.maxSpringForce);
            impulse = b3Sub(j.linearSpringImpulse, old);
            MotorVelocity result = applyMotorLinearImpulse(vA, wA, vB, wB, c, rA, rB, impulse);
            vA = result.vA;
            wA = result.wA;
            vB = result.vB;
            wB = result.wB;
        }
        if (j.maxVelocityForce > 0) {
            b3Vec3 cdot = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), b3Add(vA, b3Cross(wA, rA))),
                    j.linearVelocityTarget);
            b3Vec3 impulse = b3Neg(
                    solvePointConstraint(j, c.invMassA, c.invMassB, c.invIA, c.invIB, rA, rB, cdot));
            b3Vec3 old = j.linearVelocityImpulse;
            j.linearVelocityImpulse = clampImpulse(b3Add(j.linearVelocityImpulse, impulse),
                    h * j.maxVelocityForce);
            impulse = b3Sub(j.linearVelocityImpulse, old);
            MotorVelocity result = applyMotorLinearImpulse(vA, wA, vB, wB, c, rA, rB, impulse);
            vA = result.vA;
            wA = result.wA;
            vB = result.vB;
            wB = result.wB;
        }
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static b3Vec3 clampImpulse(b3Vec3 impulse, float max) {
        if (b3LengthSquared(impulse) > max * max) {
            return b3MulSV(max, b3Normalize(impulse));
        }
        return impulse;
    }

    private static MotorVelocity applyMotorLinearImpulse(b3Vec3 vA, b3Vec3 wA, b3Vec3 vB, b3Vec3 wB,
            MotorConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 impulse) {
        MotorVelocity result = new MotorVelocity();
        result.vA = b3MulSub(vA, c.invMassA, impulse);
        result.wA = b3Sub(wA, b3MulMV(c.invIA, b3Cross(rA, impulse)));
        result.vB = b3MulAdd(vB, c.invMassB, impulse);
        result.wB = b3Add(wB, b3MulMV(c.invIB, b3Cross(rB, impulse)));
        return result;
    }

    private static ParallelConstraint prepareParallelJoint(WorldSlot world, JointSlot j, BodySlot a,
            BodySlot b, SolverState sa, SolverState sb, float h) {
        ParallelConstraint c = new ParallelConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        c.fixedRotation = b3Det(b3AddMM(c.invIA, c.invIB)) < 1000.0f * Float.MIN_NORMAL;
        j.parallelQuatA = b3MulQuat(a.rotation, j.localFrameA.q);
        j.parallelQuatB = b3MulQuat(b.rotation, j.localFrameB.q);
        b3Quat qB = b3DotQuat(j.parallelQuatA, j.parallelQuatB) < 0
                ? b3NegateQuat(j.parallelQuatB)
                : j.parallelQuatB;
        b3Quat rel = b3InvMulQuat(j.parallelQuatA, qB);
        j.perpAxisX = parallelAxis(j.parallelQuatA, rel, b3Vec3_axisX);
        j.perpAxisY = parallelAxis(j.parallelQuatA, rel, b3Vec3_axisY);
        c.softness = makeSoft(j.parallelHertz, j.parallelDampingRatio, h);
        j.parallelPrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        j.preparedInvMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = makeSoft(b3MinFloat(j.constraintHertz, .25f / h),
                j.constraintDampingRatio, h);
        j.preparedFixedRotation = c.fixedRotation;
        j.preparedParallelSoftness = new Softness(c.softness.biasRate, c.softness.massScale,
                c.softness.impulseScale);
        if (!world.enableWarmStarting || c.fixedRotation || j.parallelMaxTorque <= 0.0f) {
            j.perpImpulse.set(0, 0);
        }
        return c;
    }

    static b3Vec3 parallelAxis(b3Quat qA, b3Quat rel, b3Vec3 axis) {
        return b3MulSV(.5f, b3RotateVector(qA, b3Add(b3MulSV(rel.s, axis), b3Cross(rel.v, axis))));
    }

    private static void warmStartParallelJoint(ParallelConstraint c) {
        JointSlot j = c.joint;
        b3Vec3 impulse = b3Blend2(j.perpImpulse.x, j.perpAxisX, j.perpImpulse.y, j.perpAxisY);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity, b3MulMV(c.invIA, impulse));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity, b3MulMV(c.invIB, impulse));
        }
    }

    private static void solveParallelJoint(ParallelConstraint c, float h) {
        JointSlot j = c.joint;
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Quat qA = b3MulQuat(dqA, j.parallelQuatA);
        b3Quat qB = b3MulQuat(dqB, j.parallelQuatB);
        if (b3DotQuat(qA, qB) < 0) {
            qB = b3NegateQuat(qB);
        }
        b3Quat rel = b3InvMulQuat(qA, qB);
        if (!c.fixedRotation && j.parallelMaxTorque > 0) {
            b3Vec2 error = new b3Vec2(rel.v.x, rel.v.y);
            b3Vec2 bias = new b3Vec2(c.softness.biasRate * error.x, c.softness.biasRate * error.y);
            b3Vec3 x = parallelAxis(qA, rel, b3Vec3_axisX);
            b3Vec3 y = parallelAxis(qA, rel, b3Vec3_axisY);
            j.perpAxisX = x;
            j.perpAxisY = y;
            b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
            float kxx = b3Dot(x, b3MulMV(sum, x));
            float kyy = b3Dot(y, b3MulMV(sum, y));
            float kxy = b3Dot(x, b3MulMV(sum, y));
            b3Vec3 wr = b3Sub(wB, wA);
            b3Vec2 cdot = new b3Vec2(b3Dot(wr, x), b3Dot(wr, y));
            b3Vec2 sol = b3Solve2(new b3Matrix2(new b3Vec2(kxx, kxy), new b3Vec2(kxy, kyy)),
                    new b3Vec2(cdot.x + bias.x, cdot.y + bias.y));
            b3Vec2 old = new b3Vec2(j.perpImpulse);
            b3Vec2 delta = new b3Vec2(-c.softness.massScale * sol.x - c.softness.impulseScale * old.x,
                    -c.softness.massScale * sol.y - c.softness.impulseScale * old.y);
            j.perpImpulse = new b3Vec2(old.x + delta.x, old.y + delta.y);
            float max = h * j.parallelMaxTorque;
            float length2 = j.perpImpulse.x * j.perpImpulse.x + j.perpImpulse.y * j.perpImpulse.y;
            if (length2 > max * max) {
                float scale = max / (float) Math.sqrt(length2);
                j.perpImpulse.x *= scale;
                j.perpImpulse.y *= scale;
            }
            delta = new b3Vec2(j.perpImpulse.x - old.x, j.perpImpulse.y - old.y);
            b3Vec3 impulse = b3Blend2(delta.x, x, delta.y, y);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.angularVelocity = wB;
        }
    }

    private static WeldConstraint prepareWeldJoint(WorldSlot world, JointSlot j, BodySlot a, BodySlot b,
            SolverState sa, SolverState sb, float h) {
        WeldConstraint c = new WeldConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        c.invMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        c.frameA = new b3Transform(b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter)),
                b3MulQuat(a.rotation, j.localFrameA.q));
        c.frameB = new b3Transform(b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter)),
                b3MulQuat(b.rotation, j.localFrameB.q));
        c.deltaCenter = b3Sub(b.worldCenter, a.worldCenter);
        b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
        c.fixedRotation = b3Det(sum) < 1000f * Float.MIN_NORMAL;
        c.angularMass = b3InvertMatrix(sum);
        Softness common = makeSoft(b3MinFloat(j.constraintHertz, .25f / h), j.constraintDampingRatio, h);
        c.linearSpring = j.weldLinearHertz == 0 ? common
                : makeSoft(j.weldLinearHertz, j.weldLinearDamping, h);
        c.angularSpring = j.weldAngularHertz == 0 ? common
                : makeSoft(j.weldAngularHertz, j.weldAngularDamping, h);
        j.weldPrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = c.invMassA;
        j.preparedInvMassB = c.invMassB;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = common;
        j.preparedFixedRotation = c.fixedRotation;
        j.preparedWeldLinearSoftness = new Softness(c.linearSpring.biasRate, c.linearSpring.massScale,
                c.linearSpring.impulseScale);
        j.preparedWeldAngularSoftness = new Softness(c.angularSpring.biasRate, c.angularSpring.massScale,
                c.angularSpring.impulseScale);
        j.preparedWeldFrameA = c.frameA.copy();
        j.preparedWeldFrameB = c.frameB.copy();
        j.preparedDeltaCenter = c.deltaCenter.copy();
        j.preparedWeldAngularMass = c.angularMass.copy();
        if (!world.enableWarmStarting) {
            j.weldLinearImpulse.set(0, 0, 0);
            j.weldAngularImpulse.set(0, 0, 0);
        }
        return c;
    }

    private static void warmStartWeldJoint(WeldConstraint c) {
        JointSlot j = c.joint;
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, j.weldLinearImpulse);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity,
                    b3MulMV(c.invIA, b3Add(b3Cross(rA, j.weldLinearImpulse), j.weldAngularImpulse)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, j.weldLinearImpulse);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity,
                    b3MulMV(c.invIB, b3Add(b3Cross(rB, j.weldLinearImpulse), j.weldAngularImpulse)));
        }
    }

    private static void solveWeldJoint(WeldConstraint c, boolean useBias) {
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Quat qA = b3MulQuat(da, c.frameA.q);
        b3Quat qB = b3MulQuat(db, c.frameB.q);
        if (b3DotQuat(qA, qB) < 0) {
            qB = b3NegateQuat(qB);
        }
        b3Quat rel = b3InvMulQuat(qA, qB);
        if (!c.fixedRotation) {
            b3Vec3 bias = new b3Vec3();
            float mass = 1;
            float scale = 0;
            if (useBias || j.weldAngularHertz > 0) {
                b3Vec3 error = b3Neg(b3RotateVector(qA, b3DeltaQuatToRotation(rel, b3Quat_identity)));
                bias = b3MulSV(c.angularSpring.biasRate, error);
                mass = c.angularSpring.massScale;
                scale = c.angularSpring.impulseScale;
            }
            b3Vec3 impulse = b3MulSub(b3MulSV(-mass, b3MulMV(c.angularMass, b3Add(b3Sub(wB, wA), bias))),
                    scale, j.weldAngularImpulse);
            j.weldAngularImpulse = b3Add(j.weldAngularImpulse, impulse);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 cdot = b3Sub(b3Add(vB, b3Cross(wB, rB)), b3Add(vA, b3Cross(wA, rA)));
        b3Vec3 bias = new b3Vec3();
        float mass = 1;
        float scale = 0;
        if (useBias || j.weldLinearHertz > 0) {
            b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
            b3Vec3 separation = b3Add(b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)), c.deltaCenter);
            bias = b3MulSV(c.linearSpring.biasRate, separation);
            mass = c.linearSpring.massScale;
            scale = c.linearSpring.impulseScale;
        }
        b3Vec3 impulse = b3MulSub(b3MulSV(-mass,
                solvePointConstraint(j, c.invMassA, c.invMassB, c.invIA, c.invIB, rA, rB, b3Add(cdot, bias))),
                scale, j.weldLinearImpulse);
        j.weldLinearImpulse = b3Add(j.weldLinearImpulse, impulse);
        vA = b3MulSub(vA, c.invMassA, impulse);
        wA = b3Sub(wA, b3MulMV(c.invIA, b3Cross(rA, impulse)));
        vB = b3MulAdd(vB, c.invMassB, impulse);
        wB = b3Add(wB, b3MulMV(c.invIB, b3Cross(rB, impulse)));
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static b3Vec3 solveCurrentPointConstraint(float mA, float mB, b3Matrix3 iA, b3Matrix3 iB,
            b3Vec3 rA, b3Vec3 rB, b3Vec3 rhs) {
        float axy = rA.z * iA.cy.y - rA.y * iA.cz.y;
        float axz = rA.z * iA.cy.z - rA.y * iA.cz.z;
        b3Vec3 ay = b3Sub(b3MulSV(rA.x, iA.cz), b3MulSV(rA.z, iA.cx));
        b3Vec3 az = b3Sub(b3MulSV(rA.y, iA.cx), b3MulSV(rA.x, iA.cy));

        float bxy = rB.z * iB.cy.y - rB.y * iB.cz.y;
        float bxz = rB.z * iB.cy.z - rB.y * iB.cz.z;
        b3Vec3 by = b3Sub(b3MulSV(rB.x, iB.cz), b3MulSV(rB.z, iB.cx));
        b3Vec3 bz = b3Sub(b3MulSV(rB.y, iB.cx), b3MulSV(rB.x, iB.cy));

        float m = mA + mB;
        float kxx = (axy * rA.z - axz * rA.y) + (bxy * rB.z - bxz * rB.y) + m;
        float kyy = (ay.z * rA.x - ay.x * rA.z) + (by.z * rB.x - by.x * rB.z) + m;
        float kzz = (az.x * rA.y - az.y * rA.x) + (bz.x * rB.y - bz.y * rB.x) + m;
        float kxy = (ay.y * rA.z - ay.z * rA.y) + (by.y * rB.z - by.z * rB.y);
        float kxz = (az.y * rA.z - az.z * rA.y) + (bz.y * rB.z - bz.z * rB.y);
        float kyz = (az.z * rA.x - az.x * rA.z) + (bz.z * rB.x - bz.x * rB.z);

        float cxx = kyy * kzz - kyz * kyz;
        float cyy = kxx * kzz - kxz * kxz;
        float czz = kxx * kyy - kxy * kxy;
        float cxy = kxz * kyz - kxy * kzz;
        float cxz = kxy * kyz - kyy * kxz;
        float cyz = kxy * kxz - kxx * kyz;

        float det = kxx * cxx + kxy * cxy + kxz * cxz;
        if (b3AbsFloat(det) > 1000.0f * Float.MIN_NORMAL) {
            float invDet = 1.0f / det;
            b3Vec3 b = new b3Vec3(
                    invDet * (cxx * rhs.x + cxy * rhs.y + cxz * rhs.z),
                    invDet * (cxy * rhs.x + cyy * rhs.y + cyz * rhs.z),
                    invDet * (cxz * rhs.x + cyz * rhs.y + czz * rhs.z));
            return b;
        }

        return b3Vec3_zero;
    }

    private static b3Vec3 solvePointConstraint(JointSlot joint, float mA, float mB, b3Matrix3 iA,
            b3Matrix3 iB,
            b3Vec3 rA, b3Vec3 rB, b3Vec3 rhs) {
        return WORLDS.get(joint.worldIndex).currentCrossSeeds != null
                ? solveCurrentPointConstraint(mA, mB, iA, iB, rA, rB, rhs)
                : b3Solve3(pointMass(mA, mB, iA, iB, rA, rB), rhs);
    }

    private static b3Matrix3 pointMass(float mA, float mB, b3Matrix3 iA, b3Matrix3 iB, b3Vec3 rA, b3Vec3 rB) {
        b3Matrix3 sA = b3Skew(rA);
        b3Matrix3 sB = b3Skew(rB);
        b3Matrix3 k = b3NegateMat3(b3AddMM(b3MulMM(sA, b3MulMM(iA, sA)), b3MulMM(sB, b3MulMM(iB, sB))));
        float m = mA + mB;
        k.cx.x += m;
        k.cy.y += m;
        k.cz.z += m;
        return k;
    }

    private static SphericalConstraint prepareSphericalJoint(WorldSlot world, JointSlot j, BodySlot a,
            BodySlot b, SolverState sa, SolverState sb, float h) {
        SphericalConstraint c = new SphericalConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        c.invMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        c.frameA = new b3Transform(b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter)),
                b3MulQuat(a.rotation, j.localFrameA.q));
        c.frameB = new b3Transform(b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter)),
                b3MulQuat(b.rotation, j.localFrameB.q));
        c.deltaCenter = b3Sub(b.worldCenter, a.worldCenter);
        b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
        c.fixedRotation = b3Det(sum) < 1000f * Float.MIN_NORMAL;
        b3Vec3 cone = b3RotateVector(c.frameA.q, b3Vec3_axisZ);
        b3Vec3 twist = b3RotateVector(c.frameB.q, b3Vec3_axisZ);
        if (j.sphericalEnableCone) {
            c.swingAxis = b3Normalize(b3Cross(cone, twist));
            float k = b3Dot(c.swingAxis, b3MulMV(sum, c.swingAxis));
            c.swingMass = k > 0 ? 1 / k : 0;
        }
        if (j.sphericalEnableTwist) {
            b3Quat rel = b3InvMulQuat(c.frameA.q, c.frameB.q);
            float tangent = (float) Math
                    .sqrt((rel.v.x * rel.v.x + rel.v.y * rel.v.y) / (rel.v.z * rel.v.z + rel.s * rel.s));
            b3Vec3 swing = b3Normalize(b3Cross(cone, twist));
            b3Vec3 perp = b3Cross(swing, cone);
            c.twistJacobian = b3MulAdd(cone, tangent, perp);
            float k = b3Dot(c.twistJacobian, b3MulMV(sum, c.twistJacobian));
            c.twistMass = k > 0 ? 1 / k : 0;
        }
        c.rotationMass = c.fixedRotation ? new b3Matrix3() : b3InvertMatrix(sum);
        c.springSoftness = makeSoft(j.sphericalHertz, j.sphericalDamping, h);
        c.constraintSoftness = makeSoft(b3MinFloat(j.constraintHertz, .25f / h), j.constraintDampingRatio, h);
        j.sphericalPrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = c.invMassA;
        j.preparedInvMassB = c.invMassB;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = new Softness(c.constraintSoftness.biasRate,
                c.constraintSoftness.massScale, c.constraintSoftness.impulseScale);
        j.preparedFixedRotation = c.fixedRotation;
        j.preparedSphericalFrameA = c.frameA.copy();
        j.preparedSphericalFrameB = c.frameB.copy();
        j.preparedDeltaCenter = c.deltaCenter.copy();
        j.preparedSphericalSwingAxis = c.swingAxis.copy();
        j.preparedSphericalTwistJacobian = c.twistJacobian.copy();
        j.preparedSphericalRotationMass = c.rotationMass.copy();
        j.preparedSphericalSwingMass = c.swingMass;
        j.preparedSphericalTwistMass = c.twistMass;
        j.preparedSphericalSpringSoftness = new Softness(c.springSoftness.biasRate,
                c.springSoftness.massScale, c.springSoftness.impulseScale);
        if (!world.enableWarmStarting) {
            j.sphericalLinearImpulse.set(0, 0, 0);
        }
        if (!world.enableWarmStarting || c.fixedRotation) {
            j.sphericalMotorImpulse.set(0, 0, 0);
            j.sphericalSpringImpulse.set(0, 0, 0);
            j.sphericalSwingImpulse = j.sphericalLowerTwistImpulse = j.sphericalUpperTwistImpulse = 0;
        }
        return c;
    }

    private static void warmStartSphericalJoint(SphericalConstraint c) {
        JointSlot j = c.joint;
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 angular = b3Add(j.sphericalSpringImpulse, j.sphericalMotorImpulse);
        angular = b3MulSub(angular, j.sphericalSwingImpulse, c.swingAxis);
        angular = b3MulAdd(angular, j.sphericalLowerTwistImpulse - j.sphericalUpperTwistImpulse,
                c.twistJacobian);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, j.sphericalLinearImpulse);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity,
                    b3MulMV(c.invIA, b3Add(b3Cross(rA, j.sphericalLinearImpulse), angular)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, j.sphericalLinearImpulse);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity,
                    b3MulMV(c.invIB, b3Add(b3Cross(rB, j.sphericalLinearImpulse), angular)));
        }
    }

    private static b3Vec3 sphericalMotorTarget(JointSlot joint, b3Quat frameA) {
        return joint.sphericalMotorInFrameA
                ? b3RotateVector(frameA, joint.sphericalMotorVelocity)
                : joint.sphericalMotorVelocity;
    }

    private static void solveCurrentSphericalJoint(SphericalConstraint constraint, float h, float invH,
            boolean useBias) {
        JointSlot j = constraint.joint;
        float mA = constraint.invMassA;
        float mB = constraint.invMassB;
        b3Matrix3 iA = constraint.invIA;
        b3Matrix3 iB = constraint.invIB;
        b3Vec3 vA = linearVelocity(constraint.stateA);
        b3Vec3 wA = angularVelocity(constraint.stateA);
        b3Vec3 vB = linearVelocity(constraint.stateB);
        b3Vec3 wB = angularVelocity(constraint.stateB);
        b3Quat dqA = constraint.stateA == null ? b3Quat_identity : constraint.stateA.deltaRotation;
        b3Quat dqB = constraint.stateB == null ? b3Quat_identity : constraint.stateB.deltaRotation;
        boolean fixedRotation = constraint.fixedRotation;
        b3Quat quatA = b3MulQuat(dqA, constraint.frameA.q);
        b3Quat quatB = b3MulQuat(dqB, constraint.frameB.q);

        b3Quat relQ = b3InvMulQuat(quatA, quatB);

        if (fixedRotation == false &&
                (j.sphericalEnableSpring || j.sphericalEnableMotor || j.sphericalEnableTwist
                        || j.sphericalEnableCone)) {
            b3Matrix3 invInertiaSum = b3AddMM(iA, iB);
            b3Vec3 cdot = b3Sub(wB, wA);
            b3Vec3 angularImpulse = b3Vec3_zero;

            // Solve spring
            if (j.sphericalEnableSpring) {
                // Rotation constraint error
                b3Vec3 deltaRotation = b3DeltaQuatToRotation(relQ, j.sphericalTarget);
                b3Vec3 c = b3Neg(b3RotateVector(quatA, deltaRotation));

                b3Vec3 bias = b3MulSV(constraint.springSoftness.biasRate, c);
                float massScale = constraint.springSoftness.massScale;
                float impulseScale = constraint.springSoftness.impulseScale;

                b3Vec3 impulse = b3MulSub(
                        b3MulSV(-massScale, b3MulMV(constraint.rotationMass, b3Add(cdot, bias))),
                        impulseScale, j.sphericalSpringImpulse);
                j.sphericalSpringImpulse = b3Add(j.sphericalSpringImpulse, impulse);

                cdot = b3Add(cdot, b3MulMV(invInertiaSum, impulse));
                angularImpulse = b3Add(angularImpulse, impulse);
            }

            if (j.sphericalEnableMotor) {
                b3Vec3 target = sphericalMotorTarget(j, quatA);
                b3Vec3 lambda = b3Neg(b3MulMV(constraint.rotationMass, b3Sub(cdot, target)));
                b3Vec3 newImpulse = b3Add(j.sphericalMotorImpulse, lambda);
                float length = b3Length(newImpulse);
                float maxImpulse = j.sphericalMaxMotorTorque * h;
                if (length > maxImpulse) {
                    newImpulse = b3MulSV(maxImpulse / length, newImpulse);
                }

                lambda = b3Sub(newImpulse, j.sphericalMotorImpulse);
                j.sphericalMotorImpulse = newImpulse;

                cdot = b3Add(cdot, b3MulMV(invInertiaSum, lambda));
                angularImpulse = b3Add(angularImpulse, lambda);
            }

            if (j.sphericalEnableTwist) {
                float twistAngle = b3GetTwistAngle(relQ);

                // todo does an updated twist axis help?

                b3Vec3 twistJacobian = constraint.twistJacobian;
                b3Vec3 twistResponse = b3MulMV(invInertiaSum, twistJacobian);

                // Lower limit
                {
                    float c = twistAngle - j.sphericalLowerTwist;
                    float bias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (c > 0.0f) {
                        // speculation
                        bias = c * invH;
                    } else if (useBias) {
                        bias = constraint.constraintSoftness.biasRate * c;
                        massScale = constraint.constraintSoftness.massScale;
                        impulseScale = constraint.constraintSoftness.impulseScale;
                    }

                    float twistCdot = b3Dot(cdot, twistJacobian);
                    float oldImpulse = j.sphericalLowerTwistImpulse;
                    float deltaImpulse = b3MaxFloat(-massScale * constraint.twistMass * (twistCdot + bias)
                            - impulseScale * oldImpulse, -oldImpulse);
                    j.sphericalLowerTwistImpulse = oldImpulse + deltaImpulse;

                    cdot = b3MulAdd(cdot, deltaImpulse, twistResponse);
                    angularImpulse = b3MulAdd(angularImpulse, deltaImpulse, twistJacobian);
                }

                // Upper limit
                {
                    float c = j.sphericalUpperTwist - twistAngle;
                    float bias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (c > 0.0f) {
                        // speculation
                        bias = c * invH;
                    } else if (useBias) {
                        bias = constraint.constraintSoftness.biasRate * c;
                        massScale = constraint.constraintSoftness.massScale;
                        impulseScale = constraint.constraintSoftness.impulseScale;
                    }

                    // sign flipped on Cdot
                    float twistCdot = -b3Dot(cdot, twistJacobian);
                    float oldImpulse = j.sphericalUpperTwistImpulse;
                    float deltaImpulse = b3MaxFloat(-massScale * constraint.twistMass * (twistCdot + bias)
                            - impulseScale * oldImpulse, -oldImpulse);
                    j.sphericalUpperTwistImpulse = oldImpulse + deltaImpulse;

                    // sign flipped on applied impulse
                    cdot = b3MulSub(cdot, deltaImpulse, twistResponse);
                    angularImpulse = b3MulSub(angularImpulse, deltaImpulse, twistJacobian);
                }
            }

            if (j.sphericalEnableCone) {
                float swingAngle = b3GetSwingAngle(relQ);

                // todo does an updated swing axis help?
                // b3Vec3 axisA = b3RotateVector( quatA, b3Vec3_axisZ );
                // b3Vec3 axisB = b3RotateVector( quatB, b3Vec3_axisZ );
                // b3Vec3 swingAxis = b3Normalize( b3Cross( axisA, axisB ) );
                // constraint.swingAxis = swingAxis;

                b3Vec3 swingAxis = constraint.swingAxis;

                float c = j.sphericalConeAngle - swingAngle;
                float bias = 0.0f;
                float massScale = 1.0f;
                float impulseScale = 0.0f;
                if (c > 0.0f) {
                    // speculation
                    bias = c * invH;
                } else if (useBias) {
                    bias = constraint.constraintSoftness.biasRate * c;
                    massScale = constraint.constraintSoftness.massScale;
                    impulseScale = constraint.constraintSoftness.impulseScale;
                }

                // sign flipped on Cdot
                float swingCdot = -b3Dot(cdot, swingAxis);
                float oldImpulse = j.sphericalSwingImpulse;
                float deltaImpulse = b3MaxFloat(
                        -massScale * constraint.swingMass * (swingCdot + bias) - impulseScale * oldImpulse,
                        -oldImpulse);
                j.sphericalSwingImpulse = oldImpulse + deltaImpulse;

                // sign flipped on applied impulse
                angularImpulse = b3MulSub(angularImpulse, deltaImpulse, swingAxis);
            }

            wA = b3Sub(wA, b3MulMV(iA, angularImpulse));
            wB = b3Add(wB, b3MulMV(iB, angularImpulse));
        }

        // Solve point-to-point constraint
        {
            b3Vec3 rA = b3RotateVector(dqA, constraint.frameA.p);
            b3Vec3 rB = b3RotateVector(dqB, constraint.frameB.p);

            b3Vec3 cdot = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, rA));

            b3Vec3 bias = b3Vec3_zero;
            float massScale = 1.0f;
            float impulseScale = 0.0f;
            if (useBias) {
                b3Vec3 dcA = (constraint.stateA == null ? b3Vec3_zero : constraint.stateA.deltaPosition);
                b3Vec3 dcB = (constraint.stateB == null ? b3Vec3_zero : constraint.stateB.deltaPosition);

                b3Vec3 separation = b3Add(b3Sub(dcB, dcA), b3Sub(rB, rA));
                separation = b3Add(separation, constraint.deltaCenter);

                bias = b3MulSV(constraint.constraintSoftness.biasRate, separation);
                massScale = constraint.constraintSoftness.massScale;
                impulseScale = constraint.constraintSoftness.impulseScale;
            }

            b3Vec3 b = solveCurrentPointConstraint(mA, mB, iA, iB, rA, rB, b3Add(cdot, bias));

            b3Vec3 impulse = b3MulSub(b3MulSV(-massScale, b), impulseScale, j.sphericalLinearImpulse);
            j.sphericalLinearImpulse = b3Add(j.sphericalLinearImpulse, impulse);

            vA = b3MulSub(vA, mA, impulse);
            wA = b3Sub(wA, b3MulMV(iA, b3Cross(rA, impulse)));
            vB = b3MulAdd(vB, mB, impulse);
            wB = b3Add(wB, b3MulMV(iB, b3Cross(rB, impulse)));
        }

        if (constraint.stateA != null && constraint.bodyA.type == b3_dynamicBody) {
            constraint.stateA.linearVelocity = vA;
            constraint.stateA.angularVelocity = wA;
        }
        if (constraint.stateB != null && constraint.bodyB.type == b3_dynamicBody) {
            constraint.stateB.linearVelocity = vB;
            constraint.stateB.angularVelocity = wB;
        }
    }

    private static void solveSphericalJoint(SphericalConstraint c, float h, float invH, boolean useBias) {
        if (WORLDS.get(c.joint.worldIndex).currentCrossSeeds != null) {
            solveCurrentSphericalJoint(c, h, invH, useBias);
            return;
        }
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Quat qA = b3MulQuat(da, c.frameA.q);
        b3Quat qB = b3MulQuat(db, c.frameB.q);
        b3Quat rel = b3InvMulQuat(qA, qB);
        if (j.sphericalEnableSpring && !c.fixedRotation) {
            b3Vec3 error = b3Neg(b3RotateVector(qA, b3DeltaQuatToRotation(rel, j.sphericalTarget)));
            b3Vec3 bias = b3MulSV(c.springSoftness.biasRate, error);
            b3Vec3 impulse = b3MulSub(
                    b3MulSV(-c.springSoftness.massScale, b3MulMV(c.rotationMass, b3Add(b3Sub(wB, wA), bias))),
                    c.springSoftness.impulseScale, j.sphericalSpringImpulse);
            j.sphericalSpringImpulse = b3Add(j.sphericalSpringImpulse, impulse);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        if (j.sphericalEnableMotor && !c.fixedRotation) {
            b3Vec3 target = sphericalMotorTarget(j, qA);
            b3Vec3 lambda = b3Neg(b3MulMV(c.rotationMass, b3Sub(b3Sub(wB, wA), target)));
            b3Vec3 next = b3Add(j.sphericalMotorImpulse, lambda);
            float length = b3Length(next);
            float max = j.sphericalMaxMotorTorque * h;
            if (length > max) {
                next = b3MulSV(max / length, next);
            }
            lambda = b3Sub(next, j.sphericalMotorImpulse);
            j.sphericalMotorImpulse = next;
            wA = b3Sub(wA, b3MulMV(c.invIA, lambda));
            wB = b3Add(wB, b3MulMV(c.invIB, lambda));
        }
        if (j.sphericalEnableTwist && !c.fixedRotation) {
            float angle = b3GetTwistAngle(rel);
            float C = angle - j.sphericalLowerTwist;
            float bias = 0;
            float mass = 1;
            float scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            float cdot = b3Dot(b3Sub(wB, wA), c.twistJacobian);
            float old = j.sphericalLowerTwistImpulse;
            float delta = -mass * c.twistMass * (cdot + bias) - scale * old;
            j.sphericalLowerTwistImpulse = b3MaxFloat(old + delta, 0);
            delta = j.sphericalLowerTwistImpulse - old;
            wA = b3MulSub(wA, delta, b3MulMV(c.invIA, c.twistJacobian));
            wB = b3MulAdd(wB, delta, b3MulMV(c.invIB, c.twistJacobian));
            C = j.sphericalUpperTwist - angle;
            bias = 0;
            mass = 1;
            scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            cdot = b3Dot(b3Sub(wA, wB), c.twistJacobian);
            old = j.sphericalUpperTwistImpulse;
            delta = -mass * c.twistMass * (cdot + bias) - scale * old;
            j.sphericalUpperTwistImpulse = b3MaxFloat(old + delta, 0);
            delta = j.sphericalUpperTwistImpulse - old;
            wA = b3MulAdd(wA, delta, b3MulMV(c.invIA, c.twistJacobian));
            wB = b3MulSub(wB, delta, b3MulMV(c.invIB, c.twistJacobian));
        }
        if (j.sphericalEnableCone && !c.fixedRotation) {
            float C = j.sphericalConeAngle - b3GetSwingAngle(rel);
            float bias = 0;
            float mass = 1;
            float scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            float cdot = b3Dot(b3Sub(wA, wB), c.swingAxis);
            float old = j.sphericalSwingImpulse;
            float delta = -mass * c.swingMass * (cdot + bias) - scale * old;
            j.sphericalSwingImpulse = b3MaxFloat(old + delta, 0);
            delta = j.sphericalSwingImpulse - old;
            wA = b3MulAdd(wA, delta, b3MulMV(c.invIA, c.swingAxis));
            wB = b3MulSub(wB, delta, b3MulMV(c.invIB, c.swingAxis));
        }
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 cdot = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, rA));
        b3Vec3 bias = new b3Vec3();
        float mass = 1;
        float scale = 0;
        if (useBias) {
            b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
            b3Vec3 separation = b3Add(b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)), c.deltaCenter);
            bias = b3MulSV(c.constraintSoftness.biasRate, separation);
            mass = c.constraintSoftness.massScale;
            scale = c.constraintSoftness.impulseScale;
        }
        b3Vec3 impulse = b3MulSub(b3MulSV(-mass,
                solvePointConstraint(j, c.invMassA, c.invMassB, c.invIA, c.invIB, rA, rB, b3Add(cdot, bias))),
                scale, j.sphericalLinearImpulse);
        j.sphericalLinearImpulse = b3Add(j.sphericalLinearImpulse, impulse);
        vA = b3MulSub(vA, c.invMassA, impulse);
        wA = b3Sub(wA, b3MulMV(c.invIA, b3Cross(rA, impulse)));
        vB = b3MulAdd(vB, c.invMassB, impulse);
        wB = b3Add(wB, b3MulMV(c.invIB, b3Cross(rB, impulse)));
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static float applySpringLimit(JointSlot joint, float delta, float h) {
        float limit = h * joint.revoluteMaxSpringTorque;
        float old = joint.revoluteSpringImpulse;
        float next = old + delta;
        if (next < -limit || next > limit) {
            next = b3ClampFloat(next, -limit, limit);
            delta = next - old;
        }
        joint.revoluteSpringImpulse = next;
        return delta;
    }

    private static RevoluteConstraint prepareRevoluteJoint(WorldSlot world, JointSlot j, BodySlot a,
            BodySlot b, SolverState sa, SolverState sb, float h) {
        RevoluteConstraint c = new RevoluteConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        c.invMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        c.frameA = new b3Transform(b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter)),
                b3MulQuat(a.rotation, j.localFrameA.q));
        c.frameB = new b3Transform(b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter)),
                b3MulQuat(b.rotation, j.localFrameB.q));
        c.deltaCenter = b3Sub(b.worldCenter, a.worldCenter);
        b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
        c.fixedRotation = b3Det(sum) < 1000f * Float.MIN_NORMAL;
        c.axis = b3RotateVector(c.frameA.q, b3Vec3_axisZ);
        float k = b3Dot(c.axis, b3MulMV(sum, c.axis));
        c.axialMass = k > 0 ? 1 / k : 0;
        b3Quat rel = b3InvMulQuat(c.frameA.q, c.frameB.q);
        b3Vec3 perpX = parallelAxis(c.frameA.q, rel, b3Vec3_axisX);
        b3Vec3 perpY = parallelAxis(c.frameA.q, rel, b3Vec3_axisY);
        c.springSoftness = makeSoft(j.revoluteHertz, j.revoluteDamping, h);
        c.constraintSoftness = makeSoft(b3MinFloat(j.constraintHertz, .25f / h), j.constraintDampingRatio, h);
        j.revolutePrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = c.invMassA;
        j.preparedInvMassB = c.invMassB;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = new Softness(c.constraintSoftness.biasRate,
                c.constraintSoftness.massScale, c.constraintSoftness.impulseScale);
        j.preparedFixedRotation = c.fixedRotation;
        j.revoluteFrameA = c.frameA.copy();
        j.revoluteFrameB = c.frameB.copy();
        j.revoluteAxis = c.axis.copy();
        j.revolutePerpX = perpX.copy();
        j.revolutePerpY = perpY.copy();
        j.preparedDeltaCenter = c.deltaCenter.copy();
        j.preparedRevoluteDeltaAngle = 0;
        j.preparedRevoluteAxialMass = c.axialMass;
        j.preparedRevoluteSpringSoftness = new Softness(c.springSoftness.biasRate, c.springSoftness.massScale,
                c.springSoftness.impulseScale);
        if (!world.enableWarmStarting) {
            j.revoluteLinearImpulse.set(0, 0, 0);
            j.revolutePerpImpulse.set(0, 0);
            j.revoluteUpperImpulse = 0;
            j.revoluteLowerImpulse = 0;
            j.revoluteSpringImpulse = 0;
            j.revoluteMotorImpulse = 0;
        }
        return c;
    }

    private static void warmStartRevoluteJoint(RevoluteConstraint c) {
        JointSlot j = c.joint;
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        float axial = j.revoluteSpringImpulse + j.revoluteMotorImpulse + j.revoluteLowerImpulse
                - j.revoluteUpperImpulse;
        b3Vec3 angular = b3Add(b3MulSV(j.revolutePerpImpulse.x, j.revolutePerpX),
                b3MulSV(j.revolutePerpImpulse.y, j.revolutePerpY));
        angular = b3MulAdd(angular, axial, c.axis);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, j.revoluteLinearImpulse);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity,
                    b3MulMV(c.invIA, b3Add(b3Cross(rA, j.revoluteLinearImpulse), angular)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, j.revoluteLinearImpulse);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity,
                    b3MulMV(c.invIB, b3Add(b3Cross(rB, j.revoluteLinearImpulse), angular)));
        }
    }

    private static void solveCurrentRevoluteJoint(RevoluteConstraint constraint, float h, float invH,
            boolean useBias) {
        JointSlot j = constraint.joint;
        float mA = constraint.invMassA;
        float mB = constraint.invMassB;
        b3Matrix3 iA = constraint.invIA;
        b3Matrix3 iB = constraint.invIB;
        b3Vec3 vA = linearVelocity(constraint.stateA);
        b3Vec3 wA = angularVelocity(constraint.stateA);
        b3Vec3 vB = linearVelocity(constraint.stateB);
        b3Vec3 wB = angularVelocity(constraint.stateB);
        b3Quat dqA = constraint.stateA == null ? b3Quat_identity : constraint.stateA.deltaRotation;
        b3Quat dqB = constraint.stateB == null ? b3Quat_identity : constraint.stateB.deltaRotation;
        boolean fixedRotation = constraint.fixedRotation;
        b3Quat quatA = b3MulQuat(dqA, constraint.frameA.q);
        b3Quat quatB = b3MulQuat(dqB, constraint.frameB.q);

        if (b3DotQuat(quatA, quatB) < 0.0f) {
            // this keeps the rotation angle in the range [-pi, pi]
            quatB = b3NegateQuat(quatB);
        }

        b3Quat relQ = b3InvMulQuat(quatA, quatB);

        if (fixedRotation == false
                && (j.revoluteEnableSpring || j.revoluteEnableMotor || j.revoluteEnableLimit)) {
            b3Vec3 axis = constraint.axis;
            b3Vec3 gA = b3MulMV(iA, axis);
            b3Vec3 gB = b3MulMV(iB, axis);
            float k = b3Dot(axis, b3Add(gA, gB));
            float axialCdot = b3Dot(b3Sub(wB, wA), axis);
            float axialImpulse = 0.0f;

            // Solve spring
            if (j.revoluteEnableSpring) {
                // Get the substep relative rotation
                float targetAngle = j.revoluteTarget;
                float angle = b3GetTwistAngle(relQ);
                float c = B3.b3UnwindAngle(angle - targetAngle);

                float bias = constraint.springSoftness.biasRate * c;
                float massScale = constraint.springSoftness.massScale;
                float impulseScale = constraint.springSoftness.impulseScale;

                float deltaImpulse = -massScale * constraint.axialMass * (axialCdot + bias)
                        - impulseScale * j.revoluteSpringImpulse;
                deltaImpulse = applySpringLimit(j, deltaImpulse, h);

                axialCdot += k * deltaImpulse;
                axialImpulse += deltaImpulse;
            }

            if (j.revoluteEnableMotor) {
                float cdot = axialCdot - j.revoluteMotorSpeed;
                float oldImpulse = j.revoluteMotorImpulse;
                float maxImpulse = j.revoluteMaxMotorTorque * h;
                float deltaImpulse = b3ClampFloat(-constraint.axialMass * cdot, -maxImpulse - oldImpulse,
                        maxImpulse - oldImpulse);
                j.revoluteMotorImpulse = oldImpulse + deltaImpulse;

                axialCdot += k * deltaImpulse;
                axialImpulse += deltaImpulse;
            }

            if (j.revoluteEnableLimit) {
                float angle = b3GetTwistAngle(relQ);

                // todo does an updated twist axis help?

                // Lower limit
                {
                    float c = angle - j.revoluteLowerAngle;
                    float bias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (c > 0.0f) {
                        // speculation
                        bias = c * invH;
                    } else if (useBias) {
                        bias = constraint.constraintSoftness.biasRate * c;
                        massScale = constraint.constraintSoftness.massScale;
                        impulseScale = constraint.constraintSoftness.impulseScale;
                    }

                    float oldImpulse = j.revoluteLowerImpulse;
                    float deltaImpulse = b3MaxFloat(-massScale * constraint.axialMass * (axialCdot + bias)
                            - impulseScale * oldImpulse, -oldImpulse);
                    j.revoluteLowerImpulse = oldImpulse + deltaImpulse;

                    axialCdot += k * deltaImpulse;
                    axialImpulse += deltaImpulse;
                }

                // Upper limit
                {
                    float c = j.revoluteUpperAngle - angle;
                    float bias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (c > 0.0f) {
                        // speculation
                        bias = c * invH;
                    } else if (useBias) {
                        bias = constraint.constraintSoftness.biasRate * c;
                        massScale = constraint.constraintSoftness.massScale;
                        impulseScale = constraint.constraintSoftness.impulseScale;
                    }

                    // sign flipped on Cdot
                    float cdot = -axialCdot;
                    float oldImpulse = j.revoluteUpperImpulse;
                    float deltaImpulse = b3MaxFloat(
                            -massScale * constraint.axialMass * (cdot + bias) - impulseScale * oldImpulse,
                            -oldImpulse);
                    j.revoluteUpperImpulse = oldImpulse + deltaImpulse;

                    // sign flipped on applied impulse
                    axialImpulse -= deltaImpulse;
                }
            }

            wA = b3MulSub(wA, axialImpulse, gA);
            wB = b3MulAdd(wB, axialImpulse, gB);
        }

        // Collinearity constraint
        if (fixedRotation == false) {
            b3Vec2 bias = new b3Vec2();
            float massScale = 1.0f;
            float impulseScale = 0.0f;

            if (useBias) {
                b3Vec2 c = new b3Vec2(relQ.v.x, relQ.v.y);
                bias = new b3Vec2(constraint.constraintSoftness.biasRate * c.x,
                        constraint.constraintSoftness.biasRate * c.y);
                massScale = constraint.constraintSoftness.massScale;
                impulseScale = constraint.constraintSoftness.impulseScale;
            }

            // Collinearity constraint as 2-by-2
            b3Vec3 perpAxisX = b3MulSV(0.5f, b3RotateVector(quatA,
                    b3Add(b3MulSV(relQ.s, b3Vec3_axisX), b3Cross(relQ.v, b3Vec3_axisX))));
            b3Vec3 perpAxisY = b3MulSV(0.5f, b3RotateVector(quatA,
                    b3Add(b3MulSV(relQ.s, b3Vec3_axisY), b3Cross(relQ.v, b3Vec3_axisY))));
            j.revolutePerpX = perpAxisX;
            j.revolutePerpY = perpAxisY;

            b3Matrix3 invInertiaSum = b3AddMM(iA, iB);
            float kxx = b3Dot(perpAxisX, b3MulMV(invInertiaSum, perpAxisX));
            float kyy = b3Dot(perpAxisY, b3MulMV(invInertiaSum, perpAxisY));
            float kxy = b3Dot(perpAxisX, b3MulMV(invInertiaSum, perpAxisY));

            b3Matrix2 k = new b3Matrix2(new b3Vec2(kxx, kxy), new b3Vec2(kxy, kyy));

            b3Vec3 wRel = b3Sub(wB, wA);
            b3Vec2 cdot = new b3Vec2(b3Dot(wRel, perpAxisX), b3Dot(wRel, perpAxisY));
            b3Vec2 oldImpulse = j.revolutePerpImpulse;
            b3Vec2 sol = b3Solve2(k, new b3Vec2(cdot.x + bias.x, cdot.y + bias.y));
            b3Vec2 deltaImpulse = new b3Vec2(-massScale * sol.x - impulseScale * oldImpulse.x,
                    -massScale * sol.y - impulseScale * oldImpulse.y);
            j.revolutePerpImpulse = new b3Vec2(j.revolutePerpImpulse.x + deltaImpulse.x,
                    j.revolutePerpImpulse.y + deltaImpulse.y);

            b3Vec3 angularImpulse = b3Add(b3MulSV(deltaImpulse.x, perpAxisX),
                    b3MulSV(deltaImpulse.y, perpAxisY));
            wA = b3Sub(wA, b3MulMV(iA, angularImpulse));
            wB = b3Add(wB, b3MulMV(iB, angularImpulse));
        }

        // Solve point-to-point constraint
        {
            b3Vec3 rA = b3RotateVector(dqA, constraint.frameA.p);
            b3Vec3 rB = b3RotateVector(dqB, constraint.frameB.p);

            b3Vec3 cdot = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, rA));

            b3Vec3 bias = b3Vec3_zero;
            float massScale = 1.0f;
            float impulseScale = 0.0f;
            if (useBias) {
                b3Vec3 dcA = (constraint.stateA == null ? b3Vec3_zero : constraint.stateA.deltaPosition);
                b3Vec3 dcB = (constraint.stateB == null ? b3Vec3_zero : constraint.stateB.deltaPosition);

                b3Vec3 separation = b3Add(b3Add(b3Sub(dcB, dcA), b3Sub(rB, rA)), constraint.deltaCenter);

                bias = b3MulSV(constraint.constraintSoftness.biasRate, separation);
                massScale = constraint.constraintSoftness.massScale;
                impulseScale = constraint.constraintSoftness.impulseScale;
            }

            b3Vec3 b = solveCurrentPointConstraint(mA, mB, iA, iB, rA, rB, b3Add(cdot, bias));

            b3Vec3 impulse = b3Sub(b3MulSV(-massScale, b), b3MulSV(impulseScale, j.revoluteLinearImpulse));
            j.revoluteLinearImpulse = b3Add(j.revoluteLinearImpulse, impulse);

            vA = b3MulSub(vA, mA, impulse);
            wA = b3Sub(wA, b3MulMV(iA, b3Cross(rA, impulse)));
            vB = b3MulAdd(vB, mB, impulse);
            wB = b3Add(wB, b3MulMV(iB, b3Cross(rB, impulse)));
        }

        if (constraint.stateA != null && constraint.bodyA.type == b3_dynamicBody) {
            constraint.stateA.linearVelocity = vA;
            constraint.stateA.angularVelocity = wA;
        }
        if (constraint.stateB != null && constraint.bodyB.type == b3_dynamicBody) {
            constraint.stateB.linearVelocity = vB;
            constraint.stateB.angularVelocity = wB;
        }
    }

    private static void solveRevoluteJoint(RevoluteConstraint c, float h, float invH, boolean useBias) {
        if (WORLDS.get(c.joint.worldIndex).currentCrossSeeds != null) {
            solveCurrentRevoluteJoint(c, h, invH, useBias);
            return;
        }
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Quat qA = b3MulQuat(da, c.frameA.q);
        b3Quat qB = b3MulQuat(db, c.frameB.q);
        if (b3DotQuat(qA, qB) < 0) {
            qB = b3NegateQuat(qB);
        }
        b3Quat rel = b3InvMulQuat(qA, qB);
        b3Vec3 ia = b3MulMV(c.invIA, c.axis);
        b3Vec3 ib = b3MulMV(c.invIB, c.axis);
        if (j.revoluteEnableSpring && !c.fixedRotation) {
            float C = B3.b3UnwindAngle(b3GetTwistAngle(rel) - j.revoluteTarget);
            float bias = c.springSoftness.biasRate * C;
            float cdot = b3Dot(b3Sub(wB, wA), c.axis);
            float delta = -c.springSoftness.massScale * c.axialMass * (cdot + bias)
                    - c.springSoftness.impulseScale * j.revoluteSpringImpulse;
            delta = applySpringLimit(j, delta, h);
            wA = b3MulSub(wA, delta, ia);
            wB = b3MulAdd(wB, delta, ib);
        }
        if (j.revoluteEnableMotor && !c.fixedRotation) {
            float cdot = b3Dot(b3Sub(wB, wA), c.axis) - j.revoluteMotorSpeed;
            float delta = -c.axialMass * cdot;
            float next = b3ClampFloat(j.revoluteMotorImpulse + delta, -j.revoluteMaxMotorTorque * h,
                    j.revoluteMaxMotorTorque * h);
            delta = next - j.revoluteMotorImpulse;
            j.revoluteMotorImpulse = next;
            wA = b3MulSub(wA, delta, ia);
            wB = b3MulAdd(wB, delta, ib);
        }
        if (j.revoluteEnableLimit && !c.fixedRotation) {
            float angle = b3GetTwistAngle(rel);
            float C = angle - j.revoluteLowerAngle;
            float bias = 0;
            float mass = 1;
            float scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            float cdot = b3Dot(b3Sub(wB, wA), c.axis);
            float old = j.revoluteLowerImpulse;
            float delta = -mass * c.axialMass * (cdot + bias) - scale * old;
            j.revoluteLowerImpulse = b3MaxFloat(old + delta, 0);
            delta = j.revoluteLowerImpulse - old;
            wA = b3MulSub(wA, delta, ia);
            wB = b3MulAdd(wB, delta, ib);
            C = j.revoluteUpperAngle - angle;
            bias = 0;
            mass = 1;
            scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            cdot = b3Dot(b3Sub(wA, wB), c.axis);
            old = j.revoluteUpperImpulse;
            delta = -mass * c.axialMass * (cdot + bias) - scale * old;
            j.revoluteUpperImpulse = b3MaxFloat(old + delta, 0);
            delta = j.revoluteUpperImpulse - old;
            wA = b3MulAdd(wA, delta, ia);
            wB = b3MulSub(wB, delta, ib);
        }
        if (!c.fixedRotation) {
            b3Vec2 bias = new b3Vec2();
            float mass = 1;
            float scale = 0;
            if (useBias) {
                bias = new b3Vec2(c.constraintSoftness.biasRate * rel.v.x,
                        c.constraintSoftness.biasRate * rel.v.y);
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            b3Vec3 x = parallelAxis(qA, rel, b3Vec3_axisX);
            b3Vec3 y = parallelAxis(qA, rel, b3Vec3_axisY);
            j.revolutePerpX = x;
            j.revolutePerpY = y;
            b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
            float kxx = b3Dot(x, b3MulMV(sum, x));
            float kyy = b3Dot(y, b3MulMV(sum, y));
            float kxy = b3Dot(x, b3MulMV(sum, y));
            b3Vec3 wr = b3Sub(wB, wA);
            b3Vec2 cdot = new b3Vec2(b3Dot(wr, x), b3Dot(wr, y));
            b3Vec2 old = j.revolutePerpImpulse;
            b3Vec2 sol = b3Solve2(new b3Matrix2(new b3Vec2(kxx, kxy), new b3Vec2(kxy, kyy)),
                    new b3Vec2(cdot.x + bias.x, cdot.y + bias.y));
            b3Vec2 delta = new b3Vec2(-mass * sol.x - scale * old.x, -mass * sol.y - scale * old.y);
            j.revolutePerpImpulse = new b3Vec2(old.x + delta.x, old.y + delta.y);
            b3Vec3 angular = b3Add(b3MulSV(delta.x, x), b3MulSV(delta.y, y));
            wA = b3Sub(wA, b3MulMV(c.invIA, angular));
            wB = b3Add(wB, b3MulMV(c.invIB, angular));
        }
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 cdot = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, rA));
        b3Vec3 bias = new b3Vec3();
        float mass = 1;
        float scale = 0;
        if (useBias) {
            b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
            b3Vec3 separation = b3Add(b3Add(b3Sub(dpB, dpA), b3Sub(rB, rA)), c.deltaCenter);
            bias = b3MulSV(c.constraintSoftness.biasRate, separation);
            mass = c.constraintSoftness.massScale;
            scale = c.constraintSoftness.impulseScale;
        }
        b3Vec3 impulse = b3Sub(b3MulSV(-mass,
                solvePointConstraint(j, c.invMassA, c.invMassB, c.invIA, c.invIB, rA, rB, b3Add(cdot, bias))),
                b3MulSV(scale, j.revoluteLinearImpulse));
        j.revoluteLinearImpulse = b3Add(j.revoluteLinearImpulse, impulse);
        vA = b3MulSub(vA, c.invMassA, impulse);
        wA = b3Sub(wA, b3MulMV(c.invIA, b3Cross(rA, impulse)));
        vB = b3MulAdd(vB, c.invMassB, impulse);
        wB = b3Add(wB, b3MulMV(c.invIB, b3Cross(rB, impulse)));
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static PrismaticConstraint preparePrismaticJoint(WorldSlot world, JointSlot j, BodySlot a,
            BodySlot b, SolverState sa, SolverState sb, float h) {
        PrismaticConstraint c = new PrismaticConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        c.invMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        c.frameA = new b3Transform(b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter)),
                b3MulQuat(a.rotation, j.localFrameA.q));
        c.frameB = new b3Transform(b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter)),
                b3MulQuat(b.rotation, j.localFrameB.q));
        c.deltaCenter = b3Sub(b.worldCenter, a.worldCenter);
        b3Matrix3 sum = b3AddMM(c.invIA, c.invIB);
        c.fixedRotation = b3Det(sum) < 1000f * Float.MIN_NORMAL;
        c.rotationMass = b3InvertMatrix(sum);
        b3Matrix3 matrix = b3MakeMatrixFromQuat(c.frameA.q);
        c.axis = matrix.cx;
        c.perpY = matrix.cy;
        c.perpZ = matrix.cz;
        c.springSoftness = makeSoft(j.prismaticHertz, j.prismaticDamping, h);
        c.constraintSoftness = makeSoft(b3MinFloat(j.constraintHertz, .25f / h), j.constraintDampingRatio, h);
        j.prismaticPrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = c.invMassA;
        j.preparedInvMassB = c.invMassB;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = new Softness(c.constraintSoftness.biasRate,
                c.constraintSoftness.massScale, c.constraintSoftness.impulseScale);
        j.preparedFixedRotation = c.fixedRotation;
        j.preparedPrismaticFrameA = c.frameA.copy();
        j.preparedPrismaticFrameB = c.frameB.copy();
        j.preparedPrismaticJointAxis = c.axis.copy();
        j.preparedPrismaticPerpAxisY = c.perpY.copy();
        j.preparedPrismaticPerpAxisZ = c.perpZ.copy();
        j.preparedDeltaCenter = c.deltaCenter.copy();
        j.preparedPrismaticDeltaAngle = 0;
        j.preparedPrismaticRotationMass = c.rotationMass.copy();
        j.preparedPrismaticSpringSoftness = new Softness(c.springSoftness.biasRate,
                c.springSoftness.massScale, c.springSoftness.impulseScale);
        if (!world.enableWarmStarting || c.fixedRotation) {
            j.prismaticAngularImpulse.set(0, 0, 0);
        }
        if (!world.enableWarmStarting) {
            j.prismaticPerpImpulse.set(0, 0);
            j.prismaticUpperImpulse = 0;
            j.prismaticLowerImpulse = 0;
            j.prismaticSpringImpulse = 0;
            j.prismaticMotorImpulse = 0;
        }
        return c;
    }

    private static void warmStartPrismaticJoint(PrismaticConstraint c) {
        JointSlot j = c.joint;
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 d = b3Add(b3Add(b3Sub(dpB, dpA), c.deltaCenter), b3Sub(rB, rA));
        b3Vec3 axis = b3RotateVector(da, c.axis);
        b3Vec3 sAx = b3Cross(b3Add(rA, d), axis);
        b3Vec3 sBx = b3Cross(rB, axis);
        b3Vec3 y = b3RotateVector(da, c.perpY);
        b3Vec3 z = b3RotateVector(da, c.perpZ);
        b3Vec3 sAy = b3Cross(b3Add(rA, d), y);
        b3Vec3 sBy = b3Cross(rB, y);
        b3Vec3 sAz = b3Cross(b3Add(rA, d), z);
        b3Vec3 sBz = b3Cross(rB, z);
        float axial = j.prismaticSpringImpulse + j.prismaticMotorImpulse + j.prismaticLowerImpulse
                - j.prismaticUpperImpulse;
        b3Vec3 P = b3Blend3(axial, axis, j.prismaticPerpImpulse.x, y, j.prismaticPerpImpulse.y, z);
        b3Vec3 LA = b3Add(b3Blend3(axial, sAx, j.prismaticPerpImpulse.x, sAy, j.prismaticPerpImpulse.y, sAz),
                j.prismaticAngularImpulse);
        b3Vec3 LB = b3Add(b3Blend3(axial, sBx, j.prismaticPerpImpulse.x, sBy, j.prismaticPerpImpulse.y, sBz),
                j.prismaticAngularImpulse);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, P);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity, b3MulMV(c.invIA, LA));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, P);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity, b3MulMV(c.invIB, LB));
        }
    }

    private static void solvePrismaticJoint(PrismaticConstraint c, float h, float invH, boolean useBias) {
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 d = b3Add(b3Add(b3Sub(dpB, dpA), c.deltaCenter), b3Sub(rB, rA));
        b3Vec3 axis = b3RotateVector(da, c.axis);
        b3Vec3 armA = b3Add(rA, d);
        b3Vec3 sAx = b3Cross(armA, axis);
        b3Vec3 sBx = b3Cross(rB, axis);
        float translation = b3Dot(d, axis);
        float ka = c.invMassA + c.invMassB + b3Dot(sAx, b3MulMV(c.invIA, sAx))
                + b3Dot(sBx, b3MulMV(c.invIB, sBx));
        float axialMass = ka > 0 ? 1 / ka : 0;
        if (j.prismaticEnableSpring) {
            float C = translation - j.prismaticTarget;
            float bias = c.springSoftness.biasRate * C;
            PrismaticVelocity out = applyPrismaticAxial(vA, wA, vB, wB, c, rA, rB, d, axis, sAx, sBx,
                    -c.springSoftness.massScale * axialMass
                            * (b3Dot(prismaticRelativeVelocity(vA, wA, vB, wB, rA, rB, d), axis) + bias)
                            - c.springSoftness.impulseScale * j.prismaticSpringImpulse);
            float delta = out.impulse;
            j.prismaticSpringImpulse += delta;
            vA = out.vA;
            wA = out.wA;
            vB = out.vB;
            wB = out.wB;
        }
        if (j.prismaticEnableMotor) {
            float cdot = b3Dot(prismaticRelativeVelocity(vA, wA, vB, wB, rA, rB, d), axis)
                    - j.prismaticMotorSpeed;
            float delta = -axialMass * cdot;
            float next = b3ClampFloat(j.prismaticMotorImpulse + delta, -j.prismaticMaxMotorForce * h,
                    j.prismaticMaxMotorForce * h);
            delta = next - j.prismaticMotorImpulse;
            j.prismaticMotorImpulse = next;
            PrismaticVelocity out = applyPrismaticAxial(vA, wA, vB, wB, c, rA, rB, d, axis, sAx, sBx, delta);
            vA = out.vA;
            wA = out.wA;
            vB = out.vB;
            wB = out.wB;
        }
        if (j.prismaticEnableLimit) {
            float speculative = .25f * (j.prismaticUpper - j.prismaticLower);
            float C = translation - j.prismaticLower;
            if (C < speculative) {
                float bias = 0;
                float mass = 1;
                float scale = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                float old = j.prismaticLowerImpulse;
                float delta = -mass * axialMass
                        * (b3Dot(prismaticRelativeVelocity(vA, wA, vB, wB, rA, rB, d), axis) + bias)
                        - scale * old;
                j.prismaticLowerImpulse = b3MaxFloat(old + delta, 0);
                delta = j.prismaticLowerImpulse - old;
                PrismaticVelocity out = applyPrismaticAxial(vA, wA, vB, wB, c, rA, rB, d, axis, sAx, sBx,
                        delta);
                vA = out.vA;
                wA = out.wA;
                vB = out.vB;
                wB = out.wB;
            } else {
                j.prismaticLowerImpulse = 0;
            }
            C = j.prismaticUpper - translation;
            if (C < speculative) {
                float bias = 0;
                float mass = 1;
                float scale = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                float old = j.prismaticUpperImpulse;
                float delta = -mass * axialMass
                        * (-b3Dot(prismaticRelativeVelocity(vA, wA, vB, wB, rA, rB, d), axis) + bias)
                        - scale * old;
                j.prismaticUpperImpulse = b3MaxFloat(old + delta, 0);
                float neg = old - j.prismaticUpperImpulse;
                PrismaticVelocity out = applyPrismaticAxial(vA, wA, vB, wB, c, rA, rB, d, axis, sAx, sBx,
                        neg);
                vA = out.vA;
                wA = out.wA;
                vB = out.vB;
                wB = out.wB;
            } else {
                j.prismaticUpperImpulse = 0;
            }
        }
        if (!c.fixedRotation) {
            b3Vec3 bias = new b3Vec3();
            float mass = 1;
            float scale = 0;
            if (useBias) {
                b3Quat qA = b3MulQuat(da, c.frameA.q);
                b3Quat qB = b3MulQuat(db, c.frameB.q);
                b3Quat rel = b3InvMulQuat(qA, qB);
                bias = b3MulSV(c.constraintSoftness.biasRate,
                        b3Neg(b3RotateVector(qA, b3DeltaQuatToRotation(rel, b3Quat_identity))));
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            b3Vec3 impulse = b3Sub(b3MulSV(-mass, b3MulMV(c.rotationMass, b3Add(b3Sub(wB, wA), bias))),
                    b3MulSV(scale, j.prismaticAngularImpulse));
            j.prismaticAngularImpulse = b3Add(j.prismaticAngularImpulse, impulse);
            wA = b3Sub(wA, b3MulMV(c.invIA, impulse));
            wB = b3Add(wB, b3MulMV(c.invIB, impulse));
        }
        b3Vec3 y = b3RotateVector(da, c.perpY);
        b3Vec3 z = b3RotateVector(da, c.perpZ);
        b3Vec2 bias = new b3Vec2();
        float mass = 1;
        float scale = 0;
        if (useBias) {
            bias = new b3Vec2(c.constraintSoftness.biasRate * b3Dot(y, d),
                    c.constraintSoftness.biasRate * b3Dot(z, d));
            mass = c.constraintSoftness.massScale;
            scale = c.constraintSoftness.impulseScale;
        }
        b3Vec3 vRel = prismaticRelativeVelocity(vA, wA, vB, wB, rA, rB, d);
        b3Vec3 sAy = b3Cross(armA, y);
        b3Vec3 sBy = b3Cross(rB, y);
        b3Vec3 sAz = b3Cross(armA, z);
        b3Vec3 sBz = b3Cross(rB, z);
        b3Vec2 cdot = new b3Vec2(b3Dot(y, vRel), b3Dot(z, vRel));
        b3Vec2 old = j.prismaticPerpImpulse;
        b3Vec2 sol = b3Solve2(
                new b3Matrix2(
                        new b3Vec2(
                                c.invMassA + c.invMassB + b3Dot(sAy, b3MulMV(c.invIA, sAy))
                                        + b3Dot(sBy, b3MulMV(c.invIB, sBy)),
                                b3Dot(sAy, b3MulMV(c.invIA, sAz)) + b3Dot(sBy, b3MulMV(c.invIB, sBz))),
                        new b3Vec2(b3Dot(sAy, b3MulMV(c.invIA, sAz)) + b3Dot(sBy, b3MulMV(c.invIB, sBz)),
                                c.invMassA + c.invMassB + b3Dot(sAz, b3MulMV(c.invIA, sAz))
                                        + b3Dot(sBz, b3MulMV(c.invIB, sBz)))),
                new b3Vec2(cdot.x + bias.x, cdot.y + bias.y));
        b3Vec2 delta = new b3Vec2(-mass * sol.x - scale * old.x, -mass * sol.y - scale * old.y);
        j.prismaticPerpImpulse = new b3Vec2(old.x + delta.x, old.y + delta.y);
        b3Vec3 P = b3Blend2(delta.x, y, delta.y, z);
        vA = b3MulSub(vA, c.invMassA, P);
        wA = b3Sub(wA, b3MulMV(c.invIA, b3Blend2(delta.x, sAy, delta.y, sAz)));
        vB = b3MulAdd(vB, c.invMassB, P);
        wB = b3Add(wB, b3MulMV(c.invIB, b3Blend2(delta.x, sBy, delta.y, sBz)));
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static b3Vec3 prismaticRelativeVelocity(b3Vec3 vA, b3Vec3 wA, b3Vec3 vB, b3Vec3 wB, b3Vec3 rA,
            b3Vec3 rB, b3Vec3 d) {
        return b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, b3Add(rA, d)));
    }

    private static PrismaticVelocity applyPrismaticAxial(b3Vec3 vA, b3Vec3 wA, b3Vec3 vB, b3Vec3 wB,
            PrismaticConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 d, b3Vec3 axis, b3Vec3 sAx, b3Vec3 sBx,
            float impulse) {
        PrismaticVelocity o = new PrismaticVelocity();
        o.impulse = impulse;
        b3Vec3 P = b3MulSV(impulse, axis);
        o.vA = b3MulSub(vA, c.invMassA, P);
        o.wA = b3Sub(wA, b3MulMV(c.invIA, b3MulSV(impulse, sAx)));
        o.vB = b3MulAdd(vB, c.invMassB, P);
        o.wB = b3Add(wB, b3MulMV(c.invIB, b3MulSV(impulse, sBx)));
        return o;
    }

    private static WheelConstraint prepareWheelJoint(WorldSlot world, JointSlot j, BodySlot a, BodySlot b,
            SolverState sa, SolverState sb, float h) {
        WheelConstraint c = new WheelConstraint();
        c.joint = j;
        c.bodyA = a;
        c.bodyB = b;
        c.stateA = sa;
        c.stateB = sb;
        c.invMassA = a.type == b3_dynamicBody ? a.inverseMass : 0;
        c.invMassB = b.type == b3_dynamicBody ? b.inverseMass : 0;
        c.invIA = a.type == b3_dynamicBody ? a.worldInverseInertia.copy() : new b3Matrix3();
        c.invIB = b.type == b3_dynamicBody ? b.worldInverseInertia.copy() : new b3Matrix3();
        b3Matrix3 inertiaSum = b3AddMM(c.invIA, c.invIB);
        c.fixedRotation = b3Det(inertiaSum) < 1000f * Float.MIN_NORMAL;
        c.frameA = new b3Transform(b3RotateVector(a.rotation, b3Sub(j.localFrameA.p, a.localCenter)),
                b3MulQuat(a.rotation, j.localFrameA.q));
        c.frameB = new b3Transform(b3RotateVector(b.rotation, b3Sub(j.localFrameB.p, b.localCenter)),
                b3MulQuat(b.rotation, j.localFrameB.q));
        c.deltaCenter = b3Sub(b.worldCenter, a.worldCenter);
        b3Matrix3 ma = b3MakeMatrixFromQuat(c.frameA.q);
        b3Matrix3 mb = b3MakeMatrixFromQuat(c.frameB.q);
        b3Vec3 rA = c.frameA.p;
        b3Vec3 rB = c.frameB.p;
        b3Vec3 axis = ma.cx;
        b3Vec3 sA = b3Cross(rA, axis);
        b3Vec3 sB = b3Cross(rB, axis);
        float k = c.invMassA + c.invMassB + b3Dot(sA, b3MulMV(c.invIA, sA)) + b3Dot(sB, b3MulMV(c.invIB, sB));
        c.suspensionMass = k > 0 ? 1 / k : 0;
        c.suspensionSoftness = makeSoft(j.wheelSuspensionHertz, j.wheelSuspensionDamping, h);
        c.steeringSoftness = makeSoft(j.wheelSteeringHertz, j.wheelSteeringDamping, h);
        c.constraintSoftness = makeSoft(b3MinFloat(j.constraintHertz, .25f / h), j.constraintDampingRatio, h);
        b3Vec3 spinAxis = mb.cz;
        k = b3Dot(spinAxis, b3MulMV(inertiaSum, spinAxis));
        c.spinMass = k > 0 ? 1 / k : 0;
        b3Vec3 steeringAxis = wheelSteeringAxis(ma, mb);
        k = b3Dot(steeringAxis, b3MulMV(inertiaSum, steeringAxis));
        c.steeringMass = k > 0 ? 1 / k : 0;
        j.wheelPrepared = true;
        j.preparedIndexA = a.setIndex == B3_AWAKE_SET ? a.localIndex : B3_NULL_INDEX;
        j.preparedIndexB = b.setIndex == B3_AWAKE_SET ? b.localIndex : B3_NULL_INDEX;
        j.preparedInvMassA = c.invMassA;
        j.preparedInvMassB = c.invMassB;
        j.preparedInvIA = c.invIA.copy();
        j.preparedInvIB = c.invIB.copy();
        j.preparedConstraintSoftness = new Softness(c.constraintSoftness.biasRate,
                c.constraintSoftness.massScale, c.constraintSoftness.impulseScale);
        j.preparedFixedRotation = c.fixedRotation;
        j.preparedWheelFrameA = c.frameA.copy();
        j.preparedWheelFrameB = c.frameB.copy();
        j.preparedDeltaCenter = c.deltaCenter.copy();
        j.preparedWheelSpinMass = c.spinMass;
        j.preparedWheelSuspensionMass = c.suspensionMass;
        j.preparedWheelSteeringMass = c.steeringMass;
        j.preparedWheelSuspensionSoftness = new Softness(c.suspensionSoftness.biasRate,
                c.suspensionSoftness.massScale, c.suspensionSoftness.impulseScale);
        j.preparedWheelSteeringSoftness = new Softness(c.steeringSoftness.biasRate,
                c.steeringSoftness.massScale, c.steeringSoftness.impulseScale);
        if (!world.enableWarmStarting) {
            j.wheelLinearImpulse.set(0, 0);
            j.wheelUpperSuspensionImpulse = 0;
            j.wheelLowerSuspensionImpulse = 0;
            j.wheelSuspensionSpringImpulse = 0;
        }
        if (!world.enableWarmStarting || c.fixedRotation) {
            j.wheelAngularImpulse.set(0, 0);
            j.wheelUpperSteeringImpulse = 0;
            j.wheelLowerSteeringImpulse = 0;
            j.wheelSteeringSpringImpulse = 0;
            j.wheelSpinImpulse = 0;
        }
        return c;
    }

    private static b3Vec3 wheelSteeringAxis(b3Matrix3 ma, b3Matrix3 mb) {
        float cs = b3Dot(mb.cz, ma.cz);
        float ss = -b3Dot(mb.cz, ma.cy);
        float den = cs * cs + ss * ss;
        den = den > 0 ? 1 / den : 0;
        return b3MulSV(den, b3Cross(mb.cz, b3Sub(b3MulSV(-cs, ma.cy), b3MulSV(ss, ma.cz))));
    }

    private static b3Vec3 wheelAngularImpulse(JointSlot joint, b3Quat qA, b3Quat qB,
            b3Matrix3 ma, b3Matrix3 mb) {
        b3Vec3 spinAxis = mb.cz;
        if (joint.wheelEnableSteering) {
            float steering = joint.wheelSteeringSpringImpulse + joint.wheelLowerSteeringImpulse
                    - joint.wheelUpperSteeringImpulse;
            return b3Blend3(joint.wheelAngularImpulse.x, b3Cross(spinAxis, ma.cx), joint.wheelSpinImpulse,
                    spinAxis, steering, wheelSteeringAxis(ma, mb));
        }
        b3Quat rel = b3InvMulQuat(qA, qB);
        b3Vec3 px = parallelAxis(qA, rel, b3Vec3_axisX);
        b3Vec3 py = parallelAxis(qA, rel, b3Vec3_axisY);
        return b3Blend3(joint.wheelAngularImpulse.x, px, joint.wheelAngularImpulse.y, py,
                joint.wheelSpinImpulse, spinAxis);
    }

    private static void warmStartWheelJoint(WheelConstraint c) {
        JointSlot j = c.joint;
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Vec3 d = b3Add(b3Add(b3Sub(dpB, dpA), c.deltaCenter), b3Sub(rB, rA));
        b3Quat qA = b3MulQuat(da, c.frameA.q);
        b3Quat qB = b3MulQuat(db, c.frameB.q);
        if (b3DotQuat(qA, qB) < 0) {
            qB = b3NegateQuat(qB);
        }
        b3Matrix3 ma = b3MakeMatrixFromQuat(qA);
        b3Matrix3 mb = b3MakeMatrixFromQuat(qB);
        b3Vec3 armA = b3Add(d, rA);
        b3Vec3 sAx = b3Cross(armA, ma.cx);
        b3Vec3 sBx = b3Cross(rB, ma.cx);
        b3Vec3 sAy = b3Cross(armA, ma.cy);
        b3Vec3 sBy = b3Cross(rB, ma.cy);
        b3Vec3 sAz = b3Cross(armA, ma.cz);
        b3Vec3 sBz = b3Cross(rB, ma.cz);
        float suspension = j.wheelSuspensionSpringImpulse + j.wheelLowerSuspensionImpulse
                - j.wheelUpperSuspensionImpulse;
        float iy = j.wheelLinearImpulse.x;
        float iz = j.wheelLinearImpulse.y;
        b3Vec3 linear = b3Blend3(suspension, ma.cx, iy, ma.cy, iz, ma.cz);
        b3Vec3 angularA = b3Blend3(suspension, sAx, iy, sAy, iz, sAz);
        b3Vec3 angularB = b3Blend3(suspension, sBx, iy, sBy, iz, sBz);
        b3Vec3 angular = wheelAngularImpulse(j, qA, qB, ma, mb);
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = b3MulSub(c.stateA.linearVelocity, c.invMassA, linear);
            c.stateA.angularVelocity = b3Sub(c.stateA.angularVelocity,
                    b3MulMV(c.invIA, b3Add(angularA, angular)));
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = b3MulAdd(c.stateB.linearVelocity, c.invMassB, linear);
            c.stateB.angularVelocity = b3Add(c.stateB.angularVelocity,
                    b3MulMV(c.invIB, b3Add(angularB, angular)));
        }
    }

    private static void solveWheelJoint(WheelConstraint c, float h, float invH, boolean useBias) {
        JointSlot j = c.joint;
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        b3Quat da = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
        b3Quat db = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        b3Vec3 dpA = c.stateA == null ? new b3Vec3() : c.stateA.deltaPosition;
        b3Vec3 dpB = c.stateB == null ? new b3Vec3() : c.stateB.deltaPosition;
        b3Vec3 rA = b3RotateVector(da, c.frameA.p);
        b3Vec3 rB = b3RotateVector(db, c.frameB.p);
        b3Quat qA = b3MulQuat(da, c.frameA.q);
        b3Quat qB = b3MulQuat(db, c.frameB.q);
        if (b3DotQuat(qA, qB) < 0) {
            qB = b3NegateQuat(qB);
        }
        b3Quat rel = b3InvMulQuat(qA, qB);
        b3Matrix3 ma = b3MakeMatrixFromQuat(qA);
        b3Matrix3 mb = b3MakeMatrixFromQuat(qB);
        b3Vec3 d = b3Add(b3Add(b3Sub(dpB, dpA), c.deltaCenter), b3Sub(rB, rA));
        b3Vec3 armA = b3Add(d, rA);
        b3Vec3 sAx = b3Cross(armA, ma.cx);
        b3Vec3 sBx = b3Cross(rB, ma.cx);
        b3Vec3 sAy = b3Cross(armA, ma.cy);
        b3Vec3 sBy = b3Cross(rB, ma.cy);
        b3Vec3 sAz = b3Cross(armA, ma.cz);
        b3Vec3 sBz = b3Cross(rB, ma.cz);
        float translation = b3Dot(ma.cx, d);
        float cs = b3Dot(mb.cz, ma.cz);
        float ss = -b3Dot(mb.cz, ma.cy);
        b3Vec3 steeringAxis = wheelSteeringAxis(ma, mb);

        if (j.wheelEnableSpinMotor && !c.fixedRotation) {
            b3Vec3 axis = mb.cz;
            float cdot = b3Dot(b3Sub(wB, wA), axis) - j.wheelSpinSpeed;
            float delta = -c.spinMass * cdot;
            float old = j.wheelSpinImpulse;
            float max = h * j.wheelMaxSpinTorque;
            j.wheelSpinImpulse = b3ClampFloat(old + delta, -max, max);
            delta = j.wheelSpinImpulse - old;
            b3Vec3 p = b3MulSV(delta, axis);
            wA = b3Sub(wA, b3MulMV(c.invIA, p));
            wB = b3Add(wB, b3MulMV(c.invIB, p));
        }

        if (j.wheelEnableSuspensionSpring) {
            float bias = c.suspensionSoftness.biasRate * translation;
            float cdot = b3Dot(ma.cx, b3Sub(vB, vA)) + b3Dot(sBx, wB) - b3Dot(sAx, wA);
            float delta = -c.suspensionSoftness.massScale * c.suspensionMass * (cdot + bias)
                    - c.suspensionSoftness.impulseScale * j.wheelSuspensionSpringImpulse;
            j.wheelSuspensionSpringImpulse += delta;
            b3Vec3 p = b3MulSV(delta, ma.cx);
            vA = b3MulSub(vA, c.invMassA, p);
            wA = b3Sub(wA, b3MulMV(c.invIA, b3MulSV(delta, sAx)));
            vB = b3MulAdd(vB, c.invMassB, p);
            wB = b3Add(wB, b3MulMV(c.invIB, b3MulSV(delta, sBx)));
        }

        if (j.wheelEnableSteering && !c.fixedRotation) {
            float angle = b3Atan2(ss, cs);
            float bias = c.steeringSoftness.biasRate * B3.b3UnwindAngle(angle - j.wheelTargetSteeringAngle);
            float cdot = b3Dot(steeringAxis, b3Sub(wB, wA));
            float old = j.wheelSteeringSpringImpulse;
            float delta = -c.steeringSoftness.massScale * c.steeringMass * (cdot + bias)
                    - c.steeringSoftness.impulseScale * old;
            float max = h * j.wheelMaxSteeringTorque;
            j.wheelSteeringSpringImpulse = b3ClampFloat(old + delta, -max, max);
            delta = j.wheelSteeringSpringImpulse - old;
            b3Vec3 p = b3MulSV(delta, steeringAxis);
            wA = b3Sub(wA, b3MulMV(c.invIA, p));
            wB = b3Add(wB, b3MulMV(c.invIB, p));
            if (j.wheelEnableSteeringLimit) {
                float C = angle - j.wheelLowerSteeringLimit;
                float mass = 1;
                float scale = 0;
                bias = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                cdot = b3Dot(steeringAxis, b3Sub(wB, wA));
                old = j.wheelLowerSteeringImpulse;
                delta = -mass * c.steeringMass * (cdot + bias) - scale * old;
                j.wheelLowerSteeringImpulse = b3MaxFloat(old + delta, 0);
                delta = j.wheelLowerSteeringImpulse - old;
                p = b3MulSV(delta, steeringAxis);
                wA = b3Sub(wA, b3MulMV(c.invIA, p));
                wB = b3Add(wB, b3MulMV(c.invIB, p));
                C = j.wheelUpperSteeringLimit - angle;
                mass = 1;
                scale = 0;
                bias = 0;
                if (C > 0) {
                    bias = C * invH;
                } else if (useBias) {
                    bias = c.constraintSoftness.biasRate * C;
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                cdot = b3Dot(steeringAxis, b3Sub(wA, wB));
                old = j.wheelUpperSteeringImpulse;
                delta = -mass * c.steeringMass * (cdot + bias) - scale * old;
                j.wheelUpperSteeringImpulse = b3MaxFloat(old + delta, 0);
                delta = j.wheelUpperSteeringImpulse - old;
                p = b3MulSV(delta, steeringAxis);
                wA = b3Add(wA, b3MulMV(c.invIA, p));
                wB = b3Sub(wB, b3MulMV(c.invIB, p));
            }
        }

        if (j.wheelEnableSuspensionLimit) {
            float C = translation - j.wheelLowerSuspensionLimit;
            float bias = 0;
            float mass = 1;
            float scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            float cdot = b3Dot(ma.cx, b3Sub(vB, vA)) + b3Dot(sBx, wB) - b3Dot(sAx, wA);
            float old = j.wheelLowerSuspensionImpulse;
            float delta = -mass * c.suspensionMass * (cdot + bias) - scale * old;
            j.wheelLowerSuspensionImpulse = b3MaxFloat(old + delta, 0);
            delta = j.wheelLowerSuspensionImpulse - old;
            b3Vec3 p = b3MulSV(delta, ma.cx);
            vA = b3MulSub(vA, c.invMassA, p);
            wA = b3Sub(wA, b3MulMV(c.invIA, b3MulSV(delta, sAx)));
            vB = b3MulAdd(vB, c.invMassB, p);
            wB = b3Add(wB, b3MulMV(c.invIB, b3MulSV(delta, sBx)));
            C = j.wheelUpperSuspensionLimit - translation;
            bias = 0;
            mass = 1;
            scale = 0;
            if (C > 0) {
                bias = C * invH;
            } else if (useBias) {
                bias = c.constraintSoftness.biasRate * C;
                mass = c.constraintSoftness.massScale;
                scale = c.constraintSoftness.impulseScale;
            }
            cdot = b3Dot(ma.cx, b3Sub(vA, vB)) + b3Dot(sAx, wA) - b3Dot(sBx, wB);
            old = j.wheelUpperSuspensionImpulse;
            delta = -mass * c.suspensionMass * (cdot + bias) - scale * old;
            j.wheelUpperSuspensionImpulse = b3MaxFloat(old + delta, 0);
            delta = j.wheelUpperSuspensionImpulse - old;
            p = b3MulSV(delta, ma.cx);
            vA = b3MulAdd(vA, c.invMassA, p);
            wA = b3Add(wA, b3MulMV(c.invIA, b3MulSV(delta, sAx)));
            vB = b3MulSub(vB, c.invMassB, p);
            wB = b3Sub(wB, b3MulMV(c.invIB, b3MulSV(delta, sBx)));
        }

        if (!c.fixedRotation) {
            if (j.wheelEnableSteering) {
                float bias = 0;
                float mass = 1;
                float scale = 0;
                if (useBias) {
                    bias = c.constraintSoftness.biasRate * b3Dot(ma.cx, mb.cz);
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                b3Vec3 u = b3Cross(mb.cz, ma.cx);
                b3Vec3 sumA = b3MulMV(c.invIA, u);
                b3Vec3 sumB = b3MulMV(c.invIB, u);
                b3Matrix3 invInertiaSum = b3AddMM(c.invIA, c.invIB);
                float k = b3Dot(u, b3MulMV(invInertiaSum, u));
                float perpMass = k > 0 ? 1 / k : 0;
                float delta = -mass * perpMass * (b3Dot(b3Sub(wB, wA), u) + bias)
                        - scale * j.wheelAngularImpulse.x;
                j.wheelAngularImpulse.x += delta;
                wA = b3MulSub(wA, delta, sumA);
                wB = b3MulAdd(wB, delta, sumB);
            } else {
                b3Vec2 bias = new b3Vec2();
                float mass = 1;
                float scale = 0;
                if (useBias) {
                    bias.set(c.constraintSoftness.biasRate * rel.v.x,
                            c.constraintSoftness.biasRate * rel.v.y);
                    mass = c.constraintSoftness.massScale;
                    scale = c.constraintSoftness.impulseScale;
                }
                b3Vec3 px = parallelAxis(qA, rel, b3Vec3_axisX);
                b3Vec3 py = parallelAxis(qA, rel, b3Vec3_axisY);
                b3Vec3 ix = b3MulMV(b3AddMM(c.invIA, c.invIB), px);
                b3Vec3 iy = b3MulMV(b3AddMM(c.invIA, c.invIB), py);
                b3Matrix2 k = new b3Matrix2(new b3Vec2(b3Dot(px, ix), b3Dot(px, iy)),
                        new b3Vec2(b3Dot(px, iy), b3Dot(py, iy)));
                b3Vec3 wr = b3Sub(wB, wA);
                b3Vec2 old = j.wheelAngularImpulse;
                b3Vec2 sol = b3Solve2(k, new b3Vec2(b3Dot(wr, px) + bias.x, b3Dot(wr, py) + bias.y));
                b3Vec2 delta = new b3Vec2(-mass * sol.x - scale * old.x, -mass * sol.y - scale * old.y);
                j.wheelAngularImpulse = new b3Vec2(old.x + delta.x, old.y + delta.y);
                b3Vec3 p = b3Blend2(delta.x, px, delta.y, py);
                wA = b3Sub(wA, b3MulMV(c.invIA, p));
                wB = b3Add(wB, b3MulMV(c.invIB, p));
            }
        }

        b3Vec2 bias = new b3Vec2();
        float mass = 1;
        float scale = 0;
        if (useBias) {
            bias.set(c.constraintSoftness.biasRate * b3Dot(ma.cy, d),
                    c.constraintSoftness.biasRate * b3Dot(ma.cz, d));
            mass = c.constraintSoftness.massScale;
            scale = c.constraintSoftness.impulseScale;
        }
        b3Vec3 vRel = b3Sub(b3Sub(b3Add(vB, b3Cross(wB, rB)), vA), b3Cross(wA, armA));
        b3Vec2 cdot = new b3Vec2(b3Dot(ma.cy, vRel), b3Dot(ma.cz, vRel));
        float kyy = c.invMassA + c.invMassB + b3Dot(sAy, b3MulMV(c.invIA, sAy))
                + b3Dot(sBy, b3MulMV(c.invIB, sBy));
        float kyz = b3Dot(sAy, b3MulMV(c.invIA, sAz)) + b3Dot(sBy, b3MulMV(c.invIB, sBz));
        float kzz = c.invMassA + c.invMassB + b3Dot(sAz, b3MulMV(c.invIA, sAz))
                + b3Dot(sBz, b3MulMV(c.invIB, sBz));
        b3Vec2 old = j.wheelLinearImpulse;
        b3Vec2 sol = b3Solve2(new b3Matrix2(new b3Vec2(kyy, kyz), new b3Vec2(kyz, kzz)),
                new b3Vec2(cdot.x + bias.x, cdot.y + bias.y));
        b3Vec2 delta = new b3Vec2(-mass * sol.x - scale * old.x, -mass * sol.y - scale * old.y);
        j.wheelLinearImpulse = new b3Vec2(old.x + delta.x, old.y + delta.y);
        b3Vec3 p = b3Blend2(delta.x, ma.cy, delta.y, ma.cz);
        vA = b3MulSub(vA, c.invMassA, p);
        wA = b3Sub(wA, b3MulMV(c.invIA, b3Blend2(delta.x, sAy, delta.y, sAz)));
        vB = b3MulAdd(vB, c.invMassB, p);
        wB = b3Add(wB, b3MulMV(c.invIB, b3Blend2(delta.x, sBy, delta.y, sBz)));
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            c.stateA.linearVelocity = vA;
            c.stateA.angularVelocity = wA;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            c.stateB.linearVelocity = vB;
            c.stateB.angularVelocity = wB;
        }
    }

    private static java.util.ArrayList<ContactSlot> gatherContactCandidates(WorldSlot world,
            SolverState[] states, java.util.ArrayList<ContactSlot> result) {
        result.clear();
        result.ensureCapacity(world.contacts.size());
        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive || !contact.touching || contact.manifolds == null) {
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            if (states[bodyA.index] != null || states[bodyB.index] != null) {
                result.add(contact);
            }
        }
        return result;
    }

    private static int prepareContacts(WorldSlot world, SolverState[] states,
            Softness contactSoftness,
            Softness staticSoftness,
            java.util.ArrayList<ContactSlot> candidates,
            int start, int end,
            ContactConstraintPool pool,
            ContactConstraint[] result) {
        SolverScratch prepareScratch = SOLVER_SCRATCH.get();
        float warmStartScale = world.enableWarmStarting ? 1.0f : 0.0f;
        float invTau = 1.0f / (4.0f * B3_LINEAR_SLOP());
        for (int candidateIndex = start; candidateIndex < end; ++candidateIndex) {
            ContactSlot contact = candidates.get(candidateIndex);
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            SolverState stateA = states[bodyA.index];
            SolverState stateB = states[bodyB.index];

            boolean wide = contact.graphColor >= 0 && contact.graphColor < B3_GRAPH_COLOR_COUNT - 1
                    && (world.currentCrossSeeds != null
                            || contact.manifolds.length == 1 && isConvex(shapeA) && isConvex(shapeB));
            boolean directWide = wide && SOLVER_BACKEND.supportsDirectWidePreparation()
                    && (world.currentCrossSeeds != null
                            || contact.manifolds.length == 1 && isConvex(shapeA) && isConvex(shapeB));
            ContactConstraint constraint = pool.obtain(contact.manifolds, !directWide);
            if (contact.deferredSeparation) {
                updateRecycledManifolds(world, contact, bodyA, bodyB, prepareScratch);
                contact.deferredSeparation = false;
            }
            constraint.liftToi = world.revised
                    && ((bodyA.simTransientFlags | bodyB.simTransientFlags) & B3_HAD_TIME_OF_IMPACT) != 0;
            constraint.current = world.currentCrossSeeds != null;
            constraint.enableHitEvents = contact.enableHitEvents;
            // Only active mesh contacts own triangle caches.
            constraint.meshContact = !contact.meshCaches.isEmpty();
            constraint.contact = contact;
            constraint.bodyA = bodyA;
            constraint.bodyB = bodyB;
            constraint.stateA = stateA;
            constraint.stateB = stateB;
            constraint.wide = wide;
            constraint.directWide = directWide;
            constraint.sourceManifolds = contact.manifolds;
            constraint.sourceManifold = contact.manifolds.length == 1 ? contact.manifolds[0] : null;
            constraint.sourceTangentVelocity.set(contact.tangentVelocity);
            constraint.warmStartScale = warmStartScale;
            constraint.invMassA = bodyA.type == b3_dynamicBody ? bodyA.inverseMass : 0.0f;
            constraint.invMassB = bodyB.type == b3_dynamicBody ? bodyB.inverseMass : 0.0f;
            constraint.invIA = bodyA.type == b3_dynamicBody ? bodyA.worldInverseInertia : SOLVER_ZERO_MATRIX;
            constraint.invIB = bodyB.type == b3_dynamicBody ? bodyB.worldInverseInertia : SOLVER_ZERO_MATRIX;
            constraint.softness = bodyA.type == b3_staticBody || bodyB.type == b3_staticBody
                    ? staticSoftness
                    : contactSoftness;
            constraint.friction = contact.friction;
            constraint.restitution = contact.restitution;
            constraint.rollingResistance = contact.rollingResistance;
            if (directWide) {
                constraint.rollingMass = SOLVER_ZERO_MATRIX;
                result[candidateIndex] = constraint;
                continue;
            }
            if (constraint.current && constraint.wide && constraint.rollingResistance > 0) {
                B3CurrentContactSolver.prepareRolling(constraint);
            } else {
                constraint.rollingMass = constraint.rollingResistance > 0.0f
                        ? b3InvertMatrix(b3AddMM(constraint.invIA, constraint.invIB))
                        : SOLVER_ZERO_MATRIX;
            }

            b3Vec3 vA = stateA == null ? SOLVER_ZERO : stateA.linearVelocity;
            b3Vec3 wA = stateA == null ? SOLVER_ZERO : stateA.angularVelocity;
            b3Vec3 vB = stateB == null ? SOLVER_ZERO : stateB.linearVelocity;
            b3Vec3 wB = stateB == null ? SOLVER_ZERO : stateB.angularVelocity;

            for (int manifoldIndex = 0; manifoldIndex < contact.manifolds.length; ++manifoldIndex) {
                b3Manifold manifold = contact.manifolds[manifoldIndex];
                ManifoldConstraint mc = constraint.manifolds[manifoldIndex];
                mc.manifold = manifold;
                mc.normal.set(manifold.normal);
                if (mc.normal.x < -0.5f || 0.5f < mc.normal.x) {
                    mc.tangent1.set(mc.normal.y, -mc.normal.x, 0.0f);
                } else {
                    mc.tangent1.set(0.0f, mc.normal.z, -mc.normal.y);
                }
                float tangentLengthSquared = b3LengthSquared(mc.tangent1);
                if (tangentLengthSquared > 1000.0f * Float.MIN_NORMAL) {
                    float scale = 1.0f / (float) Math.sqrt(tangentLengthSquared);
                    mc.tangent1.set(scale * mc.tangent1.x, scale * mc.tangent1.y,
                            scale * mc.tangent1.z);
                } else {
                    mc.tangent1.set(0.0f, 0.0f, 0.0f);
                }
                crossInto(mc.tangent2, mc.tangent1, mc.normal);
                mc.tangentVelocity1 = b3Dot(contact.tangentVelocity, mc.tangent1);
                mc.tangentVelocity2 = b3Dot(contact.tangentVelocity, mc.tangent2);
                b3Vec3 centerA = prepareScratch.centerA.set(0.0f, 0.0f, 0.0f);
                b3Vec3 centerB = prepareScratch.centerB.set(0.0f, 0.0f, 0.0f);
                float totalFrictionWeight = 0.0f;

                for (int i = 0; i < manifold.pointCount; ++i) {
                    b3ManifoldPoint mp = manifold.points[i];
                    ConstraintPoint cp = mc.points[i];
                    cp.rA.set(mp.anchorA);
                    cp.rB.set(mp.anchorB);
                    float separation = constraint.solverSeparation(mp.separation);
                    float anchorDx = cp.rB.x - cp.rA.x;
                    float anchorDy = cp.rB.y - cp.rA.y;
                    float anchorDz = cp.rB.z - cp.rA.z;
                    cp.baseSeparation = separation - (anchorDx * mc.normal.x
                            + anchorDy * mc.normal.y + anchorDz * mc.normal.z);
                    cp.normalImpulse = warmStartScale * mp.normalImpulse;
                    cp.totalNormalImpulse = 0.0f;
                    cp.restitutionImpulse = 0.0f;
                    b3Vec3 rnA = prepareScratch.rnA;
                    b3Vec3 rnB = prepareScratch.rnB;
                    crossInto(rnA, cp.rA, mc.normal);
                    crossInto(rnB, cp.rB, mc.normal);
                    float kNormal = constraint.invMassA + constraint.invMassB
                            + contactMassProduct(constraint, rnA, constraint.invIA, rnA)
                            + contactMassProduct(constraint, rnB, constraint.invIB, rnB);
                    cp.normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;
                    if (constraint.current && constraint.restitution == 0 && !contact.enableHitEvents) {
                        cp.relativeVelocity = 0;
                    } else {
                        float vrAx = vA.x + (wA.y * cp.rA.z - wA.z * cp.rA.y);
                        float vrAy = vA.y + (wA.z * cp.rA.x - wA.x * cp.rA.z);
                        float vrAz = vA.z + (wA.x * cp.rA.y - wA.y * cp.rA.x);
                        float vrBx = vB.x + (wB.y * cp.rB.z - wB.z * cp.rB.y);
                        float vrBy = vB.y + (wB.z * cp.rB.x - wB.x * cp.rB.z);
                        float vrBz = vB.z + (wB.x * cp.rB.y - wB.y * cp.rB.x);
                        cp.relativeVelocity = mc.normal.x * (vrBx - vrAx)
                                + mc.normal.y * (vrBy - vrAy) + mc.normal.z * (vrBz - vrAz);
                    }
                    float weight = b3ClampFloat(2.0f - separation * invTau, 1.0e-10f, 1.0f);
                    centerA.set(centerA.x + weight * cp.rA.x, centerA.y + weight * cp.rA.y,
                            centerA.z + weight * cp.rA.z);
                    centerB.set(centerB.x + weight * cp.rB.x, centerB.y + weight * cp.rB.y,
                            centerB.z + weight * cp.rB.z);
                    totalFrictionWeight += weight;
                }

                float invWeight = 1.0f / totalFrictionWeight;
                mc.originA.set(invWeight * centerA.x, invWeight * centerA.y, invWeight * centerA.z);
                mc.originB.set(invWeight * centerB.x, invWeight * centerB.y, invWeight * centerB.z);
                for (ConstraintPoint cp : mc.points) {
                    float dx = mc.originA.x - cp.rA.x;
                    float dy = mc.originA.y - cp.rA.y;
                    float dz = mc.originA.z - cp.rA.z;
                    cp.leverArm = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
                }

                b3Vec3 rtA1 = prepareScratch.rtA1;
                b3Vec3 rtA2 = prepareScratch.rtA2;
                b3Vec3 rtB1 = prepareScratch.rtB1;
                b3Vec3 rtB2 = prepareScratch.rtB2;
                crossInto(rtA1, mc.originA, mc.tangent1);
                crossInto(rtA2, mc.originA, mc.tangent2);
                crossInto(rtB1, mc.originB, mc.tangent1);
                crossInto(rtB2, mc.originB, mc.tangent2);
                float k11 = constraint.invMassA + constraint.invMassB
                        + contactMassProduct(constraint, rtA1, constraint.invIA, rtA1)
                        + contactMassProduct(constraint, rtB1, constraint.invIB, rtB1);
                float k22 = constraint.invMassA + constraint.invMassB
                        + contactMassProduct(constraint, rtA2, constraint.invIA, rtA2)
                        + contactMassProduct(constraint, rtB2, constraint.invIB, rtB2);
                float k12 = contactMassProduct(constraint, rtA1, constraint.invIA, rtA2)
                        + contactMassProduct(constraint, rtB1, constraint.invIB, rtB2);
                float tangentDet = k11 * k22 - k12 * k12;
                if (b3AbsFloat(tangentDet) > 1000.0f * Float.MIN_NORMAL) {
                    float invDet = 1.0f / tangentDet;
                    mc.tangentMass.cx.set(invDet * k22, -invDet * k12);
                    mc.tangentMass.cy.set(-invDet * k12, invDet * k11);
                } else {
                    mc.tangentMass.cx.set(0.0f, 0.0f);
                    mc.tangentMass.cy.set(0.0f, 0.0f);
                }
                mc.frictionImpulse.set(warmStartScale * b3Dot(manifold.frictionImpulse, mc.tangent1),
                        warmStartScale * b3Dot(manifold.frictionImpulse, mc.tangent2));
                b3Matrix3 inertiaSum = prepareScratch.inertiaSum;
                inertiaSum.cx.set(constraint.invIA.cx.x + constraint.invIB.cx.x,
                        constraint.invIA.cx.y + constraint.invIB.cx.y,
                        constraint.invIA.cx.z + constraint.invIB.cx.z);
                inertiaSum.cy.set(constraint.invIA.cy.x + constraint.invIB.cy.x,
                        constraint.invIA.cy.y + constraint.invIB.cy.y,
                        constraint.invIA.cy.z + constraint.invIB.cy.z);
                inertiaSum.cz.set(constraint.invIA.cz.x + constraint.invIB.cz.x,
                        constraint.invIA.cz.y + constraint.invIB.cz.y,
                        constraint.invIA.cz.z + constraint.invIB.cz.z);
                float twistK = contactMassProduct(constraint, mc.normal, inertiaSum, mc.normal);
                mc.twistMass = twistK > 0.0f ? 1.0f / twistK : 0.0f;
                mc.twistImpulse = warmStartScale * manifold.twistImpulse;
                mc.rollingImpulse.set(warmStartScale * manifold.rollingImpulse.x,
                        warmStartScale * manifold.rollingImpulse.y,
                        warmStartScale * manifold.rollingImpulse.z);
            }
            result[candidateIndex] = constraint;
        }
        return end - start;
    }

    private static float contactMassProduct(ContactConstraint c, b3Vec3 a, b3Matrix3 m, b3Vec3 b) {
        return c.current && c.wide ? B3CurrentContactSolver.dotMul(a, m, b) : dotMulMatrixVector(a, m, b);
    }

    private static float dotMulMatrixVector(b3Vec3 dot, b3Matrix3 matrix, b3Vec3 value) {
        float x = matrix.cx.x * value.x + matrix.cy.x * value.y + matrix.cz.x * value.z;
        float y = matrix.cx.y * value.x + matrix.cy.y * value.y + matrix.cz.y * value.z;
        float z = matrix.cx.z * value.x + matrix.cy.z * value.y + matrix.cz.z * value.z;
        return dot.x * x + dot.y * y + dot.z * z;
    }

    private static void integrateVelocitiesRange(WorldSlot world, SolverState[] states,
            SolverBodyStore bodyStore, boolean useBodyStore,
            float h, int start, int end) {
        if (useBodyStore) {
            if (SOLVER_BACKEND.integrateVelocities(world, states, bodyStore, h, start, end)) {
                return;
            }
            integrateVelocitiesSoaRange(world, states, bodyStore, h, start, end);
            return;
        }
        SolverScratch scratch = SOLVER_SCRATCH.get();
        for (int stateIndex = start; stateIndex < end; ++stateIndex) {
            SolverState state = states[stateIndex];
            if (state == null) {
                continue;
            }
            BodySlot body = state.body;
            float linearDamping = 1.0f / (1.0f + h * body.linearDamping);
            float angularDamping = 1.0f / (1.0f + h * body.angularDamping);
            float gravityScale = body.inverseMass > 0.0f ? body.gravityScale : 0.0f;
            float forceScale = h * body.inverseMass;
            float gravityStep = h * gravityScale;
            b3Vec3 v = state.linearVelocity;
            v.x = forceScale * body.force.x + gravityStep * world.gravity.x + linearDamping * v.x;
            v.y = forceScale * body.force.y + gravityStep * world.gravity.y + linearDamping * v.y;
            v.z = forceScale * body.force.z + gravityStep * world.gravity.z + linearDamping * v.z;
            b3Matrix3 inertia = body.worldInverseInertia;
            b3Vec3 torque = body.torque;
            b3Vec3 w = state.angularVelocity;
            float dwX = h * (inertia.cx.x * torque.x + inertia.cy.x * torque.y + inertia.cz.x * torque.z);
            float dwY = h * (inertia.cx.y * torque.x + inertia.cy.y * torque.y + inertia.cz.y * torque.z);
            float dwZ = h * (inertia.cx.z * torque.x + inertia.cy.z * torque.y + inertia.cz.z * torque.z);
            w.x = dwX + angularDamping * w.x;
            w.y = dwY + angularDamping * w.y;
            w.z = dwZ + angularDamping * w.z;
            applyGyroscopicTorque(state, h, scratch);
        }
    }

    static void integrateVelocitiesSoaRange(WorldSlot world, SolverState[] states,
            SolverBodyStore store, float h, int start, int end) {
        SolverScratch scratch = SOLVER_SCRATCH.get();
        float[] linearX = store.linearVelocityX;
        float[] linearY = store.linearVelocityY;
        float[] linearZ = store.linearVelocityZ;
        float[] angularX = store.angularVelocityX;
        float[] angularY = store.angularVelocityY;
        float[] angularZ = store.angularVelocityZ;
        float[] inverseMass = store.inverseMass;
        float[] linearDampingValues = store.linearDamping;
        float[] angularDampingValues = store.angularDamping;
        float[] gravityScaleValues = store.gravityScale;
        float[] forceX = store.forceX;
        float[] forceY = store.forceY;
        float[] forceZ = store.forceZ;
        float[] torqueX = store.torqueX;
        float[] torqueY = store.torqueY;
        float[] torqueZ = store.torqueZ;
        float[] inertia00 = store.worldInertia00;
        float[] inertia01 = store.worldInertia01;
        float[] inertia02 = store.worldInertia02;
        float[] inertia10 = store.worldInertia10;
        float[] inertia11 = store.worldInertia11;
        float[] inertia12 = store.worldInertia12;
        float[] inertia20 = store.worldInertia20;
        float[] inertia21 = store.worldInertia21;
        float[] inertia22 = store.worldInertia22;
        int[] bodyFlags = store.bodyFlags;
        float gravityX = world.gravity.x;
        float gravityY = world.gravity.y;
        float gravityZ = world.gravity.z;
        for (int stateIndex = start; stateIndex < end; ++stateIndex) {
            int slot = stateIndex + 1;
            if ((bodyFlags[slot] & 1) == 0) {
                continue;
            }
            float invMass = inverseMass[slot];
            float linearDamping = 1.0f / (1.0f + h * linearDampingValues[slot]);
            float angularDamping = 1.0f / (1.0f + h * angularDampingValues[slot]);
            float gravityScale = invMass > 0.0f ? gravityScaleValues[slot] : 0.0f;
            float forceScale = h * invMass;
            float gravityStep = h * gravityScale;
            linearX[slot] = forceScale * forceX[slot] + gravityStep * gravityX
                    + linearDamping * linearX[slot];
            linearY[slot] = forceScale * forceY[slot] + gravityStep * gravityY
                    + linearDamping * linearY[slot];
            linearZ[slot] = forceScale * forceZ[slot] + gravityStep * gravityZ
                    + linearDamping * linearZ[slot];
            float tx = torqueX[slot];
            float ty = torqueY[slot];
            float tz = torqueZ[slot];
            angularX[slot] = h * (inertia00[slot] * tx + inertia01[slot] * ty
                    + inertia02[slot] * tz) + angularDamping * angularX[slot];
            angularY[slot] = h * (inertia10[slot] * tx + inertia11[slot] * ty
                    + inertia12[slot] * tz) + angularDamping * angularY[slot];
            angularZ[slot] = h * (inertia20[slot] * tx + inertia21[slot] * ty
                    + inertia22[slot] * tz) + angularDamping * angularZ[slot];
            applyGyroscopicTorqueSoa(store, slot, h, scratch);
        }
    }

    private static void applyGyroscopicTorqueSoa(SolverBodyStore store, int slot, float h,
            SolverScratch scratch) {
        if ((store.bodyFlags[slot] & B3_BODY_SKIP_GYRO) != 0) {
            return;
        }
        float[] rotationX = store.deltaRotationX;
        float[] rotationY = store.deltaRotationY;
        float[] rotationZ = store.deltaRotationZ;
        float[] rotationS = store.deltaRotationS;
        float[] inertia00 = store.localInertia00;
        float[] inertia01 = store.localInertia01;
        float[] inertia02 = store.localInertia02;
        float[] inertia11 = store.localInertia11;
        float[] inertia12 = store.localInertia12;
        float[] inertia22 = store.localInertia22;
        float[] angularX = store.angularVelocityX;
        float[] angularY = store.angularVelocityY;
        float[] angularZ = store.angularVelocityZ;
        b3Quat dq = scratch.relativeRotation;
        dq.v.set(rotationX[slot], rotationY[slot], rotationZ[slot]);
        dq.s = rotationS[slot];
        b3Quat q = scratch.q;
        b3Vec3 t1 = scratch.t1;
        b3Vec3 t2 = scratch.t2;
        b3Vec3 t3 = scratch.t3;
        b3Quat rotation = scratch.q2;
        rotation.v.set(store.baseRotationX[slot], store.baseRotationY[slot],
                store.baseRotationZ[slot]);
        rotation.s = store.baseRotationS[slot];
        crossInto(t1, dq.v, rotation.v);
        mulAddInto(t2, t1, dq.s, rotation.v);
        mulAddInto(t3, t2, rotation.s, dq.v);
        q.v.set(t3);
        q.s = dq.s * rotation.s - b3Dot(dq.v, rotation.v);

        float i00 = inertia00[slot];
        float i01 = inertia01[slot];
        float i02 = inertia02[slot];
        float i11 = inertia11[slot];
        float i12 = inertia12[slot];
        float i22 = inertia22[slot];
        b3Vec3 worldOmega = scratch.delta;
        worldOmega.set(angularX[slot], angularY[slot], angularZ[slot]);
        b3Vec3 omega1 = scratch.omega1;
        b3Vec3 omega2 = scratch.omega2;
        invRotateInto(omega1, q, worldOmega, scratch);
        omega2.set(omega1);
        float w1 = omega2.x;
        float w2 = omega2.y;
        float w3 = omega2.z;
        float iw1 = i00 * w1 + i01 * w2 + i02 * w3;
        float iw2 = i01 * w1 + i11 * w2 + i12 * w3;
        float iw3 = i02 * w1 + i12 * w2 + i22 * w3;
        b3Vec3 delta = scratch.delta;
        delta.set(omega2.x - omega1.x, omega2.y - omega1.y, omega2.z - omega1.z);
        b3Vec3 residual = scratch.residual;
        residual.set(
                i00 * delta.x + i01 * delta.y + i02 * delta.z + h * (w2 * iw3 - w3 * iw2),
                i01 * delta.x + i11 * delta.y + i12 * delta.z + h * (w3 * iw1 - w1 * iw3),
                i02 * delta.x + i12 * delta.y + i22 * delta.z + h * (w1 * iw2 - w2 * iw1));
        b3Matrix3 jacobian = scratch.jacobian;
        jacobian.cx.set(i00 + h * (w2 * i02 - w3 * i01), i01 + h * (w3 * i00 - w1 * i02 - iw3),
                i02 + h * (w1 * i01 - w2 * i00 + iw2));
        jacobian.cy.set(i01 + h * (w2 * i12 - w3 * i11 + iw3), i11 + h * (w3 * i01 - w1 * i12),
                i12 + h * (w1 * i11 - w2 * i01 - iw1));
        jacobian.cz.set(i02 + h * (w2 * i22 - w3 * i12 - iw2), i12 + h * (w3 * i02 - w1 * i22 + iw1),
                i22 + h * (w1 * i12 - w2 * i02));
        b3Vec3 solution = scratch.solution;
        solve3Into(solution, jacobian, residual, scratch);
        omega2.set(omega2.x - solution.x, omega2.y - solution.y, omega2.z - solution.z);
        rotateInto(worldOmega, q, omega2, scratch);
        angularX[slot] = worldOmega.x;
        angularY[slot] = worldOmega.y;
        angularZ[slot] = worldOmega.z;
    }

    private static void parallelFor(WorldSlot world, int itemCount, int minRange,
            ParallelForCallback callback, Object context, String name) {
        if (itemCount <= 0) {
            return;
        }
        int range = b3MaxInt(1, minRange);
        int maxBlockCount = (world.broadPhase.trees[b3_dynamicBody].version == B3PairedTree.VERSION ? 32 : 4)
                * world.workerCount;
        int blockSize = itemCount <= range * maxBlockCount
                ? range
                : (itemCount + maxBlockCount - 1) / maxBlockCount;
        int blockCount = (itemCount + blockSize - 1) / blockSize;
        int taskCount = b3MinInt(world.workerCount, blockCount);
        ParallelForShared shared = new ParallelForShared(itemCount, blockCount, blockSize, callback, context);
        if (world.stagedStep != null) {
            for (int i = 0; i < taskCount; ++i) {
                world.stagedStep.add(world.stagedStep.type, B3WorldPort::runParallelTask,
                        new ParallelForTask(shared, i));
            }
            return;
        }
        Object[] handles = new Object[taskCount];
        for (int i = 0; i < taskCount; ++i) {
            ParallelForTask task = new ParallelForTask(shared, i);
            if (world.taskCount < B3_MAX_TASKS) {
                handles[i] = world.enqueueTask.invoke(B3WorldPort::runParallelTask, task,
                        world.userTaskContext, name);
                world.taskCount++;
            } else {
                runParallelTask(task);
            }
        }
        for (Object handle : handles) {
            if (handle != null) {
                world.finishTask.invoke(handle, world.userTaskContext);
            }
        }
    }

    private static void runParallelTask(Object context) {
        ParallelForTask task = (ParallelForTask) context;
        ParallelForShared shared = task.shared;
        for (;;) {
            int block = shared.nextBlock.getAndIncrement();
            if (block >= shared.blockCount) {
                return;
            }
            int start = block * shared.blockSize;
            int end = b3MinInt(start + shared.blockSize, shared.itemCount);
            shared.callback.invoke(start, end, task.workerIndex, shared.context);
        }
    }

    private static void applyGyroscopicTorque(SolverState state, float h, SolverScratch scratch) {
        BodySlot body = state.body;
        if (!body.enableGyroscopicTorque) {
            return;
        }
        b3Quat q = scratch.q;
        b3Vec3 t1 = scratch.t1;
        b3Vec3 t2 = scratch.t2;
        b3Vec3 t3 = scratch.t3;
        b3Quat dq = state.deltaRotation;
        b3Quat rotation = body.rotation;
        crossInto(t1, dq.v, rotation.v);
        mulAddInto(t2, t1, dq.s, rotation.v);
        mulAddInto(t3, t2, rotation.s, dq.v);
        q.v.set(t3);
        q.s = dq.s * rotation.s - b3Dot(dq.v, rotation.v);

        b3Matrix3 inertia = body.gyroInertia;
        b3Vec3 omega1 = scratch.omega1;
        b3Vec3 omega2 = scratch.omega2;
        invRotateInto(omega1, q, state.angularVelocity, scratch);
        omega2.set(omega1);
        float i00 = inertia.cx.x;
        float i01 = inertia.cy.x;
        float i02 = inertia.cz.x;
        float i11 = inertia.cy.y;
        float i12 = inertia.cz.y;
        float i22 = inertia.cz.z;
        float w1 = omega2.x;
        float w2 = omega2.y;
        float w3 = omega2.z;
        float iw1 = i00 * w1 + i01 * w2 + i02 * w3;
        float iw2 = i01 * w1 + i11 * w2 + i12 * w3;
        float iw3 = i02 * w1 + i12 * w2 + i22 * w3;
        b3Vec3 delta = scratch.delta;
        delta.set(omega2.x - omega1.x, omega2.y - omega1.y, omega2.z - omega1.z);
        b3Vec3 residual = scratch.residual;
        residual.set(
                i00 * delta.x + i01 * delta.y + i02 * delta.z + h * (w2 * iw3 - w3 * iw2),
                i01 * delta.x + i11 * delta.y + i12 * delta.z + h * (w3 * iw1 - w1 * iw3),
                i02 * delta.x + i12 * delta.y + i22 * delta.z + h * (w1 * iw2 - w2 * iw1));
        b3Matrix3 jacobian = scratch.jacobian;
        jacobian.cx.set(i00 + h * (w2 * i02 - w3 * i01), i01 + h * (w3 * i00 - w1 * i02 - iw3),
                i02 + h * (w1 * i01 - w2 * i00 + iw2));
        jacobian.cy.set(i01 + h * (w2 * i12 - w3 * i11 + iw3), i11 + h * (w3 * i01 - w1 * i12),
                i12 + h * (w1 * i11 - w2 * i01 - iw1));
        jacobian.cz.set(i02 + h * (w2 * i22 - w3 * i12 - iw2), i12 + h * (w3 * i02 - w1 * i22 + iw1),
                i22 + h * (w1 * i12 - w2 * i02));
        b3Vec3 solution = scratch.solution;
        solve3Into(solution, jacobian, residual, scratch);
        omega2.set(omega2.x - solution.x, omega2.y - solution.y, omega2.z - solution.z);
        rotateInto(state.angularVelocity, q, omega2, scratch);
    }

    private static void crossInto(b3Vec3 out, b3Vec3 a, b3Vec3 b) {
        out.set(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    private static void copyQuatInto(b3Quat out, b3Quat value) {
        out.v.set(value.v);
        out.s = value.s;
    }

    private static void setWorldTransform(b3WorldTransform out, BodySlot body) {
        out.p.set(body.position);
        copyQuatInto(out.q, body.rotation);
    }

    private static void invMulWorldTransformsInto(b3Transform out, b3WorldTransform a,
            b3WorldTransform b, SolverScratch scratch) {
        scratch.relativeDelta.set(b.p.x - a.p.x, b.p.y - a.p.y, b.p.z - a.p.z);
        invRotateInto(out.p, a.q, scratch.relativeDelta, scratch);
        invMulQuatInto(out.q, a.q, b.q, scratch);
    }

    private static void mulQuatInto(b3Quat out, b3Quat a, b3Quat b, SolverScratch scratch) {
        crossInto(scratch.t1, a.v, b.v);
        mulAddInto(scratch.t2, scratch.t1, a.s, b.v);
        mulAddInto(scratch.t3, scratch.t2, b.s, a.v);
        out.v.set(scratch.t3);
        out.s = a.s * b.s - b3Dot(a.v, b.v);
    }

    private static void normalizeMulQuatInto(b3Quat out, b3Quat a, b3Quat b,
            SolverScratch scratch) {
        b3Quat product = scratch.q;
        mulQuatInto(product, a, b, scratch);
        float lengthSquared = b3DotQuat(product, product);
        if (lengthSquared > 1000.0f * Float.MIN_NORMAL) {
            float scale = 1.0f / (float) Math.sqrt(lengthSquared);
            out.v.set(scale * product.v.x, scale * product.v.y, scale * product.v.z);
            out.s = scale * product.s;
        } else {
            out.v.set(0.0f, 0.0f, 0.0f);
            out.s = 1.0f;
        }
    }

    private static void invMulQuatInto(b3Quat out, b3Quat a, b3Quat b, SolverScratch scratch) {
        crossInto(scratch.t1, b.v, a.v);
        mulAddInto(scratch.t2, scratch.t1, a.s, b.v);
        mulSubInto(scratch.t3, scratch.t2, b.s, a.v);
        out.v.set(scratch.t3);
        out.s = a.s * b.s + b3Dot(a.v, b.v);
    }

    private static void makeMatrixFromQuatInto(b3Matrix3 out, b3Quat q) {
        float xx = q.v.x * q.v.x;
        float yy = q.v.y * q.v.y;
        float zz = q.v.z * q.v.z;
        float xy = q.v.x * q.v.y;
        float xz = q.v.x * q.v.z;
        float xw = q.v.x * q.s;
        float yz = q.v.y * q.v.z;
        float yw = q.v.y * q.s;
        float zw = q.v.z * q.s;
        out.cx.set(1.0f - 2.0f * (yy + zz), 2.0f * (xy + zw), 2.0f * (xz - yw));
        out.cy.set(2.0f * (xy - zw), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + xw));
        out.cz.set(2.0f * (xz + yw), 2.0f * (yz - xw), 1.0f - 2.0f * (xx + yy));
    }

    private static void mulMatrixVectorInto(b3Vec3 out, b3Matrix3 matrix, b3Vec3 value) {
        out.set(matrix.cx.x * value.x + matrix.cy.x * value.y + matrix.cz.x * value.z,
                matrix.cx.y * value.x + matrix.cy.y * value.y + matrix.cz.y * value.z,
                matrix.cx.z * value.x + matrix.cy.z * value.y + matrix.cz.z * value.z);
    }

    private static void mulAddInto(b3Vec3 out, b3Vec3 a, float scale, b3Vec3 b) {
        out.set(a.x + scale * b.x, a.y + scale * b.y, a.z + scale * b.z);
    }

    private static void mulSubInto(b3Vec3 out, b3Vec3 a, float scale, b3Vec3 b) {
        out.set(a.x - scale * b.x, a.y - scale * b.y, a.z - scale * b.z);
    }

    private static void invRotateInto(b3Vec3 out, b3Quat q, b3Vec3 value, SolverScratch scratch) {
        crossInto(scratch.t1, q.v, value);
        mulSubInto(scratch.t2, scratch.t1, q.s, value);
        crossInto(scratch.t3, q.v, scratch.t2);
        mulAddInto(out, value, 2.0f, scratch.t3);
    }

    private static void rotateInto(b3Vec3 out, b3Quat q, b3Vec3 value, SolverScratch scratch) {
        crossInto(scratch.t1, q.v, value);
        mulAddInto(scratch.t2, scratch.t1, q.s, value);
        crossInto(scratch.t3, q.v, scratch.t2);
        mulAddInto(out, value, 2.0f, scratch.t3);
    }

    private static void invertMatrixInto(b3Matrix3 out, b3Matrix3 matrix, SolverScratch scratch) {
        crossInto(scratch.crossA, matrix.cy, matrix.cz);
        float det = b3Dot(matrix.cx, scratch.crossA);
        if (b3AbsFloat(det) <= 1000.0f * Float.MIN_NORMAL) {
            out.cx.set(0, 0, 0);
            out.cy.set(0, 0, 0);
            out.cz.set(0, 0, 0);
            return;
        }
        float invDet = 1.0f / det;
        crossInto(scratch.crossA, matrix.cy, matrix.cz);
        crossInto(scratch.crossB, matrix.cz, matrix.cx);
        crossInto(scratch.crossC, matrix.cx, matrix.cy);
        scratch.crossA.set(invDet * scratch.crossA.x, invDet * scratch.crossA.y, invDet * scratch.crossA.z);
        scratch.crossB.set(invDet * scratch.crossB.x, invDet * scratch.crossB.y, invDet * scratch.crossB.z);
        scratch.crossC.set(invDet * scratch.crossC.x, invDet * scratch.crossC.y, invDet * scratch.crossC.z);
        out.cx.set(scratch.crossA.x, scratch.crossB.x, scratch.crossC.x);
        out.cy.set(scratch.crossA.y, scratch.crossB.y, scratch.crossC.y);
        out.cz.set(scratch.crossA.z, scratch.crossB.z, scratch.crossC.z);
    }

    private static void solve3Into(b3Vec3 out, b3Matrix3 matrix, b3Vec3 value, SolverScratch scratch) {
        crossInto(scratch.crossA, matrix.cy, matrix.cz);
        float det = b3Dot(matrix.cx, scratch.crossA);
        if (b3AbsFloat(det) <= 1000.0f * Float.MIN_NORMAL) {
            out.set(0, 0, 0);
            return;
        }
        float invDet = 1.0f / det;
        float x = invDet * b3Dot(scratch.crossA, value);
        crossInto(scratch.crossB, matrix.cz, matrix.cx);
        float y = invDet * b3Dot(scratch.crossB, value);
        crossInto(scratch.crossC, matrix.cx, matrix.cy);
        float z = invDet * b3Dot(scratch.crossC, value);
        out.set(x, y, z);
    }

    static void warmStartContactsScalar(ContactConstraint[] constraints, int start, int end) {
        for (int constraintIndex = start; constraintIndex < end; ++constraintIndex) {
            ContactConstraint c = constraints[constraintIndex];
            if (c.current) {
                B3CurrentContactSolver.warmStart(c);
                continue;
            }
            for (int manifoldIndex = 0; manifoldIndex < c.manifolds.length; ++manifoldIndex) {
                ManifoldConstraint mc = c.manifolds[manifoldIndex];
                for (int pointIndex = 0; pointIndex < mc.points.length; ++pointIndex) {
                    ConstraintPoint cp = mc.points[pointIndex];
                    applyLinearImpulse(c, cp.rA, cp.rB, cp.normalImpulse * mc.normal.x,
                            cp.normalImpulse * mc.normal.y, cp.normalImpulse * mc.normal.z);
                }
                float frictionX = mc.frictionImpulse.x * mc.tangent1.x
                        + mc.frictionImpulse.y * mc.tangent2.x;
                float frictionY = mc.frictionImpulse.x * mc.tangent1.y
                        + mc.frictionImpulse.y * mc.tangent2.y;
                float frictionZ = mc.frictionImpulse.x * mc.tangent1.z
                        + mc.frictionImpulse.y * mc.tangent2.z;
                applyLinearImpulse(c, mc.originA, mc.originB, frictionX, frictionY, frictionZ);
                applyAngularImpulse(c, mc.twistImpulse * mc.normal.x,
                        mc.twistImpulse * mc.normal.y, mc.twistImpulse * mc.normal.z);
                applyAngularImpulse(c, mc.rollingImpulse);
            }
        }
    }

    static void solveContactsScalar(WorldSlot world, ContactConstraint[] constraints, int start, int end,
            float invH, boolean useBias) {
        for (int constraintIndex = start; constraintIndex < end; ++constraintIndex) {
            ContactConstraint c = constraints[constraintIndex];
            if (c.current && c.wide) {
                B3CurrentContactSolver.solve(world, c, invH, useBias);
                continue;
            }
            b3Vec3 dpA = c.stateA == null ? SOLVER_ZERO : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? SOLVER_ZERO : c.stateB.deltaPosition;
            b3Quat dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
            b3Quat dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
            float dpX = dpB.x - dpA.x;
            float dpY = dpB.y - dpA.y;
            float dpZ = dpB.z - dpA.z;
            for (int manifoldIndex = 0; manifoldIndex < c.manifolds.length; ++manifoldIndex) {
                ManifoldConstraint mc = c.manifolds[manifoldIndex];
                float totalNormalImpulse = 0.0f;
                float totalTwistLimit = 0.0f;
                for (int pointIndex = 0; pointIndex < mc.points.length; ++pointIndex) {
                    ConstraintPoint cp = mc.points[pointIndex];
                    float t1Ax = dqA.v.y * cp.rA.z - dqA.v.z * cp.rA.y;
                    float t1Ay = dqA.v.z * cp.rA.x - dqA.v.x * cp.rA.z;
                    float t1Az = dqA.v.x * cp.rA.y - dqA.v.y * cp.rA.x;
                    float t2Ax = t1Ax + dqA.s * cp.rA.x;
                    float t2Ay = t1Ay + dqA.s * cp.rA.y;
                    float t2Az = t1Az + dqA.s * cp.rA.z;
                    float t3Ax = dqA.v.y * t2Az - dqA.v.z * t2Ay;
                    float t3Ay = dqA.v.z * t2Ax - dqA.v.x * t2Az;
                    float t3Az = dqA.v.x * t2Ay - dqA.v.y * t2Ax;
                    float rotatedAx = cp.rA.x + 2.0f * t3Ax;
                    float rotatedAy = cp.rA.y + 2.0f * t3Ay;
                    float rotatedAz = cp.rA.z + 2.0f * t3Az;
                    float t1Bx = dqB.v.y * cp.rB.z - dqB.v.z * cp.rB.y;
                    float t1By = dqB.v.z * cp.rB.x - dqB.v.x * cp.rB.z;
                    float t1Bz = dqB.v.x * cp.rB.y - dqB.v.y * cp.rB.x;
                    float t2Bx = t1Bx + dqB.s * cp.rB.x;
                    float t2By = t1By + dqB.s * cp.rB.y;
                    float t2Bz = t1Bz + dqB.s * cp.rB.z;
                    float t3Bx = dqB.v.y * t2Bz - dqB.v.z * t2By;
                    float t3By = dqB.v.z * t2Bx - dqB.v.x * t2Bz;
                    float t3Bz = dqB.v.x * t2By - dqB.v.y * t2Bx;
                    float rotatedBx = cp.rB.x + 2.0f * t3Bx;
                    float rotatedBy = cp.rB.y + 2.0f * t3By;
                    float rotatedBz = cp.rB.z + 2.0f * t3Bz;
                    float dsX = dpX + (rotatedBx - rotatedAx);
                    float dsY = dpY + (rotatedBy - rotatedAy);
                    float dsZ = dpZ + (rotatedBz - rotatedAz);
                    float separation = dsX * mc.normal.x + dsY * mc.normal.y + dsZ * mc.normal.z
                            + cp.baseSeparation;
                    float velocityBias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (separation > 0.0f) {
                        velocityBias = separation * invH;
                    } else if (useBias) {
                        float softBias = c.softness.massScale * c.softness.biasRate * separation;
                        velocityBias = c.wide ? wideMax(softBias, -world.contactSpeed)
                                : b3MaxFloat(softBias, -world.contactSpeed);
                        massScale = c.softness.massScale;
                        impulseScale = c.softness.impulseScale;
                    }
                    float vn = relativeVelocityAlong(c, cp.rA, cp.rB, mc.normal);
                    float candidateImpulse;
                    if (c.wide) {
                        float negImpulse = cp.normalMass * (massScale * vn + velocityBias)
                                + impulseScale * cp.normalImpulse;
                        candidateImpulse = cp.normalImpulse - negImpulse;
                    } else {
                        float deltaImpulse = -cp.normalMass * (massScale * vn + velocityBias)
                                - impulseScale * cp.normalImpulse;
                        candidateImpulse = cp.normalImpulse + deltaImpulse;
                    }
                    float newImpulse = c.wide ? wideMax(candidateImpulse, 0.0f)
                            : b3MaxFloat(candidateImpulse, 0.0f);
                    float deltaImpulse;
                    deltaImpulse = newImpulse - cp.normalImpulse;
                    cp.normalImpulse = newImpulse;
                    if (!c.current || !useBias) {
                        cp.totalNormalImpulse += newImpulse;
                    }
                    totalNormalImpulse += newImpulse;
                    totalTwistLimit += cp.leverArm * newImpulse;
                    applyLinearImpulse(c, cp.rA, cp.rB, deltaImpulse * mc.normal.x,
                            deltaImpulse * mc.normal.y, deltaImpulse * mc.normal.z);
                }
                if (useBias) {
                    continue;
                }

                if (!c.wide) {
                    b3Vec3 angularA = c.stateA == null ? SOLVER_ZERO : c.stateA.angularVelocity;
                    b3Vec3 angularB = c.stateB == null ? SOLVER_ZERO : c.stateB.angularVelocity;
                    float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                            + mc.normal.y * (angularB.y - angularA.y)
                            + mc.normal.z * (angularB.z - angularA.z);
                    float maxTwist = c.friction * totalTwistLimit;
                    float oldTwist = mc.twistImpulse;
                    float deltaTwist = -mc.twistMass * twistSpeed;
                    float nextTwist = oldTwist + deltaTwist;
                    mc.twistImpulse = b3ClampFloat(nextTwist, -maxTwist, maxTwist);
                    float appliedTwist = mc.twistImpulse - oldTwist;
                    applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                            appliedTwist * mc.normal.z);
                }

                if (c.rollingResistance > 0.0f) {
                    b3Vec3 old = mc.rollingImpulse;
                    b3Vec3 delta;
                    if (c.wide) {
                        b3Vec3 relativeAngularVelocity = b3Sub(angularVelocity(c.stateA),
                                angularVelocity(c.stateB));
                        delta = mulSymmetric(c.rollingMass, relativeAngularVelocity);
                    } else {
                        b3Vec3 relativeAngularVelocity = b3Sub(angularVelocity(c.stateB),
                                angularVelocity(c.stateA));
                        delta = b3Neg(b3MulMV(c.rollingMass, relativeAngularVelocity));
                    }
                    mc.rollingImpulse = b3Add(old, delta);
                    float maxImpulse = c.rollingResistance * totalNormalImpulse;
                    float lengthSquared = b3LengthSquared(mc.rollingImpulse);
                    if (lengthSquared > Math.ulp(1.0f) + maxImpulse * maxImpulse) {
                        float denominator = (float) Math.sqrt(lengthSquared)
                                + (c.wide ? Math.ulp(1.0f) : 0.0f);
                        float scale = maxImpulse / denominator;
                        mc.rollingImpulse = b3MulSV(scale, mc.rollingImpulse);
                    }
                    applyAngularImpulse(c, b3Sub(mc.rollingImpulse, old));
                }

                if (c.wide) {
                    b3Vec3 angularA = c.stateA == null ? SOLVER_ZERO : c.stateA.angularVelocity;
                    b3Vec3 angularB = c.stateB == null ? SOLVER_ZERO : c.stateB.angularVelocity;
                    float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                            + mc.normal.y * (angularB.y - angularA.y)
                            + mc.normal.z * (angularB.z - angularA.z);
                    float maxTwist = c.friction * totalTwistLimit;
                    float oldTwist = mc.twistImpulse;
                    float deltaTwist = -mc.twistMass * twistSpeed;
                    float nextTwist = oldTwist + deltaTwist;
                    mc.twistImpulse = symmetricWideClamp(nextTwist, maxTwist);
                    float appliedTwist = mc.twistImpulse - oldTwist;
                    applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                            appliedTwist * mc.normal.z);
                }

                b3Vec3 linearA = linearVelocity(c.stateA);
                b3Vec3 angularA = angularVelocity(c.stateA);
                b3Vec3 linearB = linearVelocity(c.stateB);
                b3Vec3 angularB = angularVelocity(c.stateB);
                // Preserve b3Add(linear, b3Cross(angular, origin)) grouping exactly. Rewriting
                // this as linear + product - product changes iterative solver results.
                float vrAx = linearA.x + (angularA.y * mc.originA.z - angularA.z * mc.originA.y);
                float vrAy = linearA.y + (angularA.z * mc.originA.x - angularA.x * mc.originA.z);
                float vrAz = linearA.z + (angularA.x * mc.originA.y - angularA.y * mc.originA.x);
                float vrBx = linearB.x + (angularB.y * mc.originB.z - angularB.z * mc.originB.y);
                float vrBy = linearB.y + (angularB.z * mc.originB.x - angularB.x * mc.originB.z);
                float vrBz = linearB.z + (angularB.x * mc.originB.y - angularB.y * mc.originB.x);
                float relativeX = vrBx - vrAx;
                float relativeY = vrBy - vrAy;
                float relativeZ = vrBz - vrAz;
                float tangentSpeedX = (relativeX * mc.tangent1.x + relativeY * mc.tangent1.y
                        + relativeZ * mc.tangent1.z) - mc.tangentVelocity1;
                float tangentSpeedY = (relativeX * mc.tangent2.x + relativeY * mc.tangent2.y
                        + relativeZ * mc.tangent2.z) - mc.tangentVelocity2;
                float tmX = mc.tangentMass.cx.x * tangentSpeedX
                        + mc.tangentMass.cy.x * tangentSpeedY;
                float tmY = mc.tangentMass.cx.y * tangentSpeedX
                        + mc.tangentMass.cy.y * tangentSpeedY;
                float deltaImpulseX = -tmX;
                float deltaImpulseY = -tmY;
                float nextX = mc.frictionImpulse.x + deltaImpulseX;
                float nextY = mc.frictionImpulse.y + deltaImpulseY;
                float maxFriction = c.friction * totalNormalImpulse;
                float lengthSquared = nextX * nextX + nextY * nextY;
                if (lengthSquared > maxFriction * maxFriction) {
                    float denominator = (float) Math.sqrt(lengthSquared)
                            + (c.wide ? Math.ulp(1.0f) : 0.0f);
                    float scale = maxFriction / denominator;
                    nextX *= scale;
                    nextY *= scale;
                }
                float deltaX = nextX - mc.frictionImpulse.x;
                float deltaY = nextY - mc.frictionImpulse.y;
                mc.frictionImpulse.x = nextX;
                mc.frictionImpulse.y = nextY;
                applyLinearImpulse(c, mc.originA, mc.originB,
                        deltaX * mc.tangent1.x + deltaY * mc.tangent2.x,
                        deltaX * mc.tangent1.y + deltaY * mc.tangent2.y,
                        deltaX * mc.tangent1.z + deltaY * mc.tangent2.z);
            }
        }
    }

    /**
     * Completes the non-bias contact pass after a backend has solved normal impulses.
     */
    static void solveContactFrictionScalar(ContactConstraint c, ManifoldConstraint mc,
            float totalNormalImpulse, float totalTwistLimit) {
        if (!c.wide) {
            b3Vec3 angularA = c.stateA == null ? SOLVER_ZERO : c.stateA.angularVelocity;
            b3Vec3 angularB = c.stateB == null ? SOLVER_ZERO : c.stateB.angularVelocity;
            float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                    + mc.normal.y * (angularB.y - angularA.y)
                    + mc.normal.z * (angularB.z - angularA.z);
            float maxTwist = c.friction * totalTwistLimit;
            float oldTwist = mc.twistImpulse;
            float deltaTwist = -mc.twistMass * twistSpeed;
            float nextTwist = oldTwist + deltaTwist;
            mc.twistImpulse = b3ClampFloat(nextTwist, -maxTwist, maxTwist);
            float appliedTwist = mc.twistImpulse - oldTwist;
            applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                    appliedTwist * mc.normal.z);
        }

        if (c.rollingResistance > 0.0f) {
            b3Vec3 old = mc.rollingImpulse;
            b3Vec3 delta;
            if (c.wide) {
                b3Vec3 relativeAngularVelocity = b3Sub(angularVelocity(c.stateA), angularVelocity(c.stateB));
                delta = mulSymmetric(c.rollingMass, relativeAngularVelocity);
            } else {
                b3Vec3 relativeAngularVelocity = b3Sub(angularVelocity(c.stateB), angularVelocity(c.stateA));
                delta = b3Neg(b3MulMV(c.rollingMass, relativeAngularVelocity));
            }
            mc.rollingImpulse = b3Add(old, delta);
            float maxImpulse = c.rollingResistance * totalNormalImpulse;
            float lengthSquared = b3LengthSquared(mc.rollingImpulse);
            if (lengthSquared > Math.ulp(1.0f) + maxImpulse * maxImpulse) {
                float denominator = (float) Math.sqrt(lengthSquared)
                        + (c.wide ? Math.ulp(1.0f) : 0.0f);
                float scale = maxImpulse / denominator;
                mc.rollingImpulse = b3MulSV(scale, mc.rollingImpulse);
            }
            applyAngularImpulse(c, b3Sub(mc.rollingImpulse, old));
        }

        if (c.wide) {
            b3Vec3 angularA = c.stateA == null ? SOLVER_ZERO : c.stateA.angularVelocity;
            b3Vec3 angularB = c.stateB == null ? SOLVER_ZERO : c.stateB.angularVelocity;
            float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                    + mc.normal.y * (angularB.y - angularA.y)
                    + mc.normal.z * (angularB.z - angularA.z);
            float maxTwist = c.friction * totalTwistLimit;
            float oldTwist = mc.twistImpulse;
            float deltaTwist = -mc.twistMass * twistSpeed;
            float nextTwist = oldTwist + deltaTwist;
            mc.twistImpulse = symmetricWideClamp(nextTwist, maxTwist);
            float appliedTwist = mc.twistImpulse - oldTwist;
            applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                    appliedTwist * mc.normal.z);
        }

        b3Vec3 linearA = linearVelocity(c.stateA);
        b3Vec3 angularA = angularVelocity(c.stateA);
        b3Vec3 linearB = linearVelocity(c.stateB);
        b3Vec3 angularB = angularVelocity(c.stateB);
        float vrAx = linearA.x + (angularA.y * mc.originA.z - angularA.z * mc.originA.y);
        float vrAy = linearA.y + (angularA.z * mc.originA.x - angularA.x * mc.originA.z);
        float vrAz = linearA.z + (angularA.x * mc.originA.y - angularA.y * mc.originA.x);
        float vrBx = linearB.x + (angularB.y * mc.originB.z - angularB.z * mc.originB.y);
        float vrBy = linearB.y + (angularB.z * mc.originB.x - angularB.x * mc.originB.z);
        float vrBz = linearB.z + (angularB.x * mc.originB.y - angularB.y * mc.originB.x);
        float relativeX = vrBx - vrAx;
        float relativeY = vrBy - vrAy;
        float relativeZ = vrBz - vrAz;
        float tangentSpeedX = (relativeX * mc.tangent1.x + relativeY * mc.tangent1.y
                + relativeZ * mc.tangent1.z) - mc.tangentVelocity1;
        float tangentSpeedY = (relativeX * mc.tangent2.x + relativeY * mc.tangent2.y
                + relativeZ * mc.tangent2.z) - mc.tangentVelocity2;
        float tmX = mc.tangentMass.cx.x * tangentSpeedX
                + mc.tangentMass.cy.x * tangentSpeedY;
        float tmY = mc.tangentMass.cx.y * tangentSpeedX
                + mc.tangentMass.cy.y * tangentSpeedY;
        float nextX = mc.frictionImpulse.x - tmX;
        float nextY = mc.frictionImpulse.y - tmY;
        float maxFriction = c.friction * totalNormalImpulse;
        float lengthSquared = nextX * nextX + nextY * nextY;
        if (lengthSquared > maxFriction * maxFriction) {
            float denominator = (float) Math.sqrt(lengthSquared)
                    + (c.wide ? Math.ulp(1.0f) : 0.0f);
            float scale = maxFriction / denominator;
            nextX *= scale;
            nextY *= scale;
        }
        float deltaX = nextX - mc.frictionImpulse.x;
        float deltaY = nextY - mc.frictionImpulse.y;
        mc.frictionImpulse.x = nextX;
        mc.frictionImpulse.y = nextY;
        applyLinearImpulse(c, mc.originA, mc.originB,
                deltaX * mc.tangent1.x + deltaY * mc.tangent2.x,
                deltaX * mc.tangent1.y + deltaY * mc.tangent2.y,
                deltaX * mc.tangent1.z + deltaY * mc.tangent2.z);
    }

    private static void integratePositionsRange(WorldSlot world, SolverState[] states,
            SolverBodyStore bodyStore, boolean useBodyStore,
            float h, float dt, int start, int end) {
        if (useBodyStore) {
            if (SOLVER_BACKEND.integratePositions(world, states, bodyStore, h, dt, start, end)) {
                return;
            }
            integratePositionsSoaRange(world, states, bodyStore, h, dt, start, end);
            return;
        }
        float maxLinearSquared = world.maximumLinearSpeed * world.maximumLinearSpeed;
        float maxAngular = (0.25f * B3_PI) * world.lastInvDt;
        float maxAngularSquared = maxAngular * maxAngular;
        SolverScratch scratch = SOLVER_SCRATCH.get();
        for (int stateIndex = start; stateIndex < end; ++stateIndex) {
            SolverState state = states[stateIndex];
            if (state == null) {
                continue;
            }
            BodySlot body = state.body;
            b3Vec3 v = state.linearVelocity;
            b3Vec3 w = state.angularVelocity;
            if (body.motionLocks.linearX) {
                v.x = 0;
            }
            if (body.motionLocks.linearY) {
                v.y = 0;
            }
            if (body.motionLocks.linearZ) {
                v.z = 0;
            }
            if (body.motionLocks.angularX) {
                w.x = 0;
            }
            if (body.motionLocks.angularY) {
                w.y = 0;
            }
            if (body.motionLocks.angularZ) {
                w.z = 0;
            }
            if (b3LengthSquared(v) > maxLinearSquared) {
                v = b3MulSV(world.maximumLinearSpeed / b3Length(v), v);
                state.speedCapped = true;
            }
            if (!body.allowFastRotation && b3LengthSquared(w) > maxAngularSquared) {
                w = b3MulSV(maxAngular / b3Length(w), w);
                state.speedCapped = true;
            }
            state.linearVelocity = v;
            state.angularVelocity = w;
            state.deltaPosition.x = state.deltaPosition.x + h * v.x;
            state.deltaPosition.y = state.deltaPosition.y + h * v.y;
            state.deltaPosition.z = state.deltaPosition.z + h * v.z;
            integrateRotationInPlace(state.deltaRotation, h, w, scratch);
        }
    }

    static void integratePositionsSoaRange(WorldSlot world, SolverState[] states,
            SolverBodyStore store, float h, float dt,
            int start, int end) {
        float maxLinearSquared = world.maximumLinearSpeed * world.maximumLinearSpeed;
        float maxAngular = (0.25f * B3_PI) * world.lastInvDt;
        float maxAngularSquared = maxAngular * maxAngular;
        SolverScratch scratch = SOLVER_SCRATCH.get();
        int[] bodyFlags = store.bodyFlags;
        for (int stateIndex = start; stateIndex < end; ++stateIndex) {
            int slot = stateIndex + 1;
            int flags = bodyFlags[slot];
            if ((flags & 1) == 0) {
                continue;
            }
            float vx = store.linearVelocityX[slot];
            float vy = store.linearVelocityY[slot];
            float vz = store.linearVelocityZ[slot];
            float wx = store.angularVelocityX[slot];
            float wy = store.angularVelocityY[slot];
            float wz = store.angularVelocityZ[slot];
            if ((flags & (1 << 1)) != 0) {
                vx = 0.0f;
            }
            if ((flags & (1 << 2)) != 0) {
                vy = 0.0f;
            }
            if ((flags & (1 << 3)) != 0) {
                vz = 0.0f;
            }
            if ((flags & (1 << 4)) != 0) {
                wx = 0.0f;
            }
            if ((flags & (1 << 5)) != 0) {
                wy = 0.0f;
            }
            if ((flags & (1 << 6)) != 0) {
                wz = 0.0f;
            }
            float linearSquared = vx * vx + vy * vy + vz * vz;
            if (linearSquared > maxLinearSquared) {
                float scale = world.maximumLinearSpeed / (float) Math.sqrt(linearSquared);
                vx = scale * vx;
                vy = scale * vy;
                vz = scale * vz;
                states[stateIndex].speedCapped = true;
            }
            float angularSquared = wx * wx + wy * wy + wz * wz;
            if ((flags & (1 << 7)) == 0 && angularSquared > maxAngularSquared) {
                float scale = maxAngular / (float) Math.sqrt(angularSquared);
                wx = scale * wx;
                wy = scale * wy;
                wz = scale * wz;
                states[stateIndex].speedCapped = true;
            }
            store.linearVelocityX[slot] = vx;
            store.linearVelocityY[slot] = vy;
            store.linearVelocityZ[slot] = vz;
            store.angularVelocityX[slot] = wx;
            store.angularVelocityY[slot] = wy;
            store.angularVelocityZ[slot] = wz;
            store.deltaPositionX[slot] = store.deltaPositionX[slot] + h * vx;
            store.deltaPositionY[slot] = store.deltaPositionY[slot] + h * vy;
            store.deltaPositionZ[slot] = store.deltaPositionZ[slot] + h * vz;
            b3Quat rotation = scratch.relativeRotation;
            rotation.v.set(store.deltaRotationX[slot], store.deltaRotationY[slot],
                    store.deltaRotationZ[slot]);
            rotation.s = store.deltaRotationS[slot];
            b3Vec3 angular = scratch.omega1;
            angular.set(wx, wy, wz);
            integrateRotationInPlace(rotation, h, angular, scratch);
            store.deltaRotationX[slot] = rotation.v.x;
            store.deltaRotationY[slot] = rotation.v.y;
            store.deltaRotationZ[slot] = rotation.v.z;
            store.deltaRotationS[slot] = rotation.s;
        }
    }

    private static void integrateRotationInPlace(b3Quat rotation, float h, b3Vec3 angularVelocity,
            SolverScratch scratch) {
        // Match b3IntegrateRotation's two distinct scalar multiplications and quaternion
        // multiply before writing back into the persistent rotation.
        b3Quat increment = scratch.q2;
        scratch.deltaRotation.set(h * angularVelocity.x, h * angularVelocity.y, h * angularVelocity.z);
        increment.v.set(0.5f * scratch.deltaRotation.x, 0.5f * scratch.deltaRotation.y,
                0.5f * scratch.deltaRotation.z);
        increment.s = 0.0f;
        b3Quat derivative = scratch.q;
        crossInto(scratch.t1, increment.v, rotation.v);
        mulAddInto(scratch.t2, scratch.t1, increment.s, rotation.v);
        mulAddInto(scratch.t3, scratch.t2, rotation.s, increment.v);
        derivative.v.set(scratch.t3);
        derivative.s = increment.s * rotation.s - b3Dot(increment.v, rotation.v);
        float x = rotation.v.x + derivative.v.x;
        float y = rotation.v.y + derivative.v.y;
        float z = rotation.v.z + derivative.v.z;
        float s = rotation.s + derivative.s;
        float lengthSquared = x * x + y * y + z * z + s * s;
        if (lengthSquared > 1000.0f * Float.MIN_NORMAL) {
            float scale = 1.0f / (float) Math.sqrt(lengthSquared);
            rotation.v.set(scale * x, scale * y, scale * z);
            rotation.s = scale * s;
        } else {
            rotation.v.set(0.0f, 0.0f, 0.0f);
            rotation.s = 1.0f;
        }
    }

    static void applyRestitutionScalar(WorldSlot world, ContactConstraint[] constraints, int start, int end) {
        for (int ci = start; ci < end; ++ci) {
            ContactConstraint c = constraints[ci];
            if (c.current) {
                B3CurrentContactSolver.restitution(world, c);
                continue;
            }
            if (c.restitution == 0.0f) {
                continue;
            }
            for (int mi = 0; mi < c.manifolds.length; ++mi) {
                ManifoldConstraint mc = c.manifolds[mi];
                for (int pi = 0; pi < mc.points.length; ++pi) {
                    ConstraintPoint cp = mc.points[pi];
                    if (cp.relativeVelocity > -world.restitutionThreshold || cp.totalNormalImpulse == 0.0f) {
                        continue;
                    }
                    float vn = relativeVelocityAlong(c, cp.rA, cp.rB, mc.normal);
                    float negImpulse = cp.normalMass * (vn + c.restitution * cp.relativeVelocity);
                    float next = b3MaxFloat(cp.normalImpulse - negImpulse, 0.0f);
                    float impulse = next - cp.normalImpulse;
                    cp.normalImpulse = next;
                    cp.totalNormalImpulse += impulse;
                    applyLinearImpulse(c, cp.rA, cp.rB, impulse * mc.normal.x, impulse * mc.normal.y,
                            impulse * mc.normal.z);
                }
            }
        }
    }

    static void storeImpulsesScalar(ContactConstraint[] constraints, int start, int end) {
        for (int ci = start; ci < end; ++ci) {
            ContactConstraint c = constraints[ci];
            for (int mi = 0; mi < c.manifolds.length; ++mi) {
                ManifoldConstraint mc = c.manifolds[mi];
                b3Manifold m = mc.manifold;
                m.twistImpulse = mc.twistImpulse;
                m.frictionImpulse.set(
                        mc.frictionImpulse.x * mc.tangent1.x + mc.frictionImpulse.y * mc.tangent2.x,
                        mc.frictionImpulse.x * mc.tangent1.y + mc.frictionImpulse.y * mc.tangent2.y,
                        mc.frictionImpulse.x * mc.tangent1.z + mc.frictionImpulse.y * mc.tangent2.z);
                m.rollingImpulse.set(mc.rollingImpulse);
                for (int i = 0; i < mc.points.length; ++i) {
                    ConstraintPoint cp = mc.points[i];
                    b3ManifoldPoint mp = m.points[i];
                    mp.normalImpulse = cp.normalImpulse;
                    mp.totalNormalImpulse = cp.totalNormalImpulse;
                    mp.normalVelocity = c.current && !c.enableHitEvents ? 0 : cp.relativeVelocity;
                }
            }
        }
    }

    private static void generateHitEvents(WorldSlot world) {
        for (ContactSlot contact : world.contacts) {
            if (contact == null || !contact.alive || !contact.touching || !contact.enableHitEvents
                    || contact.manifolds == null) {
                continue;
            }
            ShapeSlot shapeA = world.shapes.get(contact.shapeA);
            ShapeSlot shapeB = world.shapes.get(contact.shapeB);
            BodySlot bodyA = world.bodies.get(shapeA.bodyIndex);
            BodySlot bodyB = world.bodies.get(shapeB.bodyIndex);
            b3Pos midCenter = b3LerpPosition(bodyA.worldCenter, bodyB.worldCenter, .5f);
            float best = world.hitEventThreshold;
            b3Manifold bestManifold = null;
            b3ManifoldPoint bestPoint = null;
            for (b3Manifold manifold : contact.manifolds) {
                for (int i = 0; i < manifold.pointCount; ++i) {
                    b3ManifoldPoint point = manifold.points[i];
                    float approach = -point.normalVelocity;
                    if (approach > best && point.totalNormalImpulse > 0.0f) {
                        best = approach;
                        bestManifold = manifold;
                        bestPoint = point;
                    }
                }
            }
            if (bestPoint == null) {
                continue;
            }
            b3ContactHitEvent event = new b3ContactHitEvent();
            event.shapeIdA = new b3ShapeId(shapeA.index + 1, world.index, shapeA.generation);
            event.shapeIdB = new b3ShapeId(shapeB.index + 1, world.index, shapeB.generation);
            event.contactId = new b3ContactId(contact.index + 1, world.index, contact.generation);
            event.point = b3OffsetPos(midCenter, b3Lerp(bestPoint.anchorA, bestPoint.anchorB, .5f));
            event.normal = bestManifold.normal.copy();
            event.approachSpeed = best;
            event.userMaterialIdA = contactMaterialId(shapeA, contact, bestPoint.triangleIndex);
            event.userMaterialIdB = contactMaterialId(shapeB, contact, bestPoint.triangleIndex);
            SolverState stateA = world.activeSolverStates[bodyA.index];
            SolverState stateB = world.activeSolverStates[bodyB.index];
            if (stateA != null && bodyA.awake) {
                event.linearVelocityA.set(stateA.initialLinear);
                event.angularVelocityA.set(stateA.initialAngular);
            }
            if (stateB != null && bodyB.awake) {
                event.linearVelocityB.set(stateB.initialLinear);
                event.angularVelocityB.set(stateB.initialAngular);
            }
            world.contactHitEvents.add(event);
        }
    }

    private static long contactMaterialId(ShapeSlot shape, ContactSlot contact, int triangleIndex) {
        int index = 0;
        if (shape.type == b3_meshShape && triangleIndex >= 0) {
            index = shape.mesh.data.materialIndices[triangleIndex] & 255;
        } else if (shape.type == b3_heightShape && triangleIndex >= 0) {
            index = shape.heightField.materialIndices[triangleIndex >> 1] & 255;
        } else if (shape.type == b3_compoundShape) {
            b3ChildShape child = b3GetCompoundChild(shape.compound, contact.childIndex);
            if (child.type == b3_meshShape && triangleIndex >= 0) {
                int local = child.mesh.data.materialIndices[triangleIndex] & 255;
                index = child.materialIndices[b3ClampInt(local, 0, child.materialIndices.length - 1)];
            } else {
                index = child.materialIndices[0];
            }
        }
        return shape.materials[b3ClampInt(index, 0, shape.materials.length - 1)].userMaterialId;
    }

    private static void finalizeBodies(WorldSlot world, SolverState[] states, float dt) {
        float invDt = 1.0f / dt;
        if (world.solverSensorHits.length < states.length) {
            world.solverSensorHits = java.util.Arrays.copyOf(world.solverSensorHits, states.length);
        }
        java.util.ArrayList<SensorToiHit>[] sensorHits = world.solverSensorHits;
        for (int i = 0; i < states.length; ++i) {
            if (sensorHits[i] != null) {
                sensorHits[i].clear();
            }
        }
        SolverState[] active = world.stagedStep == null ? states : world.stagedStep.active;
        parallelFor(world, active.length, world.stagedStep == null ? 16 : 8, (int start, int end, int workerIndex, Object context) -> {
            SolverScratch scratch = SOLVER_SCRATCH.get();
            for (int stateIndex = start; stateIndex < end; ++stateIndex) {
                SolverState state = active[stateIndex];
                if (state == null) {
                    continue;
                }
                BodySlot body = state.body;
                b3Vec3 localOmega = scratch.finalizeLocalOmega;
                b3Vec3 localDeltaRotation = scratch.finalizeLocalDeltaRotation;
                invRotateInto(localOmega, body.rotation, state.angularVelocity, scratch);
                invRotateInto(localDeltaRotation, body.rotation, state.deltaRotation.v, scratch);
                b3Vec3 maxExtent = body.maxExtent;
                float velocityArcX = b3AbsFloat(localOmega.y) * maxExtent.z +
                        b3AbsFloat(localOmega.z) * maxExtent.y;
                float velocityArcY = b3AbsFloat(localOmega.z) * maxExtent.x +
                        b3AbsFloat(localOmega.x) * maxExtent.z;
                float velocityArcZ = b3AbsFloat(localOmega.x) * maxExtent.y +
                        b3AbsFloat(localOmega.y) * maxExtent.x;
                float maxVelocity = b3Length(state.linearVelocity) +
                        (float) Math.sqrt(velocityArcX * velocityArcX + velocityArcY * velocityArcY +
                                velocityArcZ * velocityArcZ);
                float rotationArcX = b3AbsFloat(localDeltaRotation.y) * maxExtent.z +
                        b3AbsFloat(localDeltaRotation.z) * maxExtent.y;
                float rotationArcY = b3AbsFloat(localDeltaRotation.z) * maxExtent.x +
                        b3AbsFloat(localDeltaRotation.x) * maxExtent.z;
                float rotationArcZ = b3AbsFloat(localDeltaRotation.x) * maxExtent.y +
                        b3AbsFloat(localDeltaRotation.y) * maxExtent.x;
                float maxDeltaPosition = b3Length(state.deltaPosition) +
                        2.0f * (float) Math.sqrt(rotationArcX * rotationArcX + rotationArcY * rotationArcY +
                                rotationArcZ * rotationArcZ);
                float sleepVelocity = b3MaxFloat(maxVelocity, 0.5f * invDt * maxDeltaPosition);
                body.sleepVelocity = sleepVelocity;
                if (!world.enableSleep || !body.enableSleep || sleepVelocity > body.sleepThreshold) {
                    body.sleepTime = 0.0f;
                    state.sleepEligible = false;
                } else {
                    body.sleepTime += dt;
                    state.sleepEligible = body.sleepTime >= 0.5f;
                }
                body.linearVelocity = state.linearVelocity;
                body.angularVelocity = state.angularVelocity;
                body.worldCenter.set(body.worldCenter.x + state.deltaPosition.x,
                        body.worldCenter.y + state.deltaPosition.y,
                        body.worldCenter.z + state.deltaPosition.z);
                normalizeMulQuatInto(body.rotation, state.deltaRotation, body.rotation, scratch);
                b3Vec3 rotatedCenter = scratch.finalizeRotatedCenter;
                rotateInto(rotatedCenter, body.rotation, body.localCenter, scratch);
                body.position.set(body.worldCenter.x - rotatedCenter.x,
                        body.worldCenter.y - rotatedCenter.y, body.worldCenter.z - rotatedCenter.z);
                body.bodyTransientFlags = world.currentCrossSeeds != null ? 0
                        : body.simTransientFlags & (B3_IS_SPEED_CAPPED | B3_HAD_TIME_OF_IMPACT);
                if (state.speedCapped) {
                    body.bodyTransientFlags |= B3_IS_SPEED_CAPPED;
                }
                if (world.currentCrossSeeds == null && state.hadTimeOfImpact) {
                    body.bodyTransientFlags |= B3_HAD_TIME_OF_IMPACT;
                }
                body.simTransientFlags = 0;
                body.stateTransientFlags = 0;
                float maxMotion = b3MaxFloat(maxDeltaPosition, maxVelocity * dt);
                state.fast = body.type == b3_dynamicBody && world.enableContinuous &&
                        (world.currentCrossSeeds == null || !world.enableSleep || !body.enableSleep
                                || sleepVelocity > body.sleepThreshold)
                        &&
                        maxMotion > body.safetyFactor * body.minExtent;
                if (state.fast && !body.bullet) {
                    java.util.ArrayList<SensorToiHit> hits = sensorHits[body.index];
                    if (hits == null) {
                        hits = new java.util.ArrayList<>();
                        sensorHits[body.index] = hits;
                    }
                    solveContinuous(world, state, states, hits, dt);
                }
                if (world.currentCrossSeeds != null && body.type == b3_dynamicBody) {
                    rotateBodyInverseInertiaInto(body.worldInverseInertia, body.rotation,
                            body.localInverseInertia, scratch);
                }
                if (world.currentCrossSeeds != null && !state.fast) {
                    for (int shapeIndex : body.shapeIndices) {
                        synchronizeShapeProxy(world, body, world.shapes.get(shapeIndex), scratch);
                    }
                }
            }
        }, null, "ccd");
    }

    private static void beginBullets(WorldSlot world, SolverState[] states, float dt) {
        java.util.ArrayList<SensorToiHit>[] sensorHits = world.solverSensorHits;

        if (world.currentCrossSeeds != null) {
            B3PairedTree.refit(world.broadPhase.trees[b3_kinematicBody]);
            B3PairedTree.refit(world.broadPhase.trees[b3_dynamicBody]);
        }

        java.util.ArrayList<SolverState> bullets = world.solverBullets;
        bullets.clear();
        for (SolverState state : states) {
            if (state != null && state.fast && state.body.bullet) {
                bullets.add(state);
            }
        }
        parallelFor(world, bullets.size(), 8, (int start, int end, int workerIndex, Object context) -> {
            for (int i = start; i < end; ++i) {
                SolverState state = bullets.get(i);
                java.util.ArrayList<SensorToiHit> hits = sensorHits[state.body.index];
                if (hits == null) {
                    hits = new java.util.ArrayList<>();
                    sensorHits[state.body.index] = hits;
                }
                solveContinuous(world, state, states, hits, dt);
            }
        }, null, "bullets");
    }

    private static void endBullets(WorldSlot world, SolverState[] states) {
        java.util.ArrayList<SensorToiHit>[] sensorHits = world.solverSensorHits;
        java.util.ArrayList<SolverState> bullets = world.solverBullets;

        if (world.currentCrossSeeds != null) {
            b3DynamicTree tree = world.broadPhase.trees[b3_dynamicBody];
            for (SolverState state : bullets) {
                for (int shapeIndex : state.body.shapeIndices) {
                    ShapeSlot shape = world.shapes.get(shapeIndex);
                    int proxy = B3_PROXY_ID(shape.proxyKey);
                    if (!b3AABB_Contains(b3DynamicTree_GetAABB(tree, proxy), shape.fatAabb)) {
                        B3PairedTree.enlargeProxy(tree, proxy, shape.fatAabb);
                    }
                }
            }
        }

        for (int sensorHitIndex = 0; sensorHitIndex < states.length; ++sensorHitIndex) {
            java.util.ArrayList<SensorToiHit> hits = sensorHits[sensorHitIndex];
            if (hits == null) {
                continue;
            }
            for (int hitIndex = 0; hitIndex < hits.size(); ++hitIndex) {
                SensorToiHit hit = hits.get(hitIndex);
                hit.sensor.continuousSensorHits.put(hit.visitor.index, hit.visitor.generation);
            }
        }
        SolverScratch finalizeScratch = SOLVER_SCRATCH.get();
        for (SolverState state : states) {
            if (state == null) {
                continue;
            }
            BodySlot body = state.body;
            // Native task diagnostics retain their maxima over the world's lifetime.
            world.distanceIterations = Math.max(world.distanceIterations, state.distanceIterations);
            world.pushBackIterations = Math.max(world.pushBackIterations, state.pushBackIterations);
            world.rootIterations = Math.max(world.rootIterations, state.rootIterations);
            body.simTransientFlags = (state.fast ? B3_IS_FAST : 0) |
                    (state.hadTimeOfImpact ? B3_HAD_TIME_OF_IMPACT : 0);
            if (world.currentCrossSeeds == null && body.type == b3_dynamicBody) {
                rotateBodyInverseInertiaInto(body.worldInverseInertia, body.rotation,
                        body.localInverseInertia, finalizeScratch);
            }
            for (int bodyShapeIndex = 0; bodyShapeIndex < body.shapeIndices.size(); ++bodyShapeIndex) {
                int shapeIndex = body.shapeIndices.get(bodyShapeIndex);
                ShapeSlot shape = world.shapes.get(shapeIndex);
                if (world.currentCrossSeeds == null) {
                    if (state.fast && !state.hadTimeOfImpact) {
                        synchronizeFastShapeProxy(world, body, shape);
                    } else {
                        synchronizeShapeProxy(world, body, shape, finalizeScratch);
                    }
                }
            }
            b3BodyMoveEvent event = body.moveEvent;
            event.userData = body.userData;
            event.transform.p.set(body.position);
            copyQuatInto(event.transform.q, body.rotation);
            event.bodyId.index1 = body.index + 1;
            event.bodyId.world0 = world.index;
            event.bodyId.generation = body.generation;
            event.fellAsleep = false;
            body.bodyMoveIndex = world.bodyMoveEvents.size();
            world.bodyMoveEvents.add(event);
            state.moveEvent = event;
            body.force.set(0, 0, 0);
            body.torque.set(0, 0, 0);
        }
        if (world.broadPhase.trees[b3_dynamicBody].version == B3PairedTree.VERSION) {
            B3PairedTree.refit(world.broadPhase.trees[b3_kinematicBody]);
            B3PairedTree.refit(world.broadPhase.trees[b3_dynamicBody]);
        }
    }

    private static void rotateBodyInverseInertiaInto(b3Matrix3 out, b3Quat q, b3Matrix3 local,
            SolverScratch scratch) {
        float xx = q.v.x * q.v.x;
        float yy = q.v.y * q.v.y;
        float zz = q.v.z * q.v.z;
        float xy = q.v.x * q.v.y;
        float xz = q.v.x * q.v.z;
        float xw = q.v.x * q.s;
        float yz = q.v.y * q.v.z;
        float yw = q.v.y * q.s;
        float zw = q.v.z * q.s;
        b3Matrix3 rotation = scratch.rotationMatrix;
        rotation.cx.set(1.0f - 2.0f * (yy + zz), 2.0f * (xy + zw), 2.0f * (xz - yw));
        rotation.cy.set(2.0f * (xy - zw), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + xw));
        rotation.cz.set(2.0f * (xz + yw), 2.0f * (yz - xw), 1.0f - 2.0f * (xx + yy));
        b3Matrix3 product = scratch.matrixProduct;
        mulMatrixInto(product, rotation, local);
        b3Matrix3 transpose = scratch.transposeMatrix;
        transpose.cx.set(rotation.cx.x, rotation.cy.x, rotation.cz.x);
        transpose.cy.set(rotation.cx.y, rotation.cy.y, rotation.cz.y);
        transpose.cz.set(rotation.cx.z, rotation.cy.z, rotation.cz.z);
        mulMatrixInto(out, product, transpose);
    }

    private static void mulMatrixInto(b3Matrix3 out, b3Matrix3 a, b3Matrix3 b) {
        float x = b.cx.x;
        float y = b.cx.y;
        float z = b.cx.z;
        out.cx.set(a.cx.x * x + a.cy.x * y + a.cz.x * z, a.cx.y * x + a.cy.y * y + a.cz.y * z,
                a.cx.z * x + a.cy.z * y + a.cz.z * z);
        x = b.cy.x;
        y = b.cy.y;
        z = b.cy.z;
        out.cy.set(a.cx.x * x + a.cy.x * y + a.cz.x * z, a.cx.y * x + a.cy.y * y + a.cz.y * z,
                a.cx.z * x + a.cy.z * y + a.cz.z * z);
        x = b.cz.x;
        y = b.cz.y;
        z = b.cz.z;
        out.cz.set(a.cx.x * x + a.cy.x * y + a.cz.x * z, a.cx.y * x + a.cy.y * y + a.cz.y * z,
                a.cx.z * x + a.cy.z * y + a.cz.z * z);
    }

    private static void solveContinuous(WorldSlot world, SolverState fastState, SolverState[] states,
            java.util.ArrayList<SensorToiHit> sensorHits, float dt) {
        if (world.currentCrossSeeds != null) {
            solveCurrentContinuous(world, fastState, sensorHits, dt);
            return;
        }
        BodySlot fastBody = fastState.body;
        b3Pos base = fastState.previousCenter.copy();
        b3Sweep fastSweep = bodySweep(fastBody, fastState, base);
        float fraction = 1.0f;
        boolean checkShapeSpeed = world.currentCrossSeeds != null && !fastBody.bullet;
        float rotationChord = checkShapeSpeed ? 2.0f * b3Length(b3InvMulQuat(fastSweep.q1, fastSweep.q2).v)
                : 0.0f;
        b3Transform xf1 = checkShapeSpeed
                ? new b3Transform(b3Sub(fastSweep.c1, b3RotateVector(fastSweep.q1, fastSweep.localCenter)),
                        fastSweep.q1)
                : null;
        b3Transform xf2 = checkShapeSpeed
                ? new b3Transform(b3Sub(fastSweep.c2, b3RotateVector(fastSweep.q2, fastSweep.localCenter)),
                        fastSweep.q2)
                : null;
        for (int fastShapeIndex : fastBody.shapeIndices) {
            ShapeSlot fastShape = world.shapes.get(fastShapeIndex);
            if (fastShape.sensor || fastShape.type == b3_meshShape || fastShape.type == b3_heightShape
                    || fastShape.type == b3_compoundShape) {
                continue;
            }
            if (checkShapeSpeed && !isCurrentShapeFast(fastShape,
                    b3TransformPoint(xf1, fastShape.localCentroid),
                    b3TransformPoint(xf2, fastShape.localCentroid), rotationChord, fastBody.safetyFactor)) {
                continue;
            }
            b3AABB fastBounds = b3AABB_Union(
                    shapeAabbAt(fastShape, fastState.previousPosition, fastState.previousRotation),
                    shapeAabbAt(fastShape, fastBody.position, fastBody.rotation));
            for (ShapeSlot shape : world.shapes) {
                if (shape == null || !shape.alive || shape.index == fastShape.index
                        || shape.bodyIndex == fastBody.index) {
                    continue;
                }
                BodySlot body = world.bodies.get(shape.bodyIndex);
                if (!body.enabled
                        || shape.sensor && (!shape.enableSensorEvents || !fastShape.enableSensorEvents)
                        || (!fastBody.bullet && body.type != b3_staticBody)
                        || (fastBody.bullet && body.bullet)
                        || !shouldShapesCollide(fastShape.filter, shape.filter)
                        || bodiesConnectedNoCollide(world, fastBody.index, body.index)) {
                    continue;
                }
                if ((shape.enableCustomFiltering || fastShape.enableCustomFiltering)
                        && world.customFilterCallback != null
                        && !world.customFilterCallback.invoke(
                                new b3ShapeId(shape.index + 1, world.index, shape.generation),
                                new b3ShapeId(fastShape.index + 1, world.index, fastShape.generation),
                                world.customFilterContext)) {
                    continue;
                }
                SolverState bodyState = body.index < states.length ? states[body.index] : null;
                b3AABB bodyBounds = bodyState == null ? shape.aabb
                        : b3AABB_Union(
                                shapeAabbAt(shape, bodyState.previousPosition, bodyState.previousRotation),
                                shapeAabbAt(shape, body.position, body.rotation));
                if (!b3AABB_Overlaps(fastBounds, bodyBounds)) {
                    continue;
                }
                b3Sweep bodySweep = bodySweep(body, bodyState, base);
                b3TOIOutput output = shapeTimeOfImpact(shape, fastShape, bodySweep, fastSweep, fraction);
                if (shape.sensor) {
                    if (output.fraction <= fraction && sensorHits.size() < 8) {
                        sensorHits.add(new SensorToiHit(shape, fastShape, output.fraction));
                    }
                    continue;
                }
                if (output.fraction <= 0 || output.fraction >= fraction) {
                    continue;
                }
                if (world.preSolveCallback != null
                        && (shape.enablePreSolveEvents || fastShape.enablePreSolveEvents)
                        && !world.preSolveCallback.invoke(
                                new b3ShapeId(shape.index + 1, world.index, shape.generation),
                                new b3ShapeId(fastShape.index + 1, world.index, fastShape.generation),
                                b3OffsetPos(base, output.point), output.normal.copy(),
                                world.preSolveContext)) {
                    continue;
                }
                fraction = output.fraction;
            }
        }
        for (int i = sensorHits.size() - 1; i >= 0; --i) {
            if (sensorHits.get(i).fraction >= fraction) {
                sensorHits.remove(i);
            }
        }
        if (fraction < 1) {
            fastBody.rotation = b3NLerp(fastSweep.q1, fastSweep.q2, fraction);
            b3Vec3 center = b3Lerp(fastSweep.c1, fastSweep.c2, fraction);
            fastBody.worldCenter = b3OffsetPos(base, center);
            fastBody.position = b3OffsetPos(base,
                    b3Sub(center, b3RotateVector(fastBody.rotation, fastBody.localCenter)));
            fastState.hadTimeOfImpact = true;
            if (world.currentCrossSeeds != null) {
                float timeLoss = (1.0f - fraction) * dt;
                b3Vec3 dv = b3MulSV(-timeLoss * fastBody.gravityScale, world.gravity);
                if (fastBody.motionLocks.linearX) {
                    dv.x = 0.0f;
                }
                if (fastBody.motionLocks.linearY) {
                    dv.y = 0.0f;
                }
                if (fastBody.motionLocks.linearZ) {
                    dv.z = 0.0f;
                }
                fastState.linearVelocity.set(b3Add(fastState.linearVelocity, dv));
            }
        }
    }

    private static void solveCurrentContinuous(WorldSlot world, SolverState state,
            java.util.ArrayList<SensorToiHit> hits, float dt) {
        BodySlot body = state.body;
        b3Pos base = state.previousCenter.copy();
        b3Sweep sweep = bodySweep(body, state, base);
        b3Transform xf1 = sweepStart(sweep);
        b3Transform xf2 = sweepEnd(sweep);
        ContinuousQuery query = new ContinuousQuery(world, body, base, sweep, hits);
        float chord = 2.0f * b3Length(b3InvMulQuat(sweep.q1, sweep.q2).v);
        for (int index : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(index);
            query.fastShape = shape;
            b3AABB before = shape.aabb;
            shape.aabb = b3OffsetAABB(shapeAabbAt(shape, new b3Pos(xf2.p), xf2.q), base);
            if (shape.sensor || shape.type == b3_meshShape || shape.type == b3_heightShape) {
                continue;
            }
            if (!body.bullet && !isCurrentShapeFast(shape, b3TransformPoint(xf1, shape.localCentroid),
                    b3TransformPoint(xf2, shape.localCentroid), chord, body.safetyFactor)) {
                continue;
            }
            b3AABB bounds = b3AABB_Union(before, shape.aabb);
            b3DynamicTree_Query(world.broadPhase.trees[b3_staticBody], bounds, B3_DEFAULT_MASK_BITS,
                    false, query, null);
            if (body.bullet) {
                b3DynamicTree_Query(world.broadPhase.trees[b3_kinematicBody], bounds, B3_DEFAULT_MASK_BITS,
                        false, query, null);
                b3DynamicTree_Query(world.broadPhase.trees[b3_dynamicBody], bounds, B3_DEFAULT_MASK_BITS,
                        false, query, null);
            }
        }
        if (query.fraction < 1.0f) {
            body.rotation = b3NLerp(sweep.q1, sweep.q2, query.fraction);
            b3Vec3 center = b3Lerp(sweep.c1, sweep.c2, query.fraction);
            body.worldCenter = b3OffsetPos(base, center);
            body.position = b3OffsetPos(base, b3Sub(center, b3RotateVector(body.rotation, body.localCenter)));
            state.hadTimeOfImpact = true;
            float loss = (1.0f - query.fraction) * dt;
            b3Vec3 dv = b3MulSV(-loss * body.gravityScale, world.gravity);
            if (body.motionLocks.linearX) {
                dv.x = 0;
            }
            if (body.motionLocks.linearY) {
                dv.y = 0;
            }
            if (body.motionLocks.linearZ) {
                dv.z = 0;
            }
            state.linearVelocity.set(b3Add(state.linearVelocity, dv));
        }
        state.distanceIterations = query.distanceIterations;
        state.pushBackIterations = query.pushBackIterations;
        state.rootIterations = query.rootIterations;
        for (int index : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(index);
            if (state.hadTimeOfImpact) {
                shape.aabb = expand(shapeAabbAt(shape, body.position, body.rotation), 4 * B3_LINEAR_SLOP());
            }
            updateCurrentFatBounds(world, shape, body.bullet);
        }
        for (int i = hits.size() - 1; i >= 0; --i) {
            if (hits.get(i).fraction >= query.fraction) {
                hits.remove(i);
            }
        }
    }

    private static void updateCurrentFatBounds(WorldSlot world, ShapeSlot shape, boolean bullet) {
        if (b3AABB_Contains(shape.fatAabb, shape.aabb)) {
            return;
        }
        shape.fatAabb = expand(shape.aabb, shape.aabbMargin);
        if (!bullet && shape.proxyKey != B3_NULL_INDEX) {
            b3BroadPhase_EnlargeProxy(world.broadPhase, shape.proxyKey, shape.fatAabb);
        }
    }

    private static final class ContinuousQuery implements b3TreeQueryCallbackFcn {
        final WorldSlot world;
        final BodySlot body;
        final b3Pos base;
        final b3Sweep sweep;
        final java.util.ArrayList<SensorToiHit> hits;
        ShapeSlot fastShape;
        float fraction = 1;
        int distanceIterations;
        int pushBackIterations;
        int rootIterations;

        ContinuousQuery(WorldSlot world, BodySlot body, b3Pos base, b3Sweep sweep,
                java.util.ArrayList<SensorToiHit> hits) {
            this.world = world;
            this.body = body;
            this.base = base;
            this.sweep = sweep;
            this.hits = hits;
        }

        @Override
        public boolean invoke(int proxyId, long userData, Object ignored) {
            ShapeSlot shape = world.shapes.get((int) userData);
            if (shape.bodyIndex == body.index) {
                return true;
            }
            if (shape.sensor && (!shape.enableSensorEvents || !fastShape.enableSensorEvents)) {
                return true;
            }
            if (!shouldShapesCollide(fastShape.filter, shape.filter)) {
                return true;
            }
            BodySlot other = world.bodies.get(shape.bodyIndex);
            if (other.bullet || bodiesConnectedNoCollide(world, body.index, other.index)) {
                return true;
            }
            if ((shape.enableCustomFiltering || fastShape.enableCustomFiltering)
                    && world.customFilterCallback != null
                    && !world.customFilterCallback.invoke(shapeId(shape), shapeId(fastShape),
                            world.customFilterContext)) {
                return true;
            }
            // All non-bullet bodies have advanced their sweep origins before the bullet stage.
            b3TOIOutput output = currentShapeTimeOfImpact(shape, fastShape, bodySweep(other, null, base),
                    sweep, fraction);
            if (shape.sensor) {
                if (output.fraction <= fraction && hits.size() < 8) {
                    hits.add(new SensorToiHit(shape, fastShape, output.fraction));
                }
            } else if (output.fraction > 0 && output.fraction < fraction) {
                if (world.preSolveCallback == null
                        || !(shape.enablePreSolveEvents || fastShape.enablePreSolveEvents)
                        || world.preSolveCallback.invoke(shapeId(shape), shapeId(fastShape),
                                b3OffsetPos(base, output.point),
                                output.normal.copy(), world.preSolveContext)) {
                    fraction = output.fraction;
                    distanceIterations = Math.max(distanceIterations, output.distanceIterations);
                    pushBackIterations = Math.max(pushBackIterations, output.pushBackIterations);
                    rootIterations = Math.max(rootIterations, output.rootIterations);
                }
            }
            return true;
        }
    }

    private static b3ShapeId shapeId(ShapeSlot shape) {
        return new b3ShapeId(shape.index + 1, shape.worldIndex, shape.generation);
    }

    private static b3Transform sweepStart(b3Sweep sweep) {
        return new b3Transform(b3Sub(sweep.c1, b3RotateVector(sweep.q1, sweep.localCenter)), sweep.q1);
    }

    private static b3Transform sweepEnd(b3Sweep sweep) {
        return new b3Transform(b3Sub(sweep.c2, b3RotateVector(sweep.q2, sweep.localCenter)), sweep.q2);
    }

    private static b3AABB sweptShapeBounds(ShapeSlot shape, b3Sweep sweep, float time) {
        b3Transform a = sweepStart(sweep);
        b3Transform b = b3GetSweepTransform(sweep, time);
        if (shape.type == b3_hullShape) {
            return b3ComputeSweptHullAABB(shape.hull, a, b);
        }
        if (shape.type == b3_sphereShape) {
            b3Vec3 c = b3TransformPoint(a, shape.sphere.center);
            b3Vec3 d = b3TransformPoint(b, shape.sphere.center);
            return expand(new b3AABB(b3Min(c, d), b3Max(c, d)), shape.sphere.radius);
        }
        b3Vec3 c = b3TransformPoint(a, shape.capsule.center1);
        b3Vec3 d = b3TransformPoint(a, shape.capsule.center2);
        b3Vec3 e = b3TransformPoint(b, shape.capsule.center1);
        b3Vec3 f = b3TransformPoint(b, shape.capsule.center2);
        return expand(new b3AABB(b3Min(b3Min(c, d), b3Min(e, f)), b3Max(b3Max(c, d), b3Max(e, f))),
                shape.capsule.radius);
    }

    private static b3TOIInput impactInput(ShapeSlot movingShape) {
        b3TOIInput input = new b3TOIInput();
        input.useFullTOIRadius = WORLDS.get(movingShape.worldIndex).useFullTOIRadius;
        return input;
    }

    private static b3TOIOutput currentShapeTimeOfImpact(ShapeSlot a, ShapeSlot b, b3Sweep sweepA,
            b3Sweep sweepB, float fraction) {
        if (a.type == b3_compoundShape) {
            CompoundImpact impact = new CompoundImpact(a.compound, b, sweepA, sweepB, fraction);
            b3QueryCompound(a.compound, impact.bounds, impact, null);
            return impact.output;
        }
        if (a.type == b3_meshShape || a.type == b3_heightShape) {
            b3Transform xfA = sweepStart(sweepA);
            b3AABB bounds = b3AABB_Transform(b3InvertTransform(xfA), sweptShapeBounds(b, sweepB, fraction));
            MeshImpact impact = new MeshImpact(b, sweepA, sweepB, xfA, fraction,
                    b3MaxFloat(0.5f * shapeMinExtent(b), B3_LINEAR_SLOP()), a.sensor);
            if (a.type == b3_meshShape) {
                b3QueryMesh(a.mesh, bounds, impact, null);
            } else {
                b3QueryHeightField(a.heightField, bounds, impact, null);
            }
            return impact.output;
        }
        b3TOIInput input = impactInput(b);
        input.proxyA = shapeProxy(a);
        input.proxyB = shapeProxy(b);
        input.sweepA = sweepA;
        input.sweepB = sweepB;
        input.maxFraction = fraction;
        return b3TimeOfImpact(input);
    }

    private static final class MeshImpact implements b3MeshQueryFcn {
        final b3TOIInput input;
        final b3Vec3 centroid;
        final b3Vec3 c1;
        final b3Vec3 c2;
        final float fallback;
        final boolean sensor;
        b3TOIOutput output = new b3TOIOutput();

        MeshImpact(ShapeSlot b, b3Sweep sweepA, b3Sweep sweepB, b3Transform xfA,
                float fraction, float fallback, boolean sensor) {
            input = impactInput(b);
            input.proxyB = shapeProxy(b);
            input.sweepA = sweepA;
            input.sweepB = sweepB;
            input.maxFraction = fraction;
            centroid = shapeCentroid(b);
            this.fallback = fallback;
            this.sensor = sensor;
            c1 = b3InvTransformPoint(xfA, b3TransformPoint(sweepStart(sweepB), centroid));
            c2 = b3InvTransformPoint(xfA, b3TransformPoint(sweepEnd(sweepB), centroid));
        }

        @Override
        public boolean invoke(b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object ignored) {
            b3Vec3 n = b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));
            float offset1 = b3Dot(n, b3Sub(c1, a));
            float offset2 = b3Dot(n, b3Sub(c2, a));
            if (offset1 < 0 || !sensor && offset1 - offset2 < fallback && offset2 > fallback) {
                return true;
            }
            input.proxyA = new b3ShapeProxy(new b3Vec3[] { a, b, c }, 3, 0);
            b3TOIOutput next = b3TimeOfImpact(input);
            if (next.fraction > 0 && next.fraction < input.maxFraction) {
                output = next;
                input.maxFraction = next.fraction;
            } else if (next.fraction == 0) {
                b3ShapeProxy proxy = input.proxyB;
                input.proxyB = new b3ShapeProxy(new b3Vec3[] { centroid }, 1, fallback + B3_LINEAR_SLOP());
                try {
                    next = b3TimeOfImpact(input);
                } finally {
                    input.proxyB = proxy;
                }
                if (next.fraction > 0 && next.fraction < input.maxFraction) {
                    next.usedFallback = true;
                    output = next;
                    input.maxFraction = next.fraction;
                }
            }
            return true;
        }
    }

    private static final class CompoundImpact implements b3CompoundQueryFcn {
        final ShapeSlot shapeB;
        final b3Sweep sweepB;
        final b3Transform transform;
        final b3AABB bounds;
        final b3Vec3 centroid;
        final float fallback;
        float fraction;
        b3TOIOutput output = new b3TOIOutput();

        CompoundImpact(b3CompoundData compound, ShapeSlot b, b3Sweep a, b3Sweep sweepB, float fraction) {
            shapeB = b;
            this.sweepB = sweepB;
            this.fraction = fraction;
            transform = new b3Transform(a.c1, a.q1);
            centroid = shapeCentroid(b);
            fallback = b3MaxFloat(0.75f * shapeMinExtent(b), 4 * B3_LINEAR_SLOP());
            bounds = b3AABB_Transform(b3InvertTransform(transform), sweptShapeBounds(b, sweepB, fraction));
        }

        @Override
        public boolean invoke(b3CompoundData compound, int index, Object ignored) {
            b3ChildShape child = b3GetCompoundChild(compound, index);
            b3Sweep sweepA = b3MakeCompoundChildSweep(transform, child.transform);
            b3TOIOutput next;
            if (child.type == b3_meshShape) {
                MeshImpact impact = new MeshImpact(shapeB, sweepA, sweepB,
                        b3MulTransforms(transform, child.transform), fraction, fallback, false);
                b3QueryMesh(child.mesh, b3AABB_Transform(b3InvertTransform(child.transform), bounds), impact,
                        null);
                next = impact.output;
            } else {
                b3TOIInput input = impactInput(shapeB);
                input.proxyA = shapeProxy(compoundChildSlot(child));
                input.proxyB = shapeProxy(shapeB);
                input.sweepA = sweepA;
                input.sweepB = sweepB;
                input.maxFraction = fraction;
                next = b3TimeOfImpact(input);
            }
            if (next.fraction > 0 && next.fraction < fraction) {
                output = next;
                fraction = next.fraction;
            }
            return true;
        }
    }

    private static boolean isCurrentShapeFast(ShapeSlot shape, b3Vec3 centroid1, b3Vec3 centroid2,
            float rotationChord, float safetyFactor) {
        float radius;
        if (shape.type == b3_sphereShape) {
            radius = shape.sphere.radius;
        } else if (shape.type == b3_capsuleShape) {
            radius = .5f * b3Distance(shape.capsule.center1, shape.capsule.center2) + shape.capsule.radius;
        } else if (shape.type == b3_hullShape) {
            radius = b3Distance(b3FarthestPointOnAABB(shape.hull.aabb, shape.localCentroid),
                    shape.localCentroid);
        } else {
            return true;
        }
        float minExtent = shapeMinExtent(shape);
        float maxMotion = b3Distance(centroid1, centroid2) + rotationChord * radius;
        return maxMotion > safetyFactor * minExtent;
    }

    private static b3TOIOutput shapeTimeOfImpact(ShapeSlot shapeA, ShapeSlot shapeB, b3Sweep sweepA,
            b3Sweep sweepB, float maxFraction) {
        if (shapeA.type == b3_compoundShape) {
            b3TOIOutput best = new b3TOIOutput();
            best.fraction = maxFraction;
            b3Transform compoundTransform = b3GetSweepTransform(sweepA, 0);
            int childCount = shapeA.compound.capsuleCount + shapeA.compound.hullCount
                    + shapeA.compound.meshCount + shapeA.compound.sphereCount;
            for (int i = 0; i < childCount; ++i) {
                b3ChildShape child = b3GetCompoundChild(shapeA.compound, i);
                ShapeSlot childSlot = compoundChildSlot(child);
                b3Sweep childSweep = b3MakeCompoundChildSweep(compoundTransform, child.transform);
                b3TOIOutput output = shapeTimeOfImpact(childSlot, shapeB, childSweep, sweepB, best.fraction);
                if (output.fraction > 0 && output.fraction < best.fraction) {
                    best = output;
                }
            }
            return best;
        }
        if (shapeA.type != b3_meshShape && shapeA.type != b3_heightShape) {
            b3TOIInput input = impactInput(shapeB);
            input.proxyA = shapeProxy(shapeA);
            input.proxyB = shapeProxy(shapeB);
            input.sweepA = sweepA;
            input.sweepB = sweepB;
            input.maxFraction = maxFraction;
            return b3TimeOfImpact(input);
        }
        b3TOIOutput best = new b3TOIOutput();
        best.fraction = maxFraction;
        b3ShapeProxy proxyB = shapeProxy(shapeB);
        b3Vec3 centroid = shapeCentroid(shapeB);
        b3Transform xfA = b3GetSweepTransform(sweepA, 0);
        b3Transform xfB1 = b3GetSweepTransform(sweepB, 0);
        b3Transform xfB2 = b3GetSweepTransform(sweepB, maxFraction);
        b3Vec3 c1 = b3InvTransformPoint(xfA, b3TransformPoint(xfB1, centroid));
        b3Vec3 c2 = b3InvTransformPoint(xfA, b3TransformPoint(xfB2, centroid));
        int count = shapeA.type == b3_meshShape ? shapeA.mesh.data.triangleCount
                : 2 * (shapeA.heightField.columnCount - 1) * (shapeA.heightField.rowCount - 1);
        float fallback = b3MaxFloat(.5f * shapeMinExtent(shapeB), B3_LINEAR_SLOP());
        for (int i = 0; i < count; ++i) {
            b3Triangle triangle = shapeA.type == b3_meshShape ? b3GetMeshTriangle(shapeA.mesh, i)
                    : b3GetHeightFieldTriangle(shapeA.heightField, i);
            b3Vec3 a = triangle.vertices[0];
            b3Vec3 b = triangle.vertices[1];
            b3Vec3 c = triangle.vertices[2];
            b3Vec3 n = b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));
            float offset1 = b3Dot(n, b3Sub(c1, a));
            float offset2 = b3Dot(n, b3Sub(c2, a));
            if (offset1 < 0 || offset1 - offset2 < fallback && offset2 > fallback) {
                continue;
            }
            b3TOIInput input = impactInput(shapeB);
            input.proxyA = new b3ShapeProxy(new b3Vec3[] { a, b, c }, 3, 0);
            input.proxyB = proxyB;
            input.sweepA = sweepA;
            input.sweepB = sweepB;
            input.maxFraction = best.fraction;
            b3TOIOutput output = b3TimeOfImpact(input);
            if (output.fraction > 0 && output.fraction < best.fraction) {
                best = output;
            } else if (output.fraction == 0) {
                input.proxyB = new b3ShapeProxy(new b3Vec3[] { centroid }, 1, fallback + B3_LINEAR_SLOP());
                output = b3TimeOfImpact(input);
                if (output.fraction > 0 && output.fraction < best.fraction) {
                    output.usedFallback = true;
                    best = output;
                }
            }
        }
        return best;
    }

    private static b3Vec3 shapeCentroid(ShapeSlot shape) {
        return shape.localCentroid.copy();
    }

    private static ShapeSlot compoundChildSlot(b3ChildShape child) {
        b3ShapeDef def = b3DefaultShapeDef();
        Object geometry;
        if (child.type == b3_sphereShape) {
            geometry = child.sphere;
        } else if (child.type == b3_capsuleShape) {
            geometry = child.capsule;
        } else if (child.type == b3_hullShape) {
            geometry = child.hull;
        } else if (child.type == b3_meshShape) {
            geometry = child.mesh;
        } else {
            throw new IllegalArgumentException("unsupported compound child");
        }
        return new ShapeSlot(0, 0, 0, 0, child.type, geometry, def);
    }

    private static float shapeMinExtent(ShapeSlot shape) {
        if (shape.type == b3_sphereShape) {
            return shape.sphere.radius;
        }
        if (shape.type == b3_capsuleShape) {
            return shape.capsule.radius;
        }
        return shape.hull.innerRadius;
    }

    private static b3Sweep bodySweep(BodySlot body, SolverState state, b3Pos base) {
        b3Sweep sweep = new b3Sweep();
        sweep.localCenter = body.localCenter.copy();
        b3Pos center1 = state == null ? body.worldCenter : state.previousCenter;
        sweep.c1 = b3Sub(center1, base);
        sweep.c2 = b3Sub(body.worldCenter, base);
        sweep.q1 = state == null ? body.rotation.copy() : state.previousRotation.copy();
        sweep.q2 = body.rotation.copy();
        return sweep;
    }

    private static b3AABB shapeAabbAt(ShapeSlot shape, b3Pos position, b3Quat rotation) {
        b3Transform xf = new b3Transform(position, rotation);
        if (shape.type == b3_sphereShape) {
            return b3ComputeSphereAABB(shape.sphere, xf);
        }
        if (shape.type == b3_capsuleShape) {
            return b3ComputeCapsuleAABB(shape.capsule, xf);
        }
        if (shape.type == b3_hullShape) {
            return b3ComputeHullAABB(shape.hull, xf);
        }
        if (shape.type == b3_meshShape) {
            return b3ComputeMeshAABB(shape.mesh.data, xf, shape.mesh.scale);
        }
        if (shape.type == b3_heightShape) {
            return b3ComputeHeightFieldAABB(shape.heightField, xf);
        }
        return b3ComputeCompoundAABB(shape.compound, xf);
    }

    private static void synchronizeFastShapeProxy(WorldSlot world, BodySlot body, ShapeSlot shape) {
        b3AABB old = shape.fatAabb.copy();
        shape.aabb = shapeAabbAt(shape, body.position, body.rotation);
        if (shape.proxyKey == B3_NULL_INDEX) {
            return;
        }
        if (b3AABB_Contains(old, shape.aabb)) {
            shape.fatAabb = old;
            return;
        }
        shape.fatAabb = expand(shape.aabb, shape.aabbMargin);
        b3BroadPhase_EnlargeProxy(world.broadPhase, shape.proxyKey, shape.fatAabb);
    }

    private static void moveShapeProxyForBodyTransform(WorldSlot world, BodySlot body, ShapeSlot shape) {
        b3AABB old = shape.fatAabb.copy();
        updateShapeAabbs(body, shape);
        if (shape.proxyKey == B3_NULL_INDEX) {
            return;
        }
        if (b3AABB_Contains(old, shape.aabb)) {
            shape.fatAabb = old;
            return;
        }
        b3BroadPhase_MoveProxy(world.broadPhase, shape.proxyKey, shape.fatAabb);
    }

    private static void sleepReadyComponents(WorldSlot world, SolverState[] states) {
        if (!world.enableSleep) {
            world.splitIslandId = B3_NULL_INDEX;
            return;
        }
        int splitIslandId = B3_NULL_INDEX;
        float splitSleepTime = 0.0f;
        for (SolverState state : states) {
            if (state == null || state.body.sleepTime < 0.5f || state.body.islandId == B3_NULL_INDEX) {
                continue;
            }
            IslandSlot island = world.islands.get(state.body.islandId);
            if (island.constraintRemoveCount > 0 && (state.body.sleepTime > splitSleepTime
                    || state.body.sleepTime == splitSleepTime && island.id > splitIslandId)) {
                splitIslandId = island.id;
                splitSleepTime = state.body.sleepTime;
            }
        }
        world.splitIslandId = splitIslandId;
        if (world.solverSleepVisited.length < states.length) {
            world.solverSleepVisited = new boolean[states.length];
        }
        boolean[] visited = world.solverSleepVisited;
        java.util.Arrays.fill(visited, 0, states.length, false);
        for (SolverState state : states) {
            if (state == null || visited[state.body.index]) {
                continue;
            }
            java.util.ArrayList<BodySlot> component = connectedBodies(world, state.body);
            boolean ready = true;
            for (BodySlot body : component) {
                visited[body.index] = true;
                SolverState member = states[body.index];
                if (member == null || !member.sleepEligible) {
                    ready = false;
                }
            }
            if (!ready) {
                continue;
            }
            IslandSlot island = world.islands.get(component.get(0).islandId);
            if (island.constraintRemoveCount > 0 && island.bodies.size() > 1) {
                continue;
            }
            sleepConnected(world, component.get(0));
            for (BodySlot body : component) {
                SolverState member = states[body.index];
                if (member != null && member.moveEvent != null) {
                    member.moveEvent.fellAsleep = true;
                }
            }
        }
    }

    private static b3Vec3 computeBodyMaxExtent(WorldSlot world, BodySlot body) {
        b3Vec3 result = new b3Vec3();
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            b3Vec3 extent;
            if (shape.type == b3_sphereShape) {
                b3Vec3 radius = new b3Vec3(shape.sphere.radius, shape.sphere.radius, shape.sphere.radius);
                b3Vec3 point = b3Add(b3Sub(shape.sphere.center, body.localCenter), radius);
                extent = b3Abs(b3Sub(point, body.localCenter));
            } else if (shape.type == b3_capsuleShape) {
                b3Vec3 c1 = b3Sub(shape.capsule.center1, body.localCenter);
                b3Vec3 c2 = b3Sub(shape.capsule.center2, body.localCenter);
                b3Vec3 radius = new b3Vec3(shape.capsule.radius, shape.capsule.radius, shape.capsule.radius);
                extent = b3Add(b3Max(c1, c2), radius);
            } else if (shape.type == b3_hullShape) {
                extent = b3ComputeHullExtent(shape.hull, body.localCenter).maxExtent;
            } else if (shape.type == b3_meshShape) {
                b3AABB box = b3ComputeMeshAABB(shape.mesh.data, b3Transform_identity, shape.mesh.scale);
                b3Vec3 p = new b3Vec3(
                        body.localCenter.x - box.lowerBound.x > box.upperBound.x - body.localCenter.x
                                ? box.lowerBound.x
                                : box.upperBound.x,
                        body.localCenter.y - box.lowerBound.y > box.upperBound.y - body.localCenter.y
                                ? box.lowerBound.y
                                : box.upperBound.y,
                        body.localCenter.z - box.lowerBound.z > box.upperBound.z - body.localCenter.z
                                ? box.lowerBound.z
                                : box.upperBound.z);
                extent = b3Abs(p);
            } else {
                extent = new b3Vec3();
            }
            result = b3Max(result, extent);
        }
        return result;
    }

    private static float computeBodyMinExtent(WorldSlot world, BodySlot body) {
        float result = Float.MAX_VALUE;
        for (int shapeIndex : body.shapeIndices) {
            ShapeSlot shape = world.shapes.get(shapeIndex);
            float extent;
            if (shape.type == b3_sphereShape) {
                extent = shape.sphere.radius;
            } else if (shape.type == b3_capsuleShape) {
                extent = shape.capsule.radius;
            } else if (shape.type == b3_hullShape) {
                extent = b3ComputeHullExtent(shape.hull, body.localCenter).minExtent;
            } else {
                extent = shape.aabbMargin;
            }
            result = b3MinFloat(result, extent);
        }
        return result == Float.MAX_VALUE ? 0 : result;
    }

    private static b3Vec3 modifiedCross(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.y * b.z + a.z * b.y, a.z * b.x + a.x * b.z, a.x * b.y + a.y * b.x);
    }

    private static b3Vec3 linearVelocity(SolverState state) {
        return state == null ? SOLVER_ZERO : state.linearVelocity;
    }

    private static b3Vec3 angularVelocity(SolverState state) {
        return state == null ? SOLVER_ZERO : state.angularVelocity;
    }

    private static float relativeVelocityAlong(ContactConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 axis) {
        b3Vec3 vA = c.stateA == null ? SOLVER_ZERO : c.stateA.linearVelocity;
        b3Vec3 wA = c.stateA == null ? SOLVER_ZERO : c.stateA.angularVelocity;
        b3Vec3 vB = c.stateB == null ? SOLVER_ZERO : c.stateB.linearVelocity;
        b3Vec3 wB = c.stateB == null ? SOLVER_ZERO : c.stateB.angularVelocity;
        float ax = vA.x + (wA.y * rA.z - wA.z * rA.y);
        float ay = vA.y + (wA.z * rA.x - wA.x * rA.z);
        float az = vA.z + (wA.x * rA.y - wA.y * rA.x);
        float bx = vB.x + (wB.y * rB.z - wB.z * rB.y);
        float by = vB.y + (wB.z * rB.x - wB.x * rB.z);
        float bz = vB.z + (wB.x * rB.y - wB.y * rB.x);
        return (bx - ax) * axis.x + (by - ay) * axis.y + (bz - az) * axis.z;
    }

    private static b3Vec3 mulContactMatrix(ContactConstraint c, b3Matrix3 matrix, b3Vec3 vector) {
        return c.wide ? mulSymmetric(matrix, vector) : b3MulMV(matrix, vector);
    }

    private static void applyLinearImpulse(ContactConstraint c, b3Vec3 rA, b3Vec3 rB, b3Vec3 impulse) {
        applyLinearImpulse(c, rA, rB, impulse.x, impulse.y, impulse.z);
    }

    private static void applyLinearImpulse(ContactConstraint c, b3Vec3 rA, b3Vec3 rB,
            float px, float py, float pz) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Vec3 v = c.stateA.linearVelocity;
            b3Vec3 w = c.stateA.angularVelocity;
            float scale = -c.invMassA;
            v.x = v.x + scale * px;
            v.y = v.y + scale * py;
            v.z = v.z + scale * pz;
            float cx = rA.y * pz - rA.z * py;
            float cy = rA.z * px - rA.x * pz;
            float cz = rA.x * py - rA.y * px;
            b3Matrix3 m = c.invIA;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
                iy = m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
                iz = m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
            } else {
                ix = m.cx.x * cx + m.cy.x * cy + m.cz.x * cz;
                iy = m.cx.y * cx + m.cy.y * cy + m.cz.y * cz;
                iz = m.cx.z * cx + m.cy.z * cy + m.cz.z * cz;
            }
            w.x = w.x - ix;
            w.y = w.y - iy;
            w.z = w.z - iz;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Vec3 v = c.stateB.linearVelocity;
            b3Vec3 w = c.stateB.angularVelocity;
            float scale = c.invMassB;
            v.x = v.x + scale * px;
            v.y = v.y + scale * py;
            v.z = v.z + scale * pz;
            float cx = rB.y * pz - rB.z * py;
            float cy = rB.z * px - rB.x * pz;
            float cz = rB.x * py - rB.y * px;
            b3Matrix3 m = c.invIB;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
                iy = m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
                iz = m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
            } else {
                ix = m.cx.x * cx + m.cy.x * cy + m.cz.x * cz;
                iy = m.cx.y * cx + m.cy.y * cy + m.cz.y * cz;
                iz = m.cx.z * cx + m.cy.z * cy + m.cz.z * cz;
            }
            w.x = w.x + ix;
            w.y = w.y + iy;
            w.z = w.z + iz;
        }
    }

    private static void applyAngularImpulse(ContactConstraint c, b3Vec3 impulse) {
        applyAngularImpulse(c, impulse.x, impulse.y, impulse.z);
    }

    private static void applyAngularImpulse(ContactConstraint c, float px, float py, float pz) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIA;
            b3Vec3 w = c.stateA.angularVelocity;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
                iy = m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
                iz = m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
            } else {
                ix = m.cx.x * px + m.cy.x * py + m.cz.x * pz;
                iy = m.cx.y * px + m.cy.y * py + m.cz.y * pz;
                iz = m.cx.z * px + m.cy.z * py + m.cz.z * pz;
            }
            w.x = w.x - ix;
            w.y = w.y - iy;
            w.z = w.z - iz;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIB;
            b3Vec3 w = c.stateB.angularVelocity;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
                iy = m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
                iz = m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
            } else {
                ix = m.cx.x * px + m.cy.x * py + m.cz.x * pz;
                iy = m.cx.y * px + m.cy.y * py + m.cz.y * pz;
                iz = m.cx.z * px + m.cy.z * py + m.cz.z * pz;
            }
            w.x = w.x + ix;
            w.y = w.y + iy;
            w.z = w.z + iz;
        }
    }

    private static float symmetricWideClamp(float value, float limit) {
        float result = value <= limit ? value : limit;
        return result <= -limit ? -limit : result;
    }

    private static float wideMax(float a, float b) {
        return a >= b ? a : b;
    }

    private static b3Vec3 mulSymmetric(b3Matrix3 m, b3Vec3 v) {
        return new b3Vec3(m.cx.x * v.x + (m.cx.y * v.y + m.cx.z * v.z),
                m.cx.y * v.x + (m.cy.y * v.y + m.cy.z * v.z), m.cx.z * v.x + (m.cy.z * v.y + m.cz.z * v.z));
    }

    private static void updateContactMaterial(WorldSlot world, ContactSlot c, ShapeSlot a, ShapeSlot b) {
        BodySlot ba = world.bodies.get(a.bodyIndex);
        BodySlot bb = world.bodies.get(b.bodyIndex);
        c.friction = world.frictionCallback.invoke(a.material.friction, a.material.userMaterialId,
                b.material.friction, b.material.userMaterialId);
        c.restitution = world.restitutionCallback.invoke(a.material.restitution, a.material.userMaterialId,
                b.material.restitution, b.material.userMaterialId);
        float radiusA = a.type == b3_sphereShape ? a.sphere.radius
                : a.type == b3_capsuleShape ? a.capsule.radius
                        : a.type == b3_hullShape ? .25f * a.hull.innerRadius : 0;
        float radiusB = b.type == b3_sphereShape ? b.sphere.radius
                : b.type == b3_capsuleShape ? b.capsule.radius
                        : b.type == b3_hullShape ? .25f * b.hull.innerRadius : 0;
        c.rollingResistance = b3MaxFloat(a.material.rollingResistance, b.material.rollingResistance)
                * b3MaxFloat(radiusA, radiusB);
        c.tangentVelocity = b3Sub(b3RotateVector(ba.rotation, a.material.tangentVelocity),
                b3RotateVector(bb.rotation, b.material.tangentVelocity));
    }

    private static void synchronizeShapeProxy(WorldSlot w, BodySlot b, ShapeSlot s, SolverScratch scratch) {
        b3AABB old = scratch.oldAabb;
        copyAabbInto(old, s.fatAabb);
        updateShapeAabbs(b, s, scratch);
        if (s.proxyKey == B3_NULL_INDEX) {
            return;
        }
        if (b3AABB_Contains(old, s.aabb)) {
            copyAabbInto(s.fatAabb, old);
            return;
        }
        b3BroadPhase_EnlargeProxy(w.broadPhase, s.proxyKey, s.fatAabb);
    }

    private static void copyAabbInto(b3AABB out, b3AABB value) {
        out.lowerBound.set(value.lowerBound);
        out.upperBound.set(value.upperBound);
    }

    private static void validateBodyDef(b3BodyDef def) {
        if (def == null || def.internalValue != B3_SECRET_COOKIE) {
            throw new IllegalArgumentException("body definition must come from b3DefaultBodyDef");
        }
        requireBodyType(def.type);
        if (!b3IsValidPosition(def.position) || !b3IsValidQuat(def.rotation)
                || !b3IsValidVec3(def.linearVelocity) || !b3IsValidVec3(def.angularVelocity)
                || !b3IsValidFloat(def.linearDamping) || def.linearDamping < 0.0f
                || !b3IsValidFloat(def.angularDamping) || def.angularDamping < 0.0f
                || !b3IsValidFloat(def.sleepThreshold) || def.sleepThreshold < 0.0f
                || !b3IsValidFloat(def.safetyFactor) || def.safetyFactor < 0.0f
                || !b3IsValidFloat(def.gravityScale)) {
            throw new IllegalArgumentException("invalid body definition");
        }
    }

    private static void requireBodyType(int type) {
        if (type < b3_staticBody || type >= b3_bodyTypeCount) {
            throw new IllegalArgumentException("invalid body type");
        }
    }

    private static String copyName(String name) {
        return name == null ? "" : name;
    }

    private static int addName(WorldSlot world, String value) {
        String name = copyName(value);
        if (name.isEmpty()) {
            return 0;
        }
        byte[] bytes = name.getBytes(java.nio.charset.StandardCharsets.UTF_8);
        int id = hashName(bytes);
        if (id == 0) {
            id = 1;
        }
        Integer index = world.nameMap.get(id);
        if (index != null) {
            return id;
        }
        world.nameMap.put(id, world.names.size());
        world.names.add(new NameEntry(id, name, bytes));
        return id;
    }

    private static String findName(WorldSlot world, int id) {
        Integer index = world.nameMap.get(id);
        return index == null ? "" : world.names.get(index).name;
    }

    private static int hashName(byte[] bytes) {
        int h = 0x811c9dc5;
        for (byte value : bytes) {
            h ^= value & 0xff;
            h *= 0x01000193;
        }
        h ^= h >>> 16;
        h *= 0x85ebca6b;
        h ^= h >>> 13;
        h *= 0xc2b2ae35;
        h ^= h >>> 16;
        return h;
    }

    private static b3WorldDef copyWorldDef(b3WorldDef source) {
        b3WorldDef result = new b3WorldDef();
        result.gravity = source.gravity.copy();
        result.restitutionThreshold = source.restitutionThreshold;
        result.restitutionIterations = source.restitutionIterations;
        result.enableRestitutionPropagation = source.enableRestitutionPropagation;
        result.isotropicInertiaTolerance = source.isotropicInertiaTolerance;
        result.hitEventThreshold = source.hitEventThreshold;
        result.contactHertz = source.contactHertz;
        result.contactDampingRatio = source.contactDampingRatio;
        result.contactSpeed = source.contactSpeed;
        result.maximumLinearSpeed = source.maximumLinearSpeed;
        result.frictionCallback = source.frictionCallback;
        result.restitutionCallback = source.restitutionCallback;
        result.enableSleep = source.enableSleep;
        result.enableContinuous = source.enableContinuous;
        result.enableDynamicMeshContacts = source.enableDynamicMeshContacts;
        result.enableMeshGhostFiltering = source.enableMeshGhostFiltering;
        result.useFullTOIRadius = source.useFullTOIRadius;
        result.enableAdaptiveSolverWorkers = source.enableAdaptiveSolverWorkers;
        result.useCurrentRevision = source.useCurrentRevision;
        result.enableStagedStep = source.enableStagedStep;
        result.enqueueTypedTask = source.enqueueTypedTask;
        result.workerCount = source.workerCount;
        result.enqueueTask = source.enqueueTask;
        result.finishTask = source.finishTask;
        result.userTaskContext = source.userTaskContext;
        result.userData = source.userData;
        result.createDebugShape = source.createDebugShape;
        result.destroyDebugShape = source.destroyDebugShape;
        result.userDebugShapeContext = source.userDebugShapeContext;
        result.capacity = source.capacity == null ? new b3Capacity() : source.capacity.copy();
        result.internalValue = source.internalValue;
        return result;
    }

    private static float defaultFriction(float frictionA, long materialA,
            float frictionB, long materialB) {
        return (float) Math.sqrt(frictionA * frictionB);
    }

    private static float defaultRestitution(float restitutionA, long materialA,
            float restitutionB, long materialB) {
        return b3MaxFloat(restitutionA, restitutionB);
    }

    static final class WorldSlot {
        int[] snapshotGraphBlocks = initialSnapshotGraphBlocks();
        final int index;
        final int generation;
        final b3BroadPhase broadPhase;
        int compoundShapeCount;
        Object userTreeTask;
        long[] currentPairKeys = new long[0];
        final CurrentPairWorker[] currentPairWorkers;
        final B3PairTraversal.Seeds currentCrossSeeds;
        int[] currentMovedSiblings = new int[0];
        b3Vec3 gravity;
        float hitEventThreshold;
        float restitutionThreshold;
        int restitutionIterations;
        boolean enableRestitutionPropagation;
        float isotropicInertiaTolerance;
        float maximumLinearSpeed;
        float contactSpeed;
        float contactHertz;
        float contactDampingRatio;
        float contactRecycleDistance;
        b3FrictionCallback frictionCallback;
        b3RestitutionCallback restitutionCallback;
        b3CustomFilterFcn customFilterCallback;
        Object customFilterContext;
        b3PreSolveFcn preSolveCallback;
        Object preSolveContext;
        b3CreateDebugShapeCallback createDebugShape;
        b3DestroyDebugShapeCallback destroyDebugShape;
        Object userDebugShapeContext;
        int workerCount;
        b3EnqueueTaskCallback enqueueTask;
        b3FinishTaskCallback finishTask;
        Object userTaskContext;
        boolean userProvidedScheduler;
        B3BuiltInTaskScheduler ownedScheduler;
        final ContactConstraintPool[] contactConstraintPools = new ContactConstraintPool[B3_MAX_WORKERS];
        final java.util.ArrayList<ContactSlot> solverContactCandidates = new java.util.ArrayList<>();
        final java.util.ArrayList<JointSlot> solverJointCandidates = new java.util.ArrayList<>();
        ContactConstraint[] solverContactResults = new ContactConstraint[0];
        PreparedJoint[] solverJointResults = new PreparedJoint[0];
        final SolverGraph solverGraph = new SolverGraph();
        final SolverBodyStore solverBodyStore = new SolverBodyStore();
        final java.util.ArrayList<SolverStageWork> solverStagePool = new java.util.ArrayList<>();
        int solverStageCursor;
        boolean lastSolverUsedPersistentBodyStore;
        @SuppressWarnings("unchecked")
        java.util.ArrayList<int[]>[] broadPhasePairResults = new java.util.ArrayList[0];
        @SuppressWarnings("unchecked")
        java.util.ArrayList<SensorToiHit>[] solverSensorHits = new java.util.ArrayList[0];
        final java.util.ArrayList<SolverState> solverBullets = new java.util.ArrayList<>();
        boolean[] solverSleepVisited = new boolean[0];
        SolverState[] activeSolverStates = new SolverState[0];
        SolverState[] solverStatePool = new SolverState[0];
        int taskCount;
        int enqueueCount;
        StagedStep stagedStep;
        int recycledContactCount;
        final int[] manifoldCounts = new int[B3.B3_MAX_MANIFOLDS];
        int satCalls;
        int satHits;
        int distanceIterations;
        int pushBackIterations;
        int rootIterations;
        Object userData;
        b3Recording recording;
        boolean enableSleep;
        boolean enableWarmStarting = true;
        boolean enableContinuous;
        final boolean enableDynamicMeshContacts;
        final boolean enableMeshGhostFiltering;
        final boolean useFullTOIRadius;
        final boolean enableAdaptiveSolverWorkers;
        final boolean revised;
        final boolean enableStagedStep;
        final b3EnqueueTypedTaskCallback enqueueTypedTask;
        final int[] solverContactCounts;
        float lastInvH;
        float lastInvDt;
        long stepIndex;
        long nextGraphOrder;
        int splitIslandId = B3_NULL_INDEX;
        float splitIslandMilliseconds;
        float profilePrepareConstraints;
        float profileWarmStart;
        float profileSolveImpulses;
        float profileRelaxImpulses;
        float profileApplyRestitution;
        float profileStoreImpulses;
        boolean snapshotGraphOverridesPending;
        int endEventArrayIndex;
        boolean enableSpeculative = true;
        b3Profile profile = new b3Profile();
        final b3Capacity maxCapacity = new b3Capacity();
        final b3IdPool bodyIdPool = b3CreateIdPool();
        final java.util.ArrayList<BodySlot> bodies = new java.util.ArrayList<>();
        final java.util.ArrayList<NameEntry> names = new java.util.ArrayList<>();
        final java.util.HashMap<Integer, Integer> nameMap = new java.util.HashMap<>();
        final b3IdPool shapeIdPool = b3CreateIdPool();
        final java.util.ArrayList<ShapeSlot> shapes = new java.util.ArrayList<>();
        final java.util.ArrayList<ShapeSlot> sensors = new java.util.ArrayList<>();
        final java.util.HashMap<Long, java.util.ArrayList<HullEntry>> hullDatabase =
                new java.util.HashMap<>();
        final java.util.IdentityHashMap<b3HullData, HullEntry> hullDatabaseByIdentity =
                new java.util.IdentityHashMap<>();
        final b3IdPool contactIdPool = b3CreateIdPool();
        final java.util.ArrayList<ContactSlot> contacts = new java.util.ArrayList<>();
        final java.util.ArrayList<ContactUpdateResult> contactUpdateResults = new java.util.ArrayList<>();
        final b3IdPool jointIdPool = b3CreateIdPool();
        final java.util.ArrayList<JointSlot> joints = new java.util.ArrayList<>();
        final b3IdPool islandIdPool = b3CreateIdPool();
        final java.util.ArrayList<IslandSlot> islands = new java.util.ArrayList<>();
        final b3IdPool solverSetIdPool = b3CreateIdPool();
        final java.util.ArrayList<SolverSetSlot> solverSets = new java.util.ArrayList<>();
        final java.util.ArrayList<b3ContactBeginTouchEvent> contactBeginEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3ContactEndTouchEvent> contactEndEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3ContactHitEvent> contactHitEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3SensorBeginTouchEvent> sensorBeginEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3SensorEndTouchEvent> sensorEndEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3BodyMoveEvent> bodyMoveEvents = new java.util.ArrayList<>();
        final java.util.ArrayList<b3JointEvent> jointEvents = new java.util.ArrayList<>();

        WorldSlot(int index, int generation, b3WorldDef def) {
            this(index, generation, def, true);
        }

        WorldSlot(int index, int generation, b3WorldDef def, boolean currentReference) {
            this.index = index;
            this.generation = generation;
            currentPairWorkers = currentReference ? new CurrentPairWorker[B3_MAX_WORKERS] : null;
            currentCrossSeeds = currentReference ? new B3PairTraversal.Seeds() : null;
            broadPhase = currentReference ? B3BroadPhasePort.createCurrent(def.capacity)
                    : b3CreateBroadPhase(def.capacity);
            gravity = def.gravity.copy();
            hitEventThreshold = def.hitEventThreshold;
            restitutionThreshold = def.restitutionThreshold;
            restitutionIterations = b3ClampInt(def.restitutionIterations, 0, B3_MAX_RESTITUTION_ITERATIONS);
            enableRestitutionPropagation = def.enableRestitutionPropagation;
            isotropicInertiaTolerance = b3ClampFloat(def.isotropicInertiaTolerance, 0, 1);
            maximumLinearSpeed = def.maximumLinearSpeed;
            contactSpeed = def.contactSpeed;
            contactHertz = def.contactHertz;
            contactDampingRatio = def.contactDampingRatio;
            contactRecycleDistance = 10.0f * B3_LINEAR_SLOP();
            frictionCallback = def.frictionCallback != null ? def.frictionCallback
                    : B3WorldPort::defaultFriction;
            restitutionCallback = def.restitutionCallback != null ? def.restitutionCallback
                    : B3WorldPort::defaultRestitution;
            enableSleep = def.enableSleep;
            enableContinuous = def.enableContinuous;
            revised = def.useCurrentRevision;
            enableMeshGhostFiltering = revised || def.enableMeshGhostFiltering;
            enableDynamicMeshContacts = def.enableDynamicMeshContacts || enableMeshGhostFiltering;
            useFullTOIRadius = revised || def.useFullTOIRadius;
            enableAdaptiveSolverWorkers = def.enableAdaptiveSolverWorkers;
            enqueueTypedTask = def.enqueueTypedTask;
            enableStagedStep = revised || def.enableStagedStep || enqueueTypedTask != null;
            solverContactCounts = enableAdaptiveSolverWorkers ? new int[2 * B3_GRAPH_COLOR_COUNT] : null;
            userData = def.userData;
            createDebugShape = def.createDebugShape;
            destroyDebugShape = def.destroyDebugShape;
            userDebugShapeContext = def.userDebugShapeContext;

            for (int i = 0; i < B3_FIRST_SLEEPING_SET; ++i) {
                int setIndex = b3AllocId(solverSetIdPool);
                if (setIndex != i) {
                    throw new IllegalStateException("invalid solver set bootstrap");
                }
                SolverSetSlot set = new SolverSetSlot(setIndex);
                set.active = true;
                solverSets.add(set);
            }

            if (enqueueTypedTask != null) {
                workerCount = b3ClampInt(def.workerCount, 1, B3_MAX_WORKERS);
                finishTask = def.finishTask;
                userTaskContext = def.userTaskContext;
                userProvidedScheduler = true;
            } else if (def.workerCount > 0 && def.enqueueTask != null && def.finishTask != null) {
                workerCount = b3MinInt(def.workerCount, B3_MAX_WORKERS);
                enqueueTask = def.enqueueTask;
                finishTask = def.finishTask;
                userTaskContext = def.userTaskContext;
                userProvidedScheduler = true;
            } else if (def.workerCount > 1) {
                installBuiltInScheduler(b3MinInt(def.workerCount, B3_MAX_WORKERS));
            } else {
                installSerialScheduler();
            }
        }

        void installSerialScheduler() {
            workerCount = 1;
            enqueueTask = (b3TaskCallback task, Object taskContext, Object context, String name) -> {
                task.invoke(taskContext);
                return null;
            };
            finishTask = (Object task, Object context) -> {
            };
            userTaskContext = null;
        }

        void installBuiltInScheduler(int count) {
            workerCount = count;
            ownedScheduler = new B3BuiltInTaskScheduler(count);
            enqueueTask = (b3TaskCallback task, Object taskContext, Object context,
                    String name) -> ownedScheduler.enqueue(task, taskContext,
                            name);
            finishTask = (Object task, Object context) -> ownedScheduler.finish(task);
            userTaskContext = ownedScheduler;
        }
    }

    @FunctionalInterface
    private interface ParallelForCallback {
        void invoke(int start, int end, int workerIndex, Object context);
    }

    @FunctionalInterface
    private interface SolverTaskBody {
        void invoke(SolverTaskShared shared);
    }

    @FunctionalInterface
    private interface SolverStageCallback {
        void invoke(int start, int end, int workerIndex);
    }

    @FunctionalInterface
    private interface ConstraintRangeCallback {
        void invoke(java.util.List<PreparedJoint> joints,
                int contactStart, int contactEnd);
    }

    private static final class ParallelForShared {
        final java.util.concurrent.atomic.AtomicInteger nextBlock =
                new java.util.concurrent.atomic.AtomicInteger();
        final int itemCount;
        final int blockCount;
        final int blockSize;
        final ParallelForCallback callback;
        final Object context;

        ParallelForShared(int itemCount, int blockCount, int blockSize,
                ParallelForCallback callback, Object context) {
            this.itemCount = itemCount;
            this.blockCount = blockCount;
            this.blockSize = blockSize;
            this.callback = callback;
            this.context = context;
        }
    }

    private static final class ParallelForTask {
        final ParallelForShared shared;
        final int workerIndex;

        ParallelForTask(ParallelForShared shared, int workerIndex) {
            this.shared = shared;
            this.workerIndex = workerIndex;
        }
    }

    static final class BodySlot {
        final int index;
        final int generation;
        final int worldIndex;
        boolean alive = true;
        byte[] snapshotFreeImage;
        int type;
        b3Pos position;
        b3Quat rotation;
        b3Vec3 linearVelocity;
        b3Vec3 angularVelocity;
        b3Vec3 force = new b3Vec3();
        b3Vec3 torque = new b3Vec3();
        float linearDamping;
        float angularDamping;
        float gravityScale;
        float sleepThreshold;
        float safetyFactor;
        boolean enableGyroscopicTorque = true;
        float sleepTime;
        float sleepVelocity;
        float replaySleepTime = -1.0f;
        String name;
        int nameId;
        Object userData;
        b3MotionLocks motionLocks;
        boolean enableSleep;
        boolean awake;
        boolean bullet;
        boolean enabled;
        boolean allowFastRotation;
        boolean contactRecycling;
        boolean dirtyMass;
        int islandId = B3_NULL_INDEX;
        int islandIndex = B3_NULL_INDEX;
        int setIndex = B3_DISABLED_SET;
        int localIndex = B3_NULL_INDEX;
        int bodyMoveIndex = B3_NULL_INDEX;
        int bodyTransientFlags;
        int simTransientFlags;
        int stateTransientFlags;
        float mass;
        float inverseMass;
        float maxAngularVelocity;
        b3Vec3 localCenter = new b3Vec3();
        b3Pos worldCenter;
        b3Matrix3 inertia = new b3Matrix3();
        b3Matrix3 localInverseInertia = new b3Matrix3();
        b3Matrix3 worldInverseInertia = new b3Matrix3();
        b3Matrix3 gyroInertia = new b3Matrix3();
        float minExtent = Float.MAX_VALUE;
        b3Vec3 maxExtent = new b3Vec3();
        final b3BodyMoveEvent moveEvent = new b3BodyMoveEvent();
        final java.util.ArrayList<Integer> shapeIndices = new java.util.ArrayList<>();
        final java.util.ArrayList<Integer> contactIndices = new java.util.ArrayList<>();
        final java.util.ArrayList<Integer> jointIndices = new java.util.ArrayList<>();

        BodySlot(int index, int generation, int worldIndex, b3BodyDef def) {
            this.index = index;
            this.generation = generation;
            this.worldIndex = worldIndex;
            type = def.type;
            position = def.position.copy();
            rotation = def.rotation.copy();
            linearVelocity = def.linearVelocity.copy();
            angularVelocity = def.angularVelocity.copy();
            linearDamping = def.linearDamping;
            angularDamping = def.angularDamping;
            gravityScale = def.gravityScale;
            sleepThreshold = def.sleepThreshold;
            safetyFactor = def.safetyFactor;
            enableGyroscopicTorque = WORLDS.get(worldIndex).currentCrossSeeds == null;
            if (!enableGyroscopicTorque) {
                minExtent = B3_HUGE();
            }
            name = copyName(def.name);
            userData = def.userData;
            motionLocks = def.motionLocks.copy();
            if (def.fixedRotation) {
                motionLocks.angularX = true;
                motionLocks.angularY = true;
                motionLocks.angularZ = true;
                angularVelocity.set(0.0f, 0.0f, 0.0f);
            }
            enableSleep = def.enableSleep;
            bullet = def.isBullet;
            enabled = def.isEnabled;
            allowFastRotation = def.allowFastRotation;
            contactRecycling = def.enableContactRecycling;
            awake = type != b3_staticBody && enabled && (def.isAwake || !def.enableSleep);
            maxAngularVelocity = awake ? b3Length(angularVelocity) + 5.0f : 0.0f;
            setIndex = !enabled ? B3_DISABLED_SET
                    : type == b3_staticBody ? B3_STATIC_SET : awake ? B3_AWAKE_SET : B3_NULL_INDEX;
            if (!awake) {
                linearVelocity.set(0.0f, 0.0f, 0.0f);
                angularVelocity.set(0.0f, 0.0f, 0.0f);
            }
            worldCenter = position.copy();
        }
    }

    private static final class ShapeSlot {
        byte[] snapshotFreeImage;
        final int index;
        final int generation;
        final int worldIndex;
        final int bodyIndex;
        int sensorIndex = B3_NULL_INDEX;
        int type;
        boolean alive = true;
        boolean sensor;
        boolean enableSensorEvents;
        boolean enableContactEvents;
        boolean enableCustomFiltering;
        boolean enableHitEvents;
        boolean enablePreSolveEvents;
        boolean enableSpeculativeContact;
        boolean enlargedAabb;
        float density;
        float explosionScale;
        float aabbMargin;
        String name;
        int nameId;
        Object userData;
        Object userShape;
        int proxyKey = B3_NULL_INDEX;
        b3Filter filter;
        b3SurfaceMaterial material;
        b3SurfaceMaterial snapshotInlineMaterial = new b3SurfaceMaterial();
        b3SurfaceMaterial[] materials;
        b3Sphere sphere;
        b3Capsule capsule;
        b3HullData hull;
        b3Mesh mesh;
        b3HeightFieldData heightField;
        b3CompoundData compound;
        b3Vec3 localCentroid;
        b3AABB aabb = new b3AABB();
        b3AABB fatAabb = new b3AABB();
        java.util.TreeMap<Integer, Integer> sensorPreviousOverlaps = new java.util.TreeMap<>();
        java.util.TreeMap<Integer, Integer> sensorOverlaps = new java.util.TreeMap<>();
        java.util.TreeMap<Integer, Integer> continuousSensorHits = new java.util.TreeMap<>();

        ShapeSlot(int i, int g, int w, int b, int t, Object geometry, b3ShapeDef def) {
            index = i;
            generation = g;
            worldIndex = w;
            bodyIndex = b;
            type = t;
            if (t == b3_sphereShape) {
                sphere = (b3Sphere) geometry;
            } else if (t == b3_capsuleShape) {
                capsule = (b3Capsule) geometry;
            } else if (t == b3_hullShape) {
                hull = (b3HullData) geometry;
            } else if (t == b3_meshShape) {
                mesh = (b3Mesh) geometry;
            } else if (t == b3_heightShape) {
                heightField = (b3HeightFieldData) geometry;
                if (WORLDS.get(w).enableMeshGhostFiltering && heightField.vertexFlags == null) {
                    heightField.vertexFlags = B3MeshNeighbors.heightFlags(heightField);
                }
            } else {
                compound = (b3CompoundData) geometry;
            }
            localCentroid = computeInitialShapeCentroid(this);
            name = copyName(def.name);
            density = def.density;
            explosionScale = def.explosionScale;
            userData = def.userData;
            filter = def.filter.copy();
            if (t == b3_compoundShape) {
                materials = new b3SurfaceMaterial[compound.materialCount];
                for (int k = 0; k < materials.length; ++k) {
                    materials[k] = compound.materials[k].copy();
                }
            } else if (def.materialCount > 1 && def.materials != null) {
                materials = new b3SurfaceMaterial[def.materialCount];
                for (int k = 0; k < materials.length; ++k) {
                    materials[k] = def.materials[k].copy();
                }
            } else {
                materials = new b3SurfaceMaterial[] {
                        (def.materialCount == 1 && def.materials != null ? def.materials[0]
                                : def.baseMaterial).copy() };
            }
            material = materials[0];
            sensor = def.isSensor;
            enableSensorEvents = def.enableSensorEvents;
            enableContactEvents = def.enableContactEvents;
            enableCustomFiltering = def.enableCustomFiltering;
            enableHitEvents = def.enableHitEvents;
            enablePreSolveEvents = def.enablePreSolveEvents;
            enableSpeculativeContact = def.enableSpeculativeContact;
            aabbMargin = computeShapeMargin(this);
        }
    }

    private static final class ExplosionContext {
        final WorldSlot world;
        final b3Pos position;
        final float radius;
        final float falloff;
        final float impulsePerArea;

        ExplosionContext(WorldSlot world, b3ExplosionDef def) {
            this.world = world;
            position = def.position.copy();
            radius = def.radius;
            falloff = def.falloff;
            impulsePerArea = def.impulsePerArea;
        }
    }

    private static final class ContactSlot {
        byte[] snapshotFreeImage;
        final int index;
        final int worldIndex;
        final int shapeA;
        final int shapeB;
        final int childIndex;
        final long generation;
        final ContactUpdateResult updateResult;
        boolean alive = true;
        boolean touching;
        boolean enableContactEvents;
        boolean enableHitEvents;
        boolean relativeTransformValid;
        boolean recycleHint;
        boolean deferredSeparation;
        boolean graphTransitionPending;
        boolean graphTransitionWasTouching;
        int islandId = B3_NULL_INDEX;
        int islandIndex = B3_NULL_INDEX;
        int setIndex = B3_DISABLED_SET;
        int localIndex = B3_NULL_INDEX;
        int graphColor = B3_NULL_INDEX;
        int snapshotColorOverride = B3_NULL_INDEX;
        int snapshotLocalOverride = B3_NULL_INDEX;
        long graphOrder = B3_NULL_INDEX;
        float friction;
        float restitution;
        float rollingResistance;
        b3Quat cachedRotationA = new b3Quat();
        b3Quat cachedRotationB = new b3Quat();
        b3Transform cachedRelativePose = new b3Transform();
        b3Vec3 tangentVelocity = new b3Vec3();
        b3Manifold[] manifolds;
        b3SimplexCache simplexCache = new b3SimplexCache();
        b3SATCache satCache = new b3SATCache();
        b3AABB meshQueryBounds = new b3AABB();
        java.util.TreeMap<Integer, TriangleContactCache> meshCaches = new java.util.TreeMap<>();
        MeshTriangleCollector meshTriangles;

        ContactSlot(int i, long g, int w, int a, int b, int child) {
            index = i;
            generation = g;
            worldIndex = w;
            shapeA = a;
            shapeB = b;
            childIndex = child;
            updateResult = new ContactUpdateResult(this);
        }
    }

    private static final class JointSlot {
        B3JointSolver extension;
        byte[] snapshotFreeImage;
        final int index;
        final int worldIndex;
        final int bodyA;
        final int bodyB;
        final int type;
        int generation;
        boolean alive = true;
        boolean collideConnected;
        boolean eventReported;
        int islandId = B3_NULL_INDEX;
        int islandIndex = B3_NULL_INDEX;
        int setIndex = B3_DISABLED_SET;
        int localIndex = B3_NULL_INDEX;
        int graphColor = B3_NULL_INDEX;
        int snapshotColorOverride = B3_NULL_INDEX;
        int snapshotLocalOverride = B3_NULL_INDEX;
        long graphOrder = B3_NULL_INDEX;
        Object userData;
        b3Transform localFrameA;
        b3Transform localFrameB;
        float forceThreshold;
        float torqueThreshold;
        float constraintHertz;
        float constraintDampingRatio;
        float drawScale;
        float length;
        float hertz;
        float dampingRatio;
        float lowerSpringForce;
        float upperSpringForce;
        float minLength;
        float maxLength;
        float maxMotorForce;
        float motorSpeed;
        float impulse;
        float lowerImpulse;
        float upperImpulse;
        float motorImpulse;
        boolean enableSpring;
        boolean enableLimit;
        boolean enableMotor;
        boolean distancePrepared;
        boolean motorPrepared;
        boolean preparedFixedRotation;
        int preparedIndexA;
        int preparedIndexB;
        float preparedInvMassA;
        float preparedInvMassB;
        float preparedAxialMass;
        b3Matrix3 preparedInvIA = new b3Matrix3();
        b3Matrix3 preparedInvIB = new b3Matrix3();
        b3Matrix3 preparedMotorAngularMass = new b3Matrix3();
        b3Vec3 preparedAnchorA = new b3Vec3();
        b3Vec3 preparedAnchorB = new b3Vec3();
        b3Vec3 preparedDeltaCenter = new b3Vec3();
        b3Transform preparedMotorFrameA = new b3Transform();
        b3Transform preparedMotorFrameB = new b3Transform();
        Softness preparedDistanceSoftness = new Softness();
        Softness preparedConstraintSoftness = new Softness(0, 1, 0);
        Softness preparedMotorLinearSoftness = new Softness();
        Softness preparedMotorAngularSoftness = new Softness();
        b3Vec3 linearVelocityTarget = new b3Vec3();
        b3Vec3 angularVelocityTarget = new b3Vec3();
        b3Vec3 linearVelocityImpulse = new b3Vec3();
        b3Vec3 angularVelocityImpulse = new b3Vec3();
        b3Vec3 linearSpringImpulse = new b3Vec3();
        b3Vec3 angularSpringImpulse = new b3Vec3();
        float maxVelocityForce;
        float maxVelocityTorque;
        float linearHertz;
        float linearDampingRatio;
        float maxSpringForce;
        float angularHertz;
        float angularDampingRatio;
        float maxSpringTorque;
        boolean parallelPrepared;
        float parallelHertz;
        float parallelDampingRatio;
        float parallelMaxTorque;
        b3Quat parallelQuatA = new b3Quat();
        b3Quat parallelQuatB = new b3Quat();
        b3Vec3 perpAxisX = new b3Vec3();
        b3Vec3 perpAxisY = new b3Vec3();
        b3Vec2 perpImpulse = new b3Vec2();
        Softness preparedParallelSoftness = new Softness();
        boolean weldPrepared;
        float weldLinearHertz;
        float weldAngularHertz;
        float weldLinearDamping;
        float weldAngularDamping;
        b3Vec3 weldLinearImpulse = new b3Vec3();
        b3Vec3 weldAngularImpulse = new b3Vec3();
        b3Transform preparedWeldFrameA = new b3Transform();
        b3Transform preparedWeldFrameB = new b3Transform();
        b3Matrix3 preparedWeldAngularMass = new b3Matrix3();
        Softness preparedWeldLinearSoftness = new Softness();
        Softness preparedWeldAngularSoftness = new Softness();
        boolean sphericalPrepared;
        b3Vec3 sphericalLinearImpulse = new b3Vec3();
        b3Vec3 sphericalSpringImpulse = new b3Vec3();
        b3Vec3 sphericalMotorImpulse = new b3Vec3();
        b3Vec3 sphericalMotorVelocity = new b3Vec3();
        b3Vec3 preparedSphericalSwingAxis = new b3Vec3();
        b3Vec3 preparedSphericalTwistJacobian = new b3Vec3();
        float sphericalLowerTwistImpulse;
        float sphericalUpperTwistImpulse;
        float sphericalSwingImpulse;
        float sphericalHertz;
        float sphericalDamping;
        float sphericalMaxMotorTorque;
        float sphericalLowerTwist;
        float sphericalUpperTwist;
        float sphericalConeAngle;
        float preparedSphericalSwingMass;
        float preparedSphericalTwistMass;
        b3Quat sphericalTarget = b3Quat_identity.copy();
        b3Transform preparedSphericalFrameA = new b3Transform();
        b3Transform preparedSphericalFrameB = new b3Transform();
        b3Matrix3 preparedSphericalRotationMass = new b3Matrix3();
        Softness preparedSphericalSpringSoftness = new Softness();
        boolean sphericalEnableSpring;
        boolean sphericalEnableMotor;
        boolean sphericalMotorInFrameA;
        boolean sphericalEnableCone;
        boolean sphericalEnableTwist;
        boolean revolutePrepared;
        b3Vec3 revoluteLinearImpulse = new b3Vec3();
        b3Vec3 revoluteAxis = new b3Vec3();
        b3Vec3 revolutePerpX = new b3Vec3();
        b3Vec3 revolutePerpY = new b3Vec3();
        b3Vec2 revolutePerpImpulse = new b3Vec2();
        b3Transform revoluteFrameA = new b3Transform();
        b3Transform revoluteFrameB = new b3Transform();
        float revoluteSpringImpulse;
        float revoluteMotorImpulse;
        float revoluteLowerImpulse;
        float revoluteUpperImpulse;
        float revoluteHertz;
        float revoluteDamping;
        float revoluteMaxMotorTorque;
        float revoluteMaxSpringTorque;
        float revoluteMotorSpeed;
        float revoluteTarget;
        float revoluteLowerAngle;
        float revoluteUpperAngle;
        float preparedRevoluteDeltaAngle;
        float preparedRevoluteAxialMass;
        Softness preparedRevoluteSpringSoftness = new Softness();
        boolean revoluteEnableSpring;
        boolean revoluteEnableMotor;
        boolean revoluteEnableLimit;
        boolean prismaticPrepared;
        b3Vec2 prismaticPerpImpulse = new b3Vec2();
        b3Vec3 prismaticAngularImpulse = new b3Vec3();
        b3Vec3 preparedPrismaticJointAxis = new b3Vec3();
        b3Vec3 preparedPrismaticPerpAxisY = new b3Vec3();
        b3Vec3 preparedPrismaticPerpAxisZ = new b3Vec3();
        b3Transform preparedPrismaticFrameA = new b3Transform();
        b3Transform preparedPrismaticFrameB = new b3Transform();
        b3Matrix3 preparedPrismaticRotationMass = new b3Matrix3();
        Softness preparedPrismaticSpringSoftness = new Softness();
        float prismaticSpringImpulse;
        float prismaticMotorImpulse;
        float prismaticLowerImpulse;
        float prismaticUpperImpulse;
        float prismaticHertz;
        float prismaticDamping;
        float prismaticMaxMotorForce;
        float prismaticMotorSpeed;
        float prismaticTarget;
        float prismaticLower;
        float prismaticUpper;
        float preparedPrismaticDeltaAngle;
        boolean prismaticEnableSpring;
        boolean prismaticEnableLimit;
        boolean prismaticEnableMotor;
        boolean wheelPrepared;
        b3Vec2 wheelLinearImpulse = new b3Vec2();
        b3Vec2 wheelAngularImpulse = new b3Vec2();
        b3Transform preparedWheelFrameA = new b3Transform();
        b3Transform preparedWheelFrameB = new b3Transform();
        Softness preparedWheelSuspensionSoftness = new Softness();
        Softness preparedWheelSteeringSoftness = new Softness();
        float wheelSpinImpulse;
        float wheelMaxSpinTorque;
        float wheelSpinSpeed;
        float wheelSuspensionSpringImpulse;
        float wheelLowerSuspensionImpulse;
        float wheelUpperSuspensionImpulse;
        float wheelLowerSuspensionLimit;
        float wheelUpperSuspensionLimit;
        float wheelSuspensionHertz;
        float wheelSuspensionDamping;
        float wheelSteeringSpringImpulse;
        float wheelLowerSteeringImpulse;
        float wheelUpperSteeringImpulse;
        float wheelLowerSteeringLimit;
        float wheelUpperSteeringLimit;
        float wheelTargetSteeringAngle;
        float wheelMaxSteeringTorque;
        float wheelSteeringHertz;
        float wheelSteeringDamping;
        float preparedWheelSpinMass;
        float preparedWheelSuspensionMass;
        float preparedWheelSteeringMass;
        boolean wheelEnableSpinMotor;
        boolean wheelEnableSuspensionSpring;
        boolean wheelEnableSuspensionLimit;
        boolean wheelEnableSteering;
        boolean wheelEnableSteeringLimit;
        boolean wheelEnableSteeringMotor;

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3JointDef base) {
            this.index = index;
            this.generation = generation;
            this.worldIndex = worldIndex;
            this.bodyA = bodyA;
            this.bodyB = bodyB;
            this.type = type;
            userData = base.userData;
            localFrameA = base.localFrameA.copy();
            localFrameB = base.localFrameB.copy();
            forceThreshold = base.forceThreshold;
            torqueThreshold = base.torqueThreshold;
            constraintHertz = base.constraintHertz;
            constraintDampingRatio = base.constraintDampingRatio;
            drawScale = base.drawScale;
            collideConnected = base.collideConnected;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3DistanceJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            length = b3MaxFloat(def.length, B3_LINEAR_SLOP());
            hertz = def.hertz;
            dampingRatio = def.dampingRatio;
            lowerSpringForce = def.lowerSpringForce;
            upperSpringForce = def.upperSpringForce;
            minLength = b3MaxFloat(def.minLength, B3_LINEAR_SLOP());
            maxLength = b3MaxFloat(def.minLength, def.maxLength);
            maxMotorForce = def.maxMotorForce;
            motorSpeed = def.motorSpeed;
            enableSpring = def.enableSpring;
            enableLimit = def.enableLimit;
            enableMotor = def.enableMotor;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3MotorJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            linearVelocityTarget = def.linearVelocity.copy();
            maxVelocityForce = def.maxVelocityForce;
            angularVelocityTarget = def.angularVelocity.copy();
            maxVelocityTorque = def.maxVelocityTorque;
            linearHertz = def.linearHertz;
            linearDampingRatio = def.linearDampingRatio;
            maxSpringForce = def.maxSpringForce;
            angularHertz = def.angularHertz;
            angularDampingRatio = def.angularDampingRatio;
            maxSpringTorque = def.maxSpringTorque;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3ParallelJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            parallelHertz = def.hertz;
            parallelDampingRatio = def.dampingRatio;
            parallelMaxTorque = def.maxTorque;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3WeldJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            weldLinearHertz = def.linearHertz;
            weldAngularHertz = def.angularHertz;
            weldLinearDamping = def.linearDampingRatio;
            weldAngularDamping = def.angularDampingRatio;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3SphericalJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            sphericalHertz = def.hertz;
            sphericalDamping = def.dampingRatio;
            sphericalTarget = def.targetRotation.copy();
            sphericalConeAngle = b3ClampFloat(def.coneAngle, 0, .5f * B3_PI);
            float lo = b3MinFloat(def.lowerTwistAngle, def.upperTwistAngle);
            float hi = b3MaxFloat(def.lowerTwistAngle, def.upperTwistAngle);
            sphericalLowerTwist = b3ClampFloat(lo, -.99f * B3_PI, .99f * B3_PI);
            sphericalUpperTwist = b3ClampFloat(hi, -.99f * B3_PI, .99f * B3_PI);
            sphericalMaxMotorTorque = def.maxMotorTorque;
            sphericalMotorVelocity = def.motorVelocity.copy();
            sphericalMotorInFrameA = def.motorInFrameA || WORLDS.get(worldIndex).revised;
            sphericalEnableSpring = def.enableSpring;
            sphericalEnableCone = def.enableConeLimit;
            sphericalEnableTwist = def.enableTwistLimit;
            sphericalEnableMotor = def.enableMotor;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3RevoluteJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            revoluteHertz = def.hertz;
            revoluteDamping = def.dampingRatio;
            revoluteTarget = b3ClampFloat(def.targetAngle, -B3_PI, B3_PI);
            float lo = b3MinFloat(def.lowerAngle, def.upperAngle);
            float hi = b3MaxFloat(def.lowerAngle, def.upperAngle);
            revoluteLowerAngle = b3ClampFloat(lo, -.99f * B3_PI, .99f * B3_PI);
            revoluteUpperAngle = b3ClampFloat(hi, -.99f * B3_PI, .99f * B3_PI);
            revoluteMaxMotorTorque = def.maxMotorTorque;
            revoluteMaxSpringTorque = Math.max(0.0f, def.maxSpringTorque);
            revoluteMotorSpeed = def.motorSpeed;
            revoluteEnableSpring = def.enableSpring;
            revoluteEnableLimit = def.enableLimit;
            revoluteEnableMotor = def.enableMotor;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3PrismaticJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            prismaticHertz = def.hertz;
            prismaticDamping = def.dampingRatio;
            prismaticTarget = def.targetTranslation;
            prismaticLower = def.lowerTranslation;
            prismaticUpper = def.upperTranslation;
            prismaticMaxMotorForce = def.maxMotorForce;
            prismaticMotorSpeed = def.motorSpeed;
            prismaticEnableSpring = def.enableSpring;
            prismaticEnableLimit = def.enableLimit;
            prismaticEnableMotor = def.enableMotor;
        }

        JointSlot(int index, int generation, int worldIndex, int bodyA, int bodyB, int type,
                b3WheelJointDef def) {
            this(index, generation, worldIndex, bodyA, bodyB, type, def.base);
            wheelEnableSuspensionSpring = def.enableSuspensionSpring;
            wheelSuspensionHertz = def.suspensionHertz;
            wheelSuspensionDamping = def.suspensionDampingRatio;
            wheelEnableSuspensionLimit = def.enableSuspensionLimit;
            wheelLowerSuspensionLimit = def.lowerSuspensionLimit;
            wheelUpperSuspensionLimit = def.upperSuspensionLimit;
            wheelEnableSpinMotor = def.enableSpinMotor;
            wheelMaxSpinTorque = def.maxSpinTorque;
            wheelSpinSpeed = def.spinSpeed;
            wheelEnableSteering = def.enableSteering;
            wheelSteeringHertz = def.steeringHertz;
            wheelSteeringDamping = def.steeringDampingRatio;
            wheelTargetSteeringAngle = def.targetSteeringAngle;
            wheelMaxSteeringTorque = def.maxSteeringTorque;
            wheelEnableSteeringLimit = def.enableSteeringLimit;
            wheelLowerSteeringLimit = def.lowerSteeringLimit;
            wheelUpperSteeringLimit = def.upperSteeringLimit;
        }
    }

    private static int[] initialSnapshotGraphBlocks() {
        int[] blocks = new int[B3_GRAPH_COLOR_COUNT - 1];
        java.util.Arrays.fill(blocks, 1);
        return blocks;
    }

    private static final class SnapshotGraph {
        final int blockCount;
        final long[][] bodyBits;
        final int[] jointColors;
        final int[] jointLocalIndices;
        final int[] contactColors;
        final int[] contactLocalIndices;
        final java.util.ArrayList<Integer>[] jointsByColor;
        final java.util.ArrayList<Integer>[] convexContactsByColor;
        final java.util.ArrayList<Integer>[] contactsByColor;

        @SuppressWarnings("unchecked")
        SnapshotGraph(int bodyCount, int jointCount, int contactCount) {
            blockCount = b3MaxInt(1, (bodyCount + 63) / 64);
            bodyBits = new long[B3_GRAPH_COLOR_COUNT - 1][blockCount];
            jointColors = new int[jointCount];
            jointLocalIndices = new int[jointCount];
            contactColors = new int[contactCount];
            contactLocalIndices = new int[contactCount];
            java.util.Arrays.fill(jointColors, B3_NULL_INDEX);
            java.util.Arrays.fill(jointLocalIndices, B3_NULL_INDEX);
            java.util.Arrays.fill(contactColors, B3_NULL_INDEX);
            java.util.Arrays.fill(contactLocalIndices, B3_NULL_INDEX);
            jointsByColor = new java.util.ArrayList[B3_GRAPH_COLOR_COUNT];
            convexContactsByColor = new java.util.ArrayList[B3_GRAPH_COLOR_COUNT];
            contactsByColor = new java.util.ArrayList[B3_GRAPH_COLOR_COUNT];
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                jointsByColor[color] = new java.util.ArrayList<>();
                convexContactsByColor[color] = new java.util.ArrayList<>();
                contactsByColor[color] = new java.util.ArrayList<>();
            }
        }

        boolean hasBody(int color, int bodyId) {
            return (bodyBits[color][bodyId >>> 6] & (1L << (bodyId & 63))) != 0;
        }

        void setBody(int color, int bodyId) {
            bodyBits[color][bodyId >>> 6] |= 1L << (bodyId & 63);
        }
    }

    private static final class SnapshotConstraintRef {
        final boolean joint;
        final int index;
        final long order;

        SnapshotConstraintRef(boolean joint, int index, long order) {
            this.joint = joint;
            this.index = index;
            this.order = order;
        }
    }

    static final class SnapshotIslandReplaySeed {
        final int setIndex;
        final int localIndex;
        final int islandId;
        final int constraintRemoveCount;
        final int[] bodyIds;
        final int[] contactIds;
        final int[] jointIds;

        SnapshotIslandReplaySeed(int setIndex, int localIndex, int islandId, int constraintRemoveCount,
                int[] bodyIds, int[] contactIds, int[] jointIds) {
            this.setIndex = setIndex;
            this.localIndex = localIndex;
            this.islandId = islandId;
            this.constraintRemoveCount = constraintRemoveCount;
            this.bodyIds = bodyIds;
            this.contactIds = contactIds;
            this.jointIds = jointIds;
        }
    }

    static final class TriangleContactCache {
        final b3SimplexCache simplex = new b3SimplexCache();
        final b3SATCache sat = new b3SATCache();
    }

    private static final class MeshTriangleCollector implements b3MeshQueryFcn {
        int[] indices = new int[16];
        int count;
        boolean dynamic;
        final java.util.ArrayList<b3LocalManifold> manifolds = new java.util.ArrayList<>();

        b3LocalManifold manifold(int slot) {
            if (slot == manifolds.size()) {
                b3LocalManifold value = new b3LocalManifold(32);
                manifolds.add(value);
                return value;
            }
            b3LocalManifold value = manifolds.get(slot);
            value.normal.set(0, 0, 0);
            value.triangleNormal.set(0, 0, 0);
            value.triangleFlags = 0;
            value.feature = 0;
            value.i3 = 0;
            value.i2 = 0;
            value.i1 = 0;
            value.triangleIndex = 0;
            value.pointCount = 0;
            value.squaredDistance = 0;
            for (b3LocalManifoldPoint point : value.points) {
                point.point.set(0, 0, 0);
                point.separation = 0;
                point.triangleIndex = 0;
                point.pair.owner1 = point.pair.index1 = point.pair.owner2 = point.pair.index2 = 0;
            }
            return value;
        }

        @Override
        public boolean invoke(b3Vec3 a, b3Vec3 b, b3Vec3 c, int index, Object context) {
            if (!dynamic && count >= B3_MAX_MESH_CONTACT_TRIANGLES) {
                return false;
            }
            if (count == indices.length) {
                indices = java.util.Arrays.copyOf(indices, indices.length + (indices.length >> 1));
            }
            indices[count++] = index;
            return dynamic || count < B3_MAX_MESH_CONTACT_TRIANGLES;
        }
    }

    private static final class IslandSlot {
        final int id;
        boolean alive = true;
        int constraintRemoveCount;
        int setIndex;
        int localIndex = B3_NULL_INDEX;
        final java.util.ArrayList<Integer> bodies = new java.util.ArrayList<>();
        final java.util.ArrayList<Integer> contacts = new java.util.ArrayList<>();
        final java.util.ArrayList<Integer> joints = new java.util.ArrayList<>();

        IslandSlot(int id, int setIndex) {
            this.id = id;
            this.setIndex = setIndex;
        }
    }

    /**
     * Primitive reusable membership storage; avoids boxing every live solver id on every step.
     */
    private static final class IntList implements Iterable<Integer> {
        int[] values = new int[16];
        int size;

        void add(int value) {
            if (size == values.length) {
                values = java.util.Arrays.copyOf(values, values.length * 2);
            }
            values[size++] = value;
        }

        int size() {
            return size;
        }

        void clear() {
            size = 0;
        }

        @Override
        public java.util.Iterator<Integer> iterator() {
            return new java.util.Iterator<Integer>() {
                int index;

                @Override
                public boolean hasNext() {
                    return index < size;
                }

                @Override
                public Integer next() {
                    if (index >= size) {
                        throw new java.util.NoSuchElementException();
                    }
                    return values[index++];
                }
            };
        }
    }

    private static final class SolverSetSlot {
        final int setIndex;
        boolean active;
        IntList bodies = new IntList();
        IntList previousBodies = new IntList();
        IntList contacts = new IntList();
        IntList previousContacts = new IntList();
        IntList joints = new IntList();
        IntList previousJoints = new IntList();
        final IntList islands = new IntList();

        SolverSetSlot(int setIndex) {
            this.setIndex = setIndex;
        }

        void beginMembership() {
            IntList swap = bodies;
            bodies = previousBodies;
            previousBodies = swap;
            swap = contacts;
            contacts = previousContacts;
            previousContacts = swap;
            swap = joints;
            joints = previousJoints;
            previousJoints = swap;
            bodies.clear();
            contacts.clear();
            joints.clear();
        }

        void clearMembership() {
            bodies.clear();
            contacts.clear();
            joints.clear();
        }

        void clear() {
            active = false;
            clearMembership();
            previousBodies.clear();
            previousContacts.clear();
            previousJoints.clear();
            islands.clear();
        }
    }

    private static final class SensorUpdateResult {
        final ShapeSlot sensor;
        java.util.TreeMap<Integer, Integer> oldOverlaps;
        java.util.TreeMap<Integer, Integer> nextOverlaps;

        SensorUpdateResult(ShapeSlot sensor) {
            this.sensor = sensor;
        }
    }

    static final class ContactUpdateResult {
        final ContactSlot contact;
        ShapeSlot shapeA;
        ShapeSlot shapeB;
        BodySlot bodyA;
        BodySlot bodyB;
        boolean disjoint;
        boolean recycled;
        boolean wasTouching;
        int satCalls;
        int satHits;

        void countAxisTest(b3SATCache cache) {
            ++satCalls;
            satHits += cache.hit;
        }

        ContactUpdateResult(ContactSlot contact) {
            this.contact = contact;
        }

        void reset(boolean touching) {
            shapeA = null;
            shapeB = null;
            bodyA = null;
            bodyB = null;
            disjoint = false;
            recycled = false;
            wasTouching = touching;
            satCalls = 0;
            satHits = 0;
        }
    }

    private static final class SplitIslandTaskContext {
        final WorldSlot world;
        final int islandId;

        SplitIslandTaskContext(WorldSlot world, int islandId) {
            this.world = world;
            this.islandId = islandId;
        }
    }

    private static final class SolverTaskShared {
        final WorldSlot world;
        final int workerCount;
        final SolverTaskBody body;
        final java.util.concurrent.atomic.AtomicBoolean mainClaimed =
                new java.util.concurrent.atomic.AtomicBoolean();
        final java.util.concurrent.atomic.AtomicReference<Throwable> failure =
                new java.util.concurrent.atomic.AtomicReference<>();
        volatile SolverStageWork stage;
        volatile int stageVersion;
        volatile boolean done;

        SolverTaskShared(WorldSlot world, int workerCount, SolverTaskBody body) {
            this.world = world;
            this.workerCount = workerCount;
            this.body = body;
        }
    }

    private static final class SolverWorkerTask {
        final SolverTaskShared shared;
        final int workerIndex;

        SolverWorkerTask(SolverTaskShared shared, int workerIndex) {
            this.shared = shared;
            this.workerIndex = workerIndex;
        }
    }

    private static final class SolverStageWork {
        int itemCount;
        int blockCount;
        int blockSize;
        SolverStageCallback callback;
        final java.util.concurrent.atomic.AtomicInteger nextBlock =
                new java.util.concurrent.atomic.AtomicInteger();
        final java.util.concurrent.atomic.AtomicInteger remaining =
                new java.util.concurrent.atomic.AtomicInteger();

        void reset(int itemCount, int blockCount, int blockSize, SolverStageCallback callback) {
            this.itemCount = itemCount;
            this.blockCount = blockCount;
            this.blockSize = blockSize;
            this.callback = callback;
            nextBlock.set(0);
            remaining.set(blockCount);
        }
    }

    private static final class SensorToiHit {
        ShapeSlot sensor;
        ShapeSlot visitor;
        float fraction;

        SensorToiHit(ShapeSlot sensor, ShapeSlot visitor, float fraction) {
            this.sensor = sensor;
            this.visitor = visitor;
            this.fraction = fraction;
        }
    }

    private static final class PairQueryContext {
        WorldSlot world;
        java.util.ArrayList<int[]> pairs;
        b3AABB bounds;
        int queryKey;
        int queryShape;
        int treeType;
        int compoundShape;
    }

    private static final class HullEntry {
        final b3HullData hull;
        int references = 1;

        HullEntry(b3HullData hull) {
            this.hull = hull;
        }
    }

    private static final class NameEntry {
        final int id;
        final String name;
        final byte[] bytes;

        NameEntry(int id, String name, byte[] bytes) {
            this.id = id;
            this.name = name;
            this.bytes = bytes;
        }
    }

    static final class DebugShapeRestore {
        final Object[] handles;
        final int[] generations;
        final b3DestroyDebugShapeCallback destroy;
        final Object context;
        boolean finished;

        DebugShapeRestore(int count, b3DestroyDebugShapeCallback destroy, Object context) {
            handles = new Object[count];
            generations = new int[count];
            this.destroy = destroy;
            this.context = context;
        }
    }

    static final class MeshCluster {
        final b3Vec3 manifoldNormal;
        final b3Vec3 triangleNormal;
        java.util.ArrayList<b3LocalManifoldPoint> points = new java.util.ArrayList<>();

        MeshCluster(b3Vec3 manifoldNormal, b3Vec3 triangleNormal) {
            this.manifoldNormal = manifoldNormal.copy();
            this.triangleNormal = triangleNormal.copy();
        }
    }

    private static final class MeshPoint2D {
        final b3Vec2 p;
        final float separation;
        final int original;

        MeshPoint2D(b3Vec2 p, float separation, int original) {
            this.p = p;
            this.separation = separation;
            this.original = original;
        }
    }

    private static final class FoundFeatures {
        final java.util.ArrayList<Long> edges = new java.util.ArrayList<>();
        final java.util.ArrayList<Integer> vertices = new java.util.ArrayList<>();

        boolean addEdge(int a, int b) {
            long lo = b3MinInt(a, b) & 0xffffffffL;
            long hi = b3MaxInt(a, b) & 0xffffffffL;
            long key = lo << 32 | hi;
            if (edges.contains(key)) {
                return false;
            }
            if (edges.size() == 64) {
                return true;
            }
            edges.add(key);
            return true;
        }

        boolean hasEdge(int a, int b) {
            long lo = b3MinInt(a, b) & 0xffffffffL;
            long hi = b3MaxInt(a, b) & 0xffffffffL;
            return edges.contains(lo << 32 | hi);
        }

        boolean addVertex(int value) {
            if (vertices.contains(value)) {
                return false;
            }
            if (vertices.size() == 64) {
                return true;
            }
            vertices.add(value);
            return true;
        }

        void addTriangle(b3LocalManifold m) {
            addEdge(m.i1, m.i2);
            addEdge(m.i2, m.i3);
            addEdge(m.i3, m.i1);
            addVertex(m.i1);
            addVertex(m.i2);
            addVertex(m.i3);
        }
    }

    /**
     * Persistent Java 11 structure-of-arrays body state shared with optional solver backends.
     * Slot zero is the immutable static-body lane; live bodies use {@code body.index + 1}.
     */
    static final class SolverBodyStore {
        float[] linearVelocityX = new float[0];
        float[] linearVelocityY = new float[0];
        float[] linearVelocityZ = new float[0];
        float[] angularVelocityX = new float[0];
        float[] angularVelocityY = new float[0];
        float[] angularVelocityZ = new float[0];
        float[] deltaPositionX = new float[0];
        float[] deltaPositionY = new float[0];
        float[] deltaPositionZ = new float[0];
        float[] deltaRotationX = new float[0];
        float[] deltaRotationY = new float[0];
        float[] deltaRotationZ = new float[0];
        float[] deltaRotationS = new float[0];
        float[] localInertia00 = new float[0];
        float[] localInertia01 = new float[0];
        float[] localInertia02 = new float[0];
        float[] localInertia11 = new float[0];
        float[] localInertia12 = new float[0];
        float[] localInertia22 = new float[0];
        float[] inverseMass = new float[0];
        float[] linearDamping = new float[0];
        float[] angularDamping = new float[0];
        float[] gravityScale = new float[0];
        float[] forceX = new float[0];
        float[] forceY = new float[0];
        float[] forceZ = new float[0];
        float[] torqueX = new float[0];
        float[] torqueY = new float[0];
        float[] torqueZ = new float[0];
        float[] worldInertia00 = new float[0];
        float[] worldInertia01 = new float[0];
        float[] worldInertia02 = new float[0];
        float[] worldInertia11 = new float[0];
        float[] worldInertia12 = new float[0];
        float[] worldInertia22 = new float[0];
        // Rotation introduces float rounding asymmetry. Native multiplication retains all nine entries.
        float[] worldInertia10 = new float[0];
        float[] worldInertia20 = new float[0];
        float[] worldInertia21 = new float[0];
        float[] baseRotationX = new float[0];
        float[] baseRotationY = new float[0];
        float[] baseRotationZ = new float[0];
        float[] baseRotationS = new float[0];
        int[] bodyFlags = new int[0];
        int capacity;
        int generation;
        boolean active;

        void begin(SolverState[] states) {
            ensureCapacity(states.length + 1);
            linearVelocityX[0] = linearVelocityY[0] = linearVelocityZ[0] = 0.0f;
            angularVelocityX[0] = angularVelocityY[0] = angularVelocityZ[0] = 0.0f;
            deltaPositionX[0] = deltaPositionY[0] = deltaPositionZ[0] = 0.0f;
            deltaRotationX[0] = deltaRotationY[0] = deltaRotationZ[0] = 0.0f;
            deltaRotationS[0] = 1.0f;
            java.util.Arrays.fill(bodyFlags, 0, states.length + 1, 0);
            for (SolverState state : states) {
                if (state == null) {
                    continue;
                }
                BodySlot body = state.body;
                int slot = body.index + 1;
                linearVelocityX[slot] = state.linearVelocity.x;
                linearVelocityY[slot] = state.linearVelocity.y;
                linearVelocityZ[slot] = state.linearVelocity.z;
                angularVelocityX[slot] = state.angularVelocity.x;
                angularVelocityY[slot] = state.angularVelocity.y;
                angularVelocityZ[slot] = state.angularVelocity.z;
                deltaPositionX[slot] = state.deltaPosition.x;
                deltaPositionY[slot] = state.deltaPosition.y;
                deltaPositionZ[slot] = state.deltaPosition.z;
                deltaRotationX[slot] = state.deltaRotation.v.x;
                deltaRotationY[slot] = state.deltaRotation.v.y;
                deltaRotationZ[slot] = state.deltaRotation.v.z;
                deltaRotationS[slot] = state.deltaRotation.s;
                b3Matrix3 inertia = body.gyroInertia;
                localInertia00[slot] = inertia.cx.x;
                localInertia01[slot] = inertia.cy.x;
                localInertia02[slot] = inertia.cz.x;
                localInertia11[slot] = inertia.cy.y;
                localInertia12[slot] = inertia.cz.y;
                localInertia22[slot] = inertia.cz.z;
                inverseMass[slot] = body.inverseMass;
                linearDamping[slot] = body.linearDamping;
                angularDamping[slot] = body.angularDamping;
                gravityScale[slot] = body.gravityScale;
                forceX[slot] = body.force.x;
                forceY[slot] = body.force.y;
                forceZ[slot] = body.force.z;
                torqueX[slot] = body.torque.x;
                torqueY[slot] = body.torque.y;
                torqueZ[slot] = body.torque.z;
                b3Matrix3 worldInertia = body.worldInverseInertia;
                worldInertia10[slot] = worldInertia.cx.y;
                worldInertia20[slot] = worldInertia.cx.z;
                worldInertia21[slot] = worldInertia.cy.z;
                worldInertia00[slot] = worldInertia.cx.x;
                worldInertia01[slot] = worldInertia.cy.x;
                worldInertia02[slot] = worldInertia.cz.x;
                worldInertia11[slot] = worldInertia.cy.y;
                worldInertia12[slot] = worldInertia.cz.y;
                worldInertia22[slot] = worldInertia.cz.z;
                baseRotationX[slot] = body.rotation.v.x;
                baseRotationY[slot] = body.rotation.v.y;
                baseRotationZ[slot] = body.rotation.v.z;
                baseRotationS[slot] = body.rotation.s;
                int flags = 1;
                if (body.motionLocks.linearX) {
                    flags |= 1 << 1;
                }
                if (body.motionLocks.linearY) {
                    flags |= 1 << 2;
                }
                if (body.motionLocks.linearZ) {
                    flags |= 1 << 3;
                }
                if (body.motionLocks.angularX) {
                    flags |= 1 << 4;
                }
                if (body.motionLocks.angularY) {
                    flags |= 1 << 5;
                }
                if (body.motionLocks.angularZ) {
                    flags |= 1 << 6;
                }
                if (body.allowFastRotation) {
                    flags |= 1 << 7;
                }
                if (!body.enableGyroscopicTorque) {
                    flags |= B3_BODY_SKIP_GYRO;
                }
                bodyFlags[slot] = flags;
            }
            active = true;
        }

        void finish(SolverState[] states) {
            if (!active) {
                return;
            }
            for (SolverState state : states) {
                if (state == null) {
                    continue;
                }
                int slot = state.body.index + 1;
                state.linearVelocity.set(linearVelocityX[slot], linearVelocityY[slot],
                        linearVelocityZ[slot]);
                state.angularVelocity.set(angularVelocityX[slot], angularVelocityY[slot],
                        angularVelocityZ[slot]);
                state.deltaPosition.set(deltaPositionX[slot], deltaPositionY[slot],
                        deltaPositionZ[slot]);
                state.deltaRotation.v.set(deltaRotationX[slot], deltaRotationY[slot],
                        deltaRotationZ[slot]);
                state.deltaRotation.s = deltaRotationS[slot];
            }
            active = false;
        }

        private void ensureCapacity(int required) {
            if (capacity >= required) {
                return;
            }
            int next = capacity == 0 ? 16 : capacity;
            while (next < required) {
                next = next + (next >> 1) + 1;
            }
            linearVelocityX = java.util.Arrays.copyOf(linearVelocityX, next);
            linearVelocityY = java.util.Arrays.copyOf(linearVelocityY, next);
            linearVelocityZ = java.util.Arrays.copyOf(linearVelocityZ, next);
            angularVelocityX = java.util.Arrays.copyOf(angularVelocityX, next);
            angularVelocityY = java.util.Arrays.copyOf(angularVelocityY, next);
            angularVelocityZ = java.util.Arrays.copyOf(angularVelocityZ, next);
            deltaPositionX = java.util.Arrays.copyOf(deltaPositionX, next);
            deltaPositionY = java.util.Arrays.copyOf(deltaPositionY, next);
            deltaPositionZ = java.util.Arrays.copyOf(deltaPositionZ, next);
            deltaRotationX = java.util.Arrays.copyOf(deltaRotationX, next);
            deltaRotationY = java.util.Arrays.copyOf(deltaRotationY, next);
            deltaRotationZ = java.util.Arrays.copyOf(deltaRotationZ, next);
            deltaRotationS = java.util.Arrays.copyOf(deltaRotationS, next);
            localInertia00 = java.util.Arrays.copyOf(localInertia00, next);
            localInertia01 = java.util.Arrays.copyOf(localInertia01, next);
            localInertia02 = java.util.Arrays.copyOf(localInertia02, next);
            localInertia11 = java.util.Arrays.copyOf(localInertia11, next);
            localInertia12 = java.util.Arrays.copyOf(localInertia12, next);
            localInertia22 = java.util.Arrays.copyOf(localInertia22, next);
            inverseMass = java.util.Arrays.copyOf(inverseMass, next);
            linearDamping = java.util.Arrays.copyOf(linearDamping, next);
            angularDamping = java.util.Arrays.copyOf(angularDamping, next);
            gravityScale = java.util.Arrays.copyOf(gravityScale, next);
            forceX = java.util.Arrays.copyOf(forceX, next);
            forceY = java.util.Arrays.copyOf(forceY, next);
            forceZ = java.util.Arrays.copyOf(forceZ, next);
            torqueX = java.util.Arrays.copyOf(torqueX, next);
            torqueY = java.util.Arrays.copyOf(torqueY, next);
            torqueZ = java.util.Arrays.copyOf(torqueZ, next);
            worldInertia10 = java.util.Arrays.copyOf(worldInertia10, next);
            worldInertia20 = java.util.Arrays.copyOf(worldInertia20, next);
            worldInertia21 = java.util.Arrays.copyOf(worldInertia21, next);
            worldInertia00 = java.util.Arrays.copyOf(worldInertia00, next);
            worldInertia01 = java.util.Arrays.copyOf(worldInertia01, next);
            worldInertia02 = java.util.Arrays.copyOf(worldInertia02, next);
            worldInertia11 = java.util.Arrays.copyOf(worldInertia11, next);
            worldInertia12 = java.util.Arrays.copyOf(worldInertia12, next);
            worldInertia22 = java.util.Arrays.copyOf(worldInertia22, next);
            baseRotationX = java.util.Arrays.copyOf(baseRotationX, next);
            baseRotationY = java.util.Arrays.copyOf(baseRotationY, next);
            baseRotationZ = java.util.Arrays.copyOf(baseRotationZ, next);
            baseRotationS = java.util.Arrays.copyOf(baseRotationS, next);
            bodyFlags = java.util.Arrays.copyOf(bodyFlags, next);
            capacity = next;
            generation++;
        }
    }

    static final class SolverState {
        private final b3Vec3 initialLinear = new b3Vec3();
        private final b3Vec3 initialAngular = new b3Vec3();
        BodySlot body;
        final b3Pos previousCenter = new b3Pos();
        final b3Pos previousPosition = new b3Pos();
        final b3Quat previousRotation = new b3Quat();
        b3Vec3 linearVelocity = new b3Vec3();
        b3Vec3 angularVelocity = new b3Vec3();
        final b3Vec3 deltaPosition = new b3Vec3();
        final b3Quat deltaRotation = new b3Quat();
        boolean sleepEligible;
        boolean fast;
        boolean hadTimeOfImpact;
        boolean speedCapped;
        int distanceIterations;
        int pushBackIterations;
        int rootIterations;
        b3BodyMoveEvent moveEvent;

        void reset(BodySlot value) {
            body = value;
            previousCenter.set(value.worldCenter);
            previousPosition.set(value.position);
            copyQuatInto(previousRotation, value.rotation);
            linearVelocity.set(value.linearVelocity);
            angularVelocity.set(value.angularVelocity);
            deltaPosition.set(0.0f, 0.0f, 0.0f);
            deltaRotation.v.set(0.0f, 0.0f, 0.0f);
            deltaRotation.s = 1.0f;
            sleepEligible = false;
            fast = false;
            hadTimeOfImpact = false;
            speedCapped = false;
            distanceIterations = pushBackIterations = rootIterations = 0;
            moveEvent = null;
        }
    }

    static final class Softness {
        float biasRate;
        float massScale;
        float impulseScale;

        Softness() {
        }

        Softness(float biasRate, float massScale, float impulseScale) {
            this.biasRate = biasRate;
            this.massScale = massScale;
            this.impulseScale = impulseScale;
        }
    }

    /**
     * Per-physics-thread temporaries. Objects never escape a solver operation.
     */
    private static final class SolverScratch {
        final b3WorldTransform worldTransformA = new b3WorldTransform();
        final b3WorldTransform worldTransformB = new b3WorldTransform();
        final b3Quat q = new b3Quat();
        final b3Quat q2 = new b3Quat();
        final b3Quat relativeRotation = new b3Quat();
        final b3Quat deltaA = new b3Quat();
        final b3Quat deltaB = new b3Quat();
        final b3Quat conjugate = new b3Quat();
        final b3Matrix3 inertia = new b3Matrix3();
        final b3Matrix3 jacobian = new b3Matrix3();
        final b3Matrix3 rotationMatrix = new b3Matrix3();
        final b3Matrix3 matrixProduct = new b3Matrix3();
        final b3Matrix3 transposeMatrix = new b3Matrix3();
        final b3Matrix3 inertiaSum = new b3Matrix3();
        final b3Matrix3 recycleMatrixA = new b3Matrix3();
        final b3Matrix3 recycleMatrixB = new b3Matrix3();
        final b3Vec3 t1 = new b3Vec3();
        final b3Vec3 t2 = new b3Vec3();
        final b3Vec3 t3 = new b3Vec3();
        final b3Vec3 crossA = new b3Vec3();
        final b3Vec3 crossB = new b3Vec3();
        final b3Vec3 crossC = new b3Vec3();
        final b3Vec3 omega1 = new b3Vec3();
        final b3Vec3 omega2 = new b3Vec3();
        final b3Vec3 delta = new b3Vec3();
        final b3Vec3 residual = new b3Vec3();
        final b3Vec3 solution = new b3Vec3();
        final b3Vec3 maxExtent = new b3Vec3();
        final b3Vec3 deltaRotation = new b3Vec3();
        final b3Vec3 centerA = new b3Vec3();
        final b3Vec3 centerB = new b3Vec3();
        final b3Vec3 finalizeLocalOmega = new b3Vec3();
        final b3Vec3 finalizeLocalDeltaRotation = new b3Vec3();
        final b3Vec3 finalizeRotatedCenter = new b3Vec3();
        final b3AABB computedAabb = new b3AABB();
        final b3AABB oldAabb = new b3AABB();
        final b3Vec3 rnA = new b3Vec3();
        final b3Vec3 rnB = new b3Vec3();
        final b3Vec3 rtA1 = new b3Vec3();
        final b3Vec3 rtA2 = new b3Vec3();
        final b3Vec3 rtB1 = new b3Vec3();
        final b3Vec3 rtB2 = new b3Vec3();
        final b3Transform relativePose = new b3Transform();
        final b3Vec3 relativeDelta = new b3Vec3();
        final b3Vec3 deltaCenter = new b3Vec3();
        final b3Vec3 recycleRA = new b3Vec3();
        final b3Vec3 recycleRB = new b3Vec3();
        final int[] oldFeatureIds = new int[B3_MAX_MANIFOLD_POINTS];
        final float[] oldNormalImpulses = new float[B3_MAX_MANIFOLD_POINTS];
        final float[] oldTotalNormalImpulses = new float[B3_MAX_MANIFOLD_POINTS];
        final float[] oldNormalVelocities = new float[B3_MAX_MANIFOLD_POINTS];
        final b3LocalManifold localManifold = new b3LocalManifold(32);
    }

    static final class ConstraintPoint {
        final b3Vec3 rA = new b3Vec3();
        final b3Vec3 rB = new b3Vec3();
        float baseSeparation;
        float relativeVelocity;
        float normalImpulse;
        float totalNormalImpulse;
        float restitutionImpulse;
        float normalMass;
        float leverArm;
    }

    static final class ManifoldConstraint {
        ConstraintPoint[] points;
        private ConstraintPoint[][] pointRanges;

        // A persistent contact often alternates between one and four points. Only the
        // active prefix participates in solving. Reuse its points when the count changes.
        private void selectPoints(int count) {
            if (points == null) {
                points = new ConstraintPoint[count];
                for (int i = 0; i < count; ++i) {
                    points[i] = new ConstraintPoint();
                }
            } else if (points.length != count) {
                if (pointRanges == null) {
                    pointRanges = new ConstraintPoint[B3.B3_MAX_MANIFOLD_POINTS + 1][];
                    pointRanges[points.length] = points;
                }
                if (pointRanges[count] == null) {
                    ConstraintPoint[] longest = points;
                    for (ConstraintPoint[] range : pointRanges) {
                        if (range != null && range.length > longest.length) {
                            longest = range;
                        }
                    }
                    pointRanges[count] = java.util.Arrays.copyOf(longest, count);
                    for (int i = longest.length; i < count; ++i) {
                        pointRanges[count][i] = new ConstraintPoint();
                    }
                }
                points = pointRanges[count];
            }
        }

        b3Manifold manifold;
        final b3Vec3 normal = new b3Vec3();
        final b3Vec3 tangent1 = new b3Vec3();
        final b3Vec3 tangent2 = new b3Vec3();
        final b3Vec3 originA = new b3Vec3();
        final b3Vec3 originB = new b3Vec3();
        b3Vec3 rollingImpulse = new b3Vec3();
        final b3Matrix2 tangentMass = new b3Matrix2();
        final b3Vec2 frictionImpulse = new b3Vec2();
        float twistMass;
        float twistImpulse;
        float tangentVelocity1;
        float tangentVelocity2;
    }

    static final class ContactConstraint {
        ManifoldConstraint[] manifolds;
        ContactSlot contact;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 rollingMass;
        b3Manifold sourceManifold;
        b3Manifold[] sourceManifolds;
        final b3Matrix3 rollingMassStorage = new b3Matrix3();
        final b3Vec3 sourceTangentVelocity = new b3Vec3();
        Softness softness;
        boolean wide;
        boolean directWide;
        boolean current;
        boolean liftToi;
        boolean enableHitEvents;
        boolean meshContact;
        float invMassA;
        float invMassB;
        float friction;
        float restitution;
        float rollingResistance;
        float warmStartScale;

        // Only shallow contacts become rigid after TOI. Deeper secondary contacts
        // still need push-out, in particular on adjacent mesh triangles.
        float solverSeparation(float separation) {
            if (liftToi && separation > -2.0f * B3_LINEAR_SLOP()) {
                return b3MaxFloat(separation, 0.01f * B3_LINEAR_SLOP());
            }
            return separation;
        }
    }

    private static final class ContactConstraintPool {
        final java.util.ArrayList<ContactConstraint> constraints = new java.util.ArrayList<>();
        int cursor;

        void reset() {
            cursor = 0;
        }

        ContactConstraint obtain(b3Manifold[] manifolds, boolean prepareScalar) {
            ContactConstraint constraint;
            if (cursor == constraints.size()) {
                constraint = new ContactConstraint();
                constraints.add(constraint);
            } else {
                constraint = constraints.get(cursor);
            }
            cursor++;
            if (!prepareScalar) {
                return constraint;
            }
            if (constraint.manifolds == null || constraint.manifolds.length != manifolds.length) {
                constraint.manifolds = new ManifoldConstraint[manifolds.length];
            }
            for (int i = 0; i < manifolds.length; ++i) {
                ManifoldConstraint manifold = constraint.manifolds[i];
                if (manifold == null) {
                    manifold = new ManifoldConstraint();
                    constraint.manifolds[i] = manifold;
                }
                int pointCount = manifolds[i].pointCount;
                manifold.selectPoints(pointCount);
            }
            return constraint;
        }
    }

    private static final class DistanceConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Vec3 anchorA;
        b3Vec3 anchorB;
        b3Vec3 deltaCenter;
        Softness distanceSoftness;
        Softness constraintSoftness;
        float invMassA;
        float invMassB;
        float axialMass;
    }

    private static final class DistanceVelocity {
        b3Vec3 vA;
        b3Vec3 wA;
        b3Vec3 vB;
        b3Vec3 wB;
    }

    private static final class MotorConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 angularMass;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        Softness linearSpring;
        Softness angularSpring;
        float invMassA;
        float invMassB;
    }

    private static final class MotorVelocity {
        b3Vec3 vA;
        b3Vec3 wA;
        b3Vec3 vB;
        b3Vec3 wB;
    }

    private static final class ParallelConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        Softness softness;
        boolean fixedRotation;
    }

    private static final class WeldConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 angularMass;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        Softness linearSpring;
        Softness angularSpring;
        float invMassA;
        float invMassB;
        boolean fixedRotation;
    }

    private static final class SphericalConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 rotationMass;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        b3Vec3 swingAxis = new b3Vec3();
        b3Vec3 twistJacobian = new b3Vec3();
        Softness springSoftness;
        Softness constraintSoftness;
        float invMassA;
        float invMassB;
        float swingMass;
        float twistMass;
        boolean fixedRotation;
    }

    private static final class RevoluteConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        b3Vec3 axis;
        Softness springSoftness;
        Softness constraintSoftness;
        float invMassA;
        float invMassB;
        float axialMass;
        boolean fixedRotation;
    }

    private static final class PrismaticConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 rotationMass;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        b3Vec3 axis;
        b3Vec3 perpY;
        b3Vec3 perpZ;
        Softness springSoftness;
        Softness constraintSoftness;
        float invMassA;
        float invMassB;
        boolean fixedRotation;
    }

    private static final class PrismaticVelocity {
        b3Vec3 vA;
        b3Vec3 wA;
        b3Vec3 vB;
        b3Vec3 wB;
        float impulse;
    }

    private static final class WheelConstraint {
        JointSlot joint;
        BodySlot bodyA;
        BodySlot bodyB;
        SolverState stateA;
        SolverState stateB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Transform frameA;
        b3Transform frameB;
        b3Vec3 deltaCenter;
        Softness suspensionSoftness;
        Softness steeringSoftness;
        Softness constraintSoftness;
        float invMassA;
        float invMassB;
        float spinMass;
        float suspensionMass;
        float steeringMass;
        boolean fixedRotation;
    }

    private static final class SolverGraph {
        final java.util.ArrayList<PreparedJoint>[] joints;
        final java.util.ArrayList<ContactConstraint>[] contacts;
        final ContactConstraint[][] contactArrays = new ContactConstraint[B3_GRAPH_COLOR_COUNT][];
        final Object[] preparedContacts = new Object[B3_GRAPH_COLOR_COUNT];

        @SuppressWarnings("unchecked")
        SolverGraph() {
            joints = new java.util.ArrayList[B3_GRAPH_COLOR_COUNT];
            contacts = new java.util.ArrayList[B3_GRAPH_COLOR_COUNT];
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                joints[color] = new java.util.ArrayList<>();
                contacts[color] = new java.util.ArrayList<>();
                contactArrays[color] = new ContactConstraint[0];
            }
        }

        void reset() {
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                joints[color].clear();
                contacts[color].clear();
                preparedContacts[color] = null;
            }
        }

        void seal() {
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                int size = contacts[color].size();
                if (contactArrays[color].length != size) {
                    contactArrays[color] = new ContactConstraint[size];
                }
                contacts[color].toArray(contactArrays[color]);
            }
        }

        boolean canUsePersistentBodyStore() {
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                if (!joints[color].isEmpty()) {
                    return false;
                }
                for (ContactConstraint contact : contactArrays[color]) {
                    if (!contact.wide) {
                        return false;
                    }
                }
            }
            return true;
        }

        void prepareContacts(B3SolverBackend backend, SolverBodyStore bodyStore,
                boolean useBodyStore) {
            for (int color = 0; color < B3_GRAPH_COLOR_COUNT; ++color) {
                preparedContacts[color] = backend.prepareContacts(bodyStore, useBodyStore,
                        contactArrays[color]);
            }
        }
    }

    private static final class PreparedJoint {
        JointSlot joint;
        int type;
        DistanceConstraint distance;
        MotorConstraint motor;
        ParallelConstraint parallel;
        WeldConstraint weld;
        SphericalConstraint spherical;
        RevoluteConstraint revolute;
        PrismaticConstraint prismatic;
        WheelConstraint wheel;
    }
}
