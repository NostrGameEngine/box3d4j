package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * Executable coverage ledger for the enabled tests in pinned {@code vendor/box3d/test}.
 */
final class UpstreamUnitInventoryParityTest {
    private static final Pattern TOP_LEVEL = Pattern.compile(
            "(?m)^\\s*MAYBE_RUN_TEST\\(\\s*([A-Za-z0-9_]+)\\s*\\);");
    private static final Pattern SUBTEST = Pattern.compile(
            "(?m)^\\s*RUN_(?:SUBTEST|MEASUREMENT)\\(\\s*([A-Za-z0-9_]+)\\s*\\);");

    private static final Map<String, Integer> SUBTEST_COUNTS = Map.ofEntries(
            Map.entry("test_allocator.c", 3),
            Map.entry("test_bitset.c", 2),
            Map.entry("test_body.c", 13),
            Map.entry("test_body_query.c", 31),
            Map.entry("test_broad_phase.c", 2),
            Map.entry("test_collision.c", 4),
            Map.entry("test_compound.c", 34),
            Map.entry("test_container.c", 8),
            Map.entry("test_determinism.c", 6),
            Map.entry("test_distance.c", 12),
            Map.entry("test_dynamic_tree.c", 8),
            Map.entry("test_hash.c", 13),
            Map.entry("test_height_field.c", 15),
            Map.entry("test_hull.c", 23),
            Map.entry("test_joint.c", 26),
            Map.entry("test_large_world.c", 3),
            Map.entry("test_manifold.c", 21),
            Map.entry("test_mesh.c", 17),
            Map.entry("test_mover.c", 22),
            Map.entry("test_name_cache.c", 3),
            Map.entry("test_recording.c", 24),
            Map.entry("test_restitution.c", 14),
            Map.entry("test_sat.c", 7),
            Map.entry("test_shape.c", 30),
            Map.entry("test_step.c", 11),
            Map.entry("test_vehicle.c", 10),
            Map.entry("test_world.c", 28));

    /**
     * These test the private C block allocator and macro-generated raw arrays. Java deliberately
     * uses allocator callbacks plus typed arrays/collections, matching the adjacent Box2D4J port.
     */
    private static final Set<String> C_ONLY = Set.of(
            "TestBlockAllocate", "TestBlockClear",
            "TestCreateDestroy", "TestAccess", "TestIteration", "TestArrayOfStruct",
            "TestStructWithArray", "TestArrayEmplace", "TestArrayRemove", "TestArrayPop");

    /**
     * Native scenarios without a corresponding Java test. Keep the names explicit so changes to
     * the upstream suite and new Java ports both require updating the inventory.
     */
    private static final Set<String> NATIVE_SCENARIOS = Set.of(
            "AlternateTest",
            "DeferredJoinTest",
            "HeightFieldNeighborNormals",
            "HillClimb",
            "LedgeDrop",
            "MeshApexContact",
            "MeshCapsuleOverCrest",
            "MeshEdgeAngles",
            "MeshGhostOracle",
            "MeshHullOnSaddleRidge",
            "MeshManyTriangles",
            "MeshPeelCylinder",
            "MeshSphereOnRidge",
            "MeshVertexRing",
            "MeshWideHullSlide",
            "MixedSceneTest",
            "MultithreadedDeterminism",
            "NeighborNormalDispatch",
            "PhasedRecordingTest",
            "PooledPullTest",
            "ReverseOrderTest",
            "SettleFlat",
            "ShapeApplyWindWakeTest",
            "ShapeBuoyancyContinuityTest",
            "ShapeMaterialRecycleTest",
            "ShapeSetGeometryCentroidTest",
            "SleepAfterRestore",
            "SlopeSleep",
            "SplitBatchTest",
            "StaleMoveIndexSleep",
            "SubmergedCapsuleTest",
            "SubmergedHullTest",
            "TestConstraintForceAndTorque",
            "TestJointReleasesLoad",
            "TestKinematicJointFan",
            "TestMotionLockJointCoupled",
            "TestMotionLockJointFar",
            "TestMotionLockJointPlatform",
            "TestMotionLockJointRedundant",
            "TestOverflowColorLarge",
            "TestRevoluteSpringShortWay",
            "TestWheelSteeringShortWay",
            "ThreadedBuoyancy",
            "TireJointReplay",
            "TreeCrash",
            "TreeGlance",
            "TreeHeadOn",
            "TreeSideSwipe");

    /**
     * Upstream names whose direct translation or native corpus has a descriptive JUnit method name.
     * Width and worker coverage are exercised by the scalar and SIMD Gradle gates on both hosts.
     */
    private static final Map<String, String> ALIASES = Map.ofEntries(
            Map.entry("CreateHullThinSlabTest",
                    "compareRejectedSlabsAndSurvivingHullHashes"),
            Map.entry("EmptyWorldTest",
                    "comparePushAndPull"),
            Map.entry("EnqueueOnlyTest",
                    "typedPushCanJoinWithoutFinishOnASingleWorker"),
            Map.entry("FixedRotationRejectsSpin",
                    "fixedRotationClearsAngularVelocityWithoutChangingDefinition"),
            Map.entry("Hull2DExactMergeTest",
                    "allHullFlagsMatchCollinearAndPolygonInputs"),
            Map.entry("Hull2DIndexOrderTest",
                    "allHullFlagsMatchCollinearAndPolygonInputs"),
            Map.entry("Hull2DKeepCollinearTest",
                    "allHullFlagsMatchCollinearAndPolygonInputs"),
            Map.entry("Hull2DNearCollinearTest",
                    "allHullFlagsMatchCollinearAndPolygonInputs"),
            Map.entry("JoinPlacementTest",
                    "comparePushAndPull"),
            Map.entry("SerialPullTest",
                    "comparePushAndPull"),
            Map.entry("ShapeApplyBuoyancyTest",
                    "buoyancyAndWindMatchNativeVelocitiesAndDragLimits"),
            Map.entry("ShapeWindStabilityTest",
                    "buoyancyAndWindMatchNativeVelocitiesAndDragLimits"),
            Map.entry("TestMotionLockJoint",
                    "motionLocksMatchOneTwoAndThreeAxisBlocks"),
            Map.entry("TestMotionLockJointLinear",
                    "motionLocksMatchOneTwoAndThreeAxisBlocks"),
            Map.entry("TestMotionLockJointRotation",
                    "motionLocksMatchOneTwoAndThreeAxisBlocks"),
            Map.entry("TestMoverJoint",
                    "moverTracksPlanarVelocityWithClampedImpulse"),
            Map.entry("TestOverlapStaticDuringStep",
                    "staticQueriesDoNotWaitForStepMonitorOrVisitMovingShapes"),
            Map.entry("TestPogoJoint",
                    "pogoMatchesOffCenterForcesAndSpringVelocity"),
            Map.entry("TestSphericalMotorFrame",
                    "sphericalMotorFollowsFrameAAndClearsTorqueOnFixedRotation"),
            Map.entry("TireJointApi",
                    "tireFrictionAndBrakingMatchNativeImpulses"),
            Map.entry("AABBTest", "aabbValidityOverlapAndContainmentMatchUpstream"),
            Map.entry("AllOps", "allRecordedOperationsRoundTripThroughValidatorFileAndPlayer"),
            Map.entry("CacheUnit", "cacheUnitDeduplicatesAndSupportsArbitraryLength"),
            Map.entry("CompoundMeshContactMaterial", "nativeCompoundCallbacksAndGraphMatchWithOneWorker"),
            Map.entry("CompoundMeshManyMaterials",
                    "nativeBlobsMatchAllChildKindsSharedGeometryAnd256MaterialMaps"),
            Map.entry("CompoundMeshMaterialRemap",
                    "nativeBlobsMatchAllChildKindsSharedGeometryAnd256MaterialMaps"),
            Map.entry("CorruptCompound", "corruptCompoundRegistryEntriesFailReplayWithoutLeakingWorlds"),
            Map.entry("CrossPlatformTest", "fallingRagdollsMatchesPinnedNativeRun"),
            Map.entry("CrossWidthReplay", "nativeRecordingsReplayWithOneWorker"),
            Map.entry("DebugShapeCallbacks", "journalCreatedDebugShapesRebuildAndBalanceAcrossRewind"),
            Map.entry("DestroyAllBodiesWorld", "createThenDestroyEveryBodyLeavesZeroCounter"),
            Map.entry("DropTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("EdgePairSweepTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("EmptyWorld", "emptyWorldStepsAndBecomesInvalidAfterDestroy"),
            Map.entry("EmptyWorldRoundTrip", "emptyWorldRoundTripRestartsInPlace"),
            Map.entry("EnableContactRecyclingTest",
                    "contactRecyclingCreationAndRuntimeFlagsStaySynchronized"),
            Map.entry("EnableSleepFlagSyncTest", "enablingSleepAfterCreationSurvivesTheNextStep"),
            Map.entry("EnableSleepNoopUnlockTest", "noOpSleepEnableDoesNotBlockTheNextMutation"),
            Map.entry("EnergyTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("FaceAxisASeparatedTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("FaceAxisBSeparatedTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("FaceFarSeparatedTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("FarCubeSphereMass", "farCubeOfSpheresKeepsItsSymmetricInertia"),
            Map.entry("FarSingleSphereMass", "farSingleSphereMassUsesTheBodyCenterOfMassFrame"),
            Map.entry("FlatLandingTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("GeometryHashCollision", "geometryRegistryUsesFullWidthHashAndExactCollisionChains"),
            Map.entry("GeometryMutatorReplay", "allRecordedOperationsRoundTripThroughValidatorFileAndPlayer"),
            Map.entry("HeadOnTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("HelloWorld", "helloWorldSettlesTheCubeOnTheGround"),
            Map.entry("HullDedup", "sharedHullUsesOneRegistryEntry"),
            Map.entry("ImpulseTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("IsotropicInertiaTolerance",
                    "nativeIsotropicClassificationIncludesThresholdNeighborsAndFixedRotation"),
            Map.entry("KeyframeHandleReuse", "persistentDebugShapeHandlesSurviveKeyframeScrubbing"),
            Map.entry("LargeWorldAABBTest", "originHullBoundsMatchTheEnabledFatAabbCase"),
            Map.entry("LargeWorldBulletTest", "upstreamLargeWorldScenariosMatchNative"),
            Map.entry("LargeWorldManifoldTest",
                    "overlappingCubeManifoldMatchesTheEnabledLargeWorldOriginCase"),
            Map.entry("LargeWorldQueryTest", "upstreamLargeWorldScenariosMatchNative"),
            Map.entry("LargeWorldStackTest", "upstreamLargeWorldScenariosMatchNative"),
            Map.entry("MidStreamContacts", "settledMidStreamContactSnapshotValidates"),
            Map.entry("MidStreamNoContacts", "midStreamSnapshotWithoutContactsValidates"),
            Map.entry("MoverBodyMaterialIndices",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverBodySkipsMeshAndCompound",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverHeightFieldBackside",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverHeightFieldClockwise",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverHeightFieldReport", "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverMeshBackside", "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverMeshMirroredScale", "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverWorldCompoundMeshMaterials",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverWorldMeshMaterialClamp",
                    "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MoverWorldMeshMaterials", "nativePlanesWindingMetadataAndWorldMaterialRemappingMatch"),
            Map.entry("MultithreadingTest", "fallingRagdollsIsDeterministicAcrossUpstreamWorkerCounts"),
            Map.entry("NameRoundTrip", "namesRoundTripThroughSnapshotSeededRecording"),
            Map.entry("NormalVelocityTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("OffsetFaceAxisBTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("OffsetHullOracleTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("OvershootTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("PhaseTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("PlayerAccessors", "populatedSeedPlayerAccessorsAndPolicyMatchUpstream"),
            Map.entry("PreSolveRejectRecycleTest",
                    "preSolveRejectionInvalidatesTheEmptyCacheBeforeAcceptingAgain"),
            Map.entry("QueryReplay", "allSevenRecordedQueriesReplayAtMidFrame"),
            Map.entry("RayCastCapsuleCapTest", "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastCapsuleClipTest", "capsuleRayCastCoversTransverseCapsClippingAndParallelCases"),
            Map.entry("RayCastCapsuleDegenerateTest",
                    "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastCapsuleInteriorTest", "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastCapsuleMissTest", "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastCapsuleObliqueTest", "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastCapsuleParallelTest",
                    "capsuleRayCastCoversTransverseCapsClippingAndParallelCases"),
            Map.entry("RayCastCapsuleSideTest", "capsuleRayCastCoversSideCapsOverlapAndDegenerateCases"),
            Map.entry("RayCastFarOriginTest", "farOriginSkewRaysStayAtTheSinglePrecisionErrorFloor"),
            Map.entry("RayCastOverlapConventionTest", "hullRayCastUsesTheSharedInitialOverlapConvention"),
            Map.entry("RayCastShapeTest", "aggregateShapeRayCastMatchesUpstreamFractions"),
            Map.entry("RayCastSphereClipTest", "sphereRayCastCoversHitMissClipAndInitialOverlap"),
            Map.entry("RayCastSphereGrazeTest", "sphereRayCastCoversAllUpstreamDirectionsAndOffsets"),
            Map.entry("RayCastSphereHitTest", "sphereRayCastCoversHitMissClipAndInitialOverlap"),
            Map.entry("RayCastSphereInteriorTest", "sphereRayCastCoversHitMissClipAndInitialOverlap"),
            Map.entry("RayCastSphereMissTest", "sphereRayCastCoversHitMissClipAndInitialOverlap"),
            Map.entry("RecycledSphereApproachTest",
                    "slowlyApproachingRoundShapesDoNotRecycleAnEmptyContactIntoOverlap"),
            Map.entry("ReservedHeaderBytes", "replayIgnoresReservedHeaderBytes"),
            Map.entry("RestingTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("RollbackNames", "rollbackPreservesNamesAcrossKeyframes"),
            Map.entry("SIMDWidthTest", "fallingRagdollsIsDeterministicAcrossUpstreamWorkerCounts"),
            Map.entry("ScrubBackward", "backwardScrubRestoresEverySelectedFrameHash"),
            Map.entry("SeekWithHull", "customHullRecordingSeeksToMiddleAndZero"),
            Map.entry("SegmentDistanceTest", "segmentDistanceMatchesUpstreamDistanceTest"),
            Map.entry("SeparatingAxisOracleTest", "nativeAxesSupportIndicesAndEarlyExitsMatchExactly"),
            Map.entry("SetBulletDriftTest", "bulletFlagSurvivesSubsequentMotionLockSynchronization"),
            Map.entry("ShapeAABBTest", "convexShapeOwnershipMassAabbsAndProxiesMatchUpstream"),
            Map.entry("ShapeCastEncroachClosingTest", "closingSweepHasContactNormal"),
            Map.entry("ShapeCastEncroachGradedTest", "closingSweepRetainsHalfTheSlop"),
            Map.entry("ShapeCastEncroachGrazeTest", "grazingSweepCannotConsumeTheFreeGap"),
            Map.entry("ShapeCastEncroachMaxFractionTest", "maximumFractionClipsTheRetainedGap"),
            Map.entry("ShapeCastEncroachOverlapTest", "initialOverlapStillHits"),
            Map.entry("ShapeCastEncroachRecedeTest", "recedingSweepMisses"),
            Map.entry("ShapeCastEncroachSlideTest", "tangentialSweepMisses"),
            Map.entry("ShapeCastStartTouchingDefaultTest", "defaultStartTouchingBehaviorIsPreserved"),
            Map.entry("ShapeCastTest", "shapeCastMatchesUpstreamDistanceTest"),
            Map.entry("ShapeDistanceTest", "separatedPlanarProxiesMatchUpstreamDistanceCase"),
            Map.entry("ShapeExtents", "nativeExtentsMatchForMassRecomputationAndExplicitCenters"),
            Map.entry("ShapeMassTest", "convexShapeOwnershipMassAabbsAndProxiesMatchUpstream"),
            Map.entry("ShapeNameReplay", "shapeNamesRoundTripThroughDefinitionAndSetNameOpcode"),
            Map.entry("SingleBoxTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("SpeculativeMarginTest", "roundShapesProducePointsThroughoutTheSpeculativeMargin"),
            Map.entry("SpeculativeOffRecycleTest", "disablingSpeculativePointsAlsoDisablesContactRecycling"),
            Map.entry("SphereRoundTrip", "sphereRoundTripValidates"),
            Map.entry("SpinTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("StagedStepCreationPose", "stagedReplayParksAtCreationPoseBeforeTheRecordedStep"),
            Map.entry("SupportedTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("TaggedQuery", "taggedQueriesSurviveFileRoundTrip"),
            Map.entry("TestBitMath", "bitMathMatchesUpstream"),
            Map.entry("TestBitSet", "growthClearAndUnionPreserveCBehavior"),
            Map.entry("TestBlockAlignment", "sizedReleaseAndAlignedRequestsMatchCurrentNativeReference"),
            Map.entry("TestCompoundContactMaterials", "sphereCapsuleAndHullChildrenUseTheirOwnMaterials"),
            Map.entry("TestCompoundHitEvents", "compoundHitUsesTheStruckChildMaterial"),
            Map.entry("TestContactEvents", "bouncingSphereProducesValidBeginAndEndContactEvents"),
            Map.entry("TestExplosion", "explosionImpulseIsInvariantAtFarWorldCoordinates"),
            Map.entry("TestHitEvents", "fastSphereHitReportsSpeedNormalAndMaterial"),
            Map.entry("TestHullDatabase", "identicalHullDataIsSharedAndReferenceCountedPerWorld"),
            Map.entry("TestIsValid", "destroyedBodyAndWorldHandlesBecomeInvalid"),
            Map.entry("TestOverflowColorPile", "nativeReleaseBenchmarksMatchWithOneWorker"),
            Map.entry("TestRayAABBIntersection", "allTwelveAabbRayCasesMatchUpstream"),
            Map.entry("TestSensor", "bulletSensorCrossingProducesOneBeginAndOneEnd"),
            Map.entry("TestSetWorkerCount", "workerCountCanRebuildClampAndReuseTheOwnedScheduler"),
            Map.entry("TestWorldCoverage", "worldConfigurationSurfaceLinksAndMutates"),
            Map.entry("TestWorldRecycle", "worldSlotsRecycleAcrossTheNativeStressLoop"),
            Map.entry("ThresholdTest", "allFourteenNativeMeasurementsMatchWithOneWorker"),
            Map.entry("TimeOfImpactTest", "timeOfImpactMatchesUpstreamDistanceTest"),
            Map.entry("TransformedBoxHullTest",
                    "allNativeHullBlobsRoundTripWithFullWidthHashesAndDerivedData"),
            Map.entry("TransformedHullRoundTrip", "transformedHullRoundTripsPastReplayKeyframeInterval"),
            Map.entry("TreeCastBruteForce", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeCategoryFilter", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeDestroyScrambled", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeLeafRoot", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeMoveRefitRebuild", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeQueryBruteForce", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeQueryClosest", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("TreeSaveLoadRoundtrip", "nativeMutationsQueriesAndSaveLoadMatchUpstream"),
            Map.entry("WorkerParityTest", "allFourteenNativeMeasurementsMatchWithOneWorker"));

    @Test
    void classifyEveryEnabledUpstreamSubtest() throws IOException {
        Path upstreamDirectory = Paths.get("vendor", "box3d", "test");
        String main = Files.readString(upstreamDirectory.resolve("main.c"));
        Set<String> topLevel = matches(TOP_LEVEL, removeIfZeroBlocks(main));
        assertEquals(Set.of(
                "AllocatorTest", "BitTest", "BodyTest", "BodyQueryTest",
                "BroadPhaseTest", "CollisionTest", "CompoundTest", "ContainerTest",
                "DeterminismTest", "DistanceTest", "DynamicTreeTest", "HashTest",
                "HeightFieldTest", "HullTest", "IdTest", "JointTest",
                "LargeWorldTest", "ManifoldTest", "MathTest", "MeshTest",
                "MoverTest", "NameCacheTest", "RecordingTest", "RestitutionTest",
                "SeparatingAxisTest", "ShapeTest", "StepTest", "TableTest", "VehicleTest",
                "WorldTest"), topLevel,
                "pinned top-level C test registry changed");

        Map<String, Set<String>> byFile = new LinkedHashMap<>();
        try (Stream<Path> files = Files.list(upstreamDirectory)) {
            files.filter((java.nio.file.Path path) -> path.getFileName().toString().startsWith("test_"))
                    .filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted()
                    .forEach((java.nio.file.Path path) -> collectSubtests(path, byFile));
        }
        Map<String, Integer> actualCounts = new LinkedHashMap<>();
        Set<String> enabled = new LinkedHashSet<>();
        byFile.forEach((String file, java.util.Set<String> names) -> {
            actualCounts.put(file, names.size());
            for (String name : names) {
                assertTrue(enabled.add(name), "duplicate enabled upstream subtest " + name);
            }
        });
        assertEquals(SUBTEST_COUNTS, actualCounts, "pinned enabled subtest inventory changed");
        assertEquals(390, enabled.size());
        assertTrue(enabled.containsAll(NATIVE_SCENARIOS));
        assertTrue(enabled.containsAll(C_ONLY));

        Set<String> javaMethods = matches(Pattern.compile(
                "\\b(?:void|boolean|int|long|float|double|String)\\s+(\\w+)\\s*\\("),
                readJavaTests().toLowerCase(Locale.ROOT));
        Set<String> aliased = new LinkedHashSet<>();
        for (String name : enabled) {
            if (NATIVE_SCENARIOS.contains(name)) {
                assertTrue(!javaMethods.contains(name.toLowerCase(Locale.ROOT)), name);
                continue;
            }
            if (C_ONLY.contains(name)) {
                continue;
            }
            if (javaMethods.contains(name.toLowerCase(Locale.ROOT))) {
                continue;
            }
            String proof = ALIASES.get(name);
            assertNotNull(proof, "missing Java coverage ledger entry for upstream " + name);
            assertTrue(javaMethods.contains(proof.toLowerCase(Locale.ROOT)),
                    "declared Java proof no longer exists for upstream " + name + ": " + proof);
            aliased.add(name);
        }
        assertEquals(ALIASES.keySet(), aliased, "stale or missing upstream-to-JUnit aliases");
        assertEquals(332, enabled.size() - C_ONLY.size() - NATIVE_SCENARIOS.size(),
                "Java coverage inventory changed");
    }

    private static void collectSubtests(Path path, Map<String, Set<String>> byFile) {
        try {
            Set<String> names = matches(SUBTEST, removeIfZeroBlocks(Files.readString(path)));
            if (!names.isEmpty()) {
                byFile.put(path.getFileName().toString(), names);
            }
        } catch (IOException exception) {
            throw new IllegalStateException("cannot read " + path, exception);
        }
    }

    private static Set<String> matches(Pattern pattern, String source) {
        Set<String> result = new LinkedHashSet<>();
        Matcher matcher = pattern.matcher(source);
        while (matcher.find()) {
            result.add(matcher.group(1));
        }
        return result;
    }

    private static String readJavaTests() throws IOException {
        StringBuilder source = new StringBuilder();
        try (Stream<Path> files = Files.walk(Paths.get("box3d", "src", "test", "java"))) {
            files.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".java"))
                    .filter((java.nio.file.Path path) -> !path.getFileName().toString()
                            .equals("UpstreamUnitInventoryParityTest.java"))
                    .sorted()
                    .forEach((java.nio.file.Path path) -> {
                        try {
                            source.append(Files.readString(path)).append('\n');
                        } catch (IOException exception) {
                            throw new IllegalStateException("cannot read " + path, exception);
                        }
                    });
        }
        return source.toString();
    }

    private static String removeIfZeroBlocks(String source) {
        StringBuilder active = new StringBuilder(source.length());
        int disabledDepth = 0;
        for (String line : source.split("\\R", -1)) {
            String trimmed = line.trim();
            boolean conditionalStart = trimmed.startsWith("#if ")
                    || trimmed.startsWith("#ifdef") || trimmed.startsWith("#ifndef");
            if (disabledDepth > 0) {
                if (conditionalStart) {
                    disabledDepth += 1;
                } else if (trimmed.startsWith("#endif")) {
                    disabledDepth -= 1;
                }
                continue;
            }
            if (trimmed.matches("#if\\s+0(?:\\s.*)?")) {
                disabledDepth = 1;
                continue;
            }
            active.append(line).append('\n');
        }
        assertEquals(0, disabledDepth, "unterminated pinned #if 0 block");
        return active.toString();
    }
}
