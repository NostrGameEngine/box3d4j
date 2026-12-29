package org.box3d4j.samples;

import java.util.List;
import java.util.function.IntFunction;
import java.util.function.Function;

/** Initial Box3D sample registry shared by headless and graphical hosts. */
public final class SampleCatalog {
    private static final List<Entry> ENTRIES = List.of(
        new Entry("Tutorial", "Hello World", steps -> HelloWorld.run(steps).toLine(), HelloWorld::createScene),
        new Entry("Benchmark", "Large Pyramid", steps -> BenchmarkLargePyramid.run(steps).toLine(), BenchmarkLargePyramid::createScene),
        new Entry("Benchmark", "Wide Pyramid", steps -> BenchmarkWidePyramid.run(steps).toLine(), BenchmarkWidePyramid::createScene),
        new Entry("Benchmark", "Many Pyramids", steps -> BenchmarkManyPyramids.run(steps).toLine(), BenchmarkManyPyramids::createScene),
        new Entry("Benchmark", "Joint Grid", steps -> BenchmarkJointGrid.run(steps).toLine(), BenchmarkJointGrid::createScene),
        new Entry("Benchmark", "Falling Boxes", steps -> BenchmarkFallingBoxes.run(steps).toLine(), BenchmarkFallingBoxes::createScene),
        new Entry("Benchmark", "Candy Cups", steps -> BenchmarkCandyCups.run(steps).toLine(), BenchmarkCandyCups::createScene),
        new Entry("Benchmark", "Explosion", steps -> BenchmarkExplosion.run(steps).toLine(), BenchmarkExplosion::createScene),
        new Entry("Benchmark", "Height Field", steps -> BenchmarkHeightField.run(steps).toLine(), BenchmarkHeightField::createScene),
        new Entry("Benchmark", "Hull", steps -> BenchmarkHull.run(steps).toLine(), BenchmarkHull::createScene),
        new Entry("Benchmark", "Rain", steps -> BenchmarkRain.run(steps).toLine(), BenchmarkRain::createScene),
        new Entry("Benchmark", "Falling Trees", steps -> BenchmarkFallingTrees.run(steps).toLine(), BenchmarkFallingTrees::createScene),
        new Entry("Benchmark", "Washer", steps -> BenchmarkWasher.run(steps).toLine(), BenchmarkWasher::createScene),
        new Entry("Benchmark", "Sensor", steps -> BenchmarkSensor.run(steps).toLine(), BenchmarkSensor::createScene),
        new Entry("Benchmark", "Chains", steps -> BenchmarkChains.run(steps).toLine(), BenchmarkChains::createScene),
        new Entry("Benchmark", "Destruction", steps -> BenchmarkDestruction.run(steps).toLine(), BenchmarkDestruction::createScene),
        new Entry("Benchmark", "Junkyard", steps -> BenchmarkJunkyard.run(steps).toLine(), BenchmarkJunkyard::createScene),
        new Entry("Benchmark", "Convex Pile", steps -> BenchmarkConvexPile.run(steps).toLine(), BenchmarkConvexPile::createScene),
        new Entry("Benchmark", "Large World", steps -> BenchmarkLargeWorld.run(steps).toLine(), BenchmarkLargeWorld::createScene),
        new Entry("Tree", "Benchmark", steps -> TreeBenchmark.run(steps).toLine(), TreeBenchmark::createScene),
        new Entry("Stacking", "Card House Thick", steps -> CardHouseThick.run(steps).toLine(), CardHouseThick::createScene),
        new Entry("Stacking", "Card House", steps -> CardHouse.run(steps).toLine(), CardHouse::createScene),
        new Entry("Stacking", "Sphere Stack", steps -> SphereStack.run(steps).toLine(), SphereStack::createScene),
        new Entry("Stacking", "Capsule Stack", steps -> CapsuleStack.run(steps).toLine(), CapsuleStack::createScene),
        new Entry("Stacking", "Single Box", steps -> SingleBox.run(steps).toLine(), SingleBox::createScene),
        new Entry("Stacking", "Cylinder", steps -> Cylinder.run(steps).toLine(), Cylinder::createScene),
        new Entry("Stacking", "Cylinder Stack", steps -> CylinderStack.run(steps).toLine(), CylinderStack::createScene),
        new Entry("Stacking", "Box Stack", steps -> BoxStack.run(steps).toLine(), BoxStack::createScene),
        new Entry("Stacking", "Jenga Stack", steps -> JengaStack.run(steps).toLine(), JengaStack::createScene),
        new Entry("Stacking", "Dominoes", steps -> Dominoes.run(steps).toLine(), Dominoes::createScene),
        new Entry("Stacking", "Wedge", steps -> Wedge.run(steps).toLine(), Wedge::createScene),
        new Entry("Stacking", "Arch", steps -> Arch.run(steps).toLine(), Arch::createScene),
        new Entry("Stacking", "Double Domino", steps -> DoubleDomino.run(steps).toLine(), DoubleDomino::createScene),
        new Entry("Stacking", "Pyramid2D", steps -> Pyramid2D.run(steps).toLine(), Pyramid2D::createScene),
        new Entry("Shapes", "Inclined Plane", steps -> InclinedPlane.run(steps).toLine(), InclinedPlane::createScene),
        new Entry("Shapes", "Rolling Resistance", steps -> RollingResistance.run(steps).toLine(), RollingResistance::createScene),
        new Entry("Shapes", "High Resistance", steps -> HighResistance.run(steps).toLine(), HighResistance::createScene),
        new Entry("Shapes", "Isotropic Friction", steps -> IsotropicFriction.run(steps).toLine(), IsotropicFriction::createScene),
        new Entry("Shapes", "Slide Twist", steps -> SlideTwist.run(steps).toLine(), SlideTwist::createScene),
        new Entry("Shapes", "Restitution", steps -> Restitution.run(steps).toLine(), Restitution::createScene),
        new Entry("Shapes", "Static Invoke", steps -> StaticInvoke.run(steps).toLine(), StaticInvoke::createScene),
        new Entry("Shapes", "Conveyor Belt", steps -> ConveyorBelt.run(steps).toLine(), ConveyorBelt::createScene),
        new Entry("Shapes", "Conveyor Mesh", steps -> ConveyorMesh.run(steps).toLine(), ConveyorMesh::createScene),
        new Entry("Shapes", "Wind", steps -> Wind.run(steps).toLine(), Wind::createScene),
        new Entry("Shapes", "Wind Drop", steps -> WindDrop.run(steps).toLine(), WindDrop::createScene),
        new Entry("Shapes", "Wind Flap", steps -> WindFlap.run(steps).toLine(), WindFlap::createScene),
        new Entry("Bodies", "Body Type", steps -> BodyType.run(steps).toLine(), BodyType::createScene),
        new Entry("Bodies", "Spinning Book", steps -> SpinningBooks.run(steps).toLine(), SpinningBooks::createScene),
        new Entry("Bodies", "Gyroscopic Torque", steps -> GyroscopicTorque.run(steps).toLine(), GyroscopicTorque::createScene),
        new Entry("Bodies", "Gyroscopic Precession", steps -> GyroscopicPrecession.run(steps).toLine(), GyroscopicPrecession::createScene),
        new Entry("Bodies", "Weeble", steps -> Weeble.run(steps).toLine(), Weeble::createScene),
        new Entry("Bodies", "Disable", steps -> DisableBody.run(steps).toLine(), DisableBody::createScene),
        new Entry("Bodies", "Cast", steps -> BodyCast.run(steps).toLine(), BodyCast::createScene),
        new Entry("Bodies", "Kinematic", steps -> Kinematic.run(steps).toLine(), Kinematic::createScene),
        new Entry("Bodies", "Lock Mixing", steps -> LockMixing.run(steps).toLine(), LockMixing::createScene),
        new Entry("Bodies", "Fixed Rotation", steps -> FixedRotation.run(steps).toLine(), FixedRotation::createScene),
        new Entry("Continuous", "Thin Wall", steps -> ThinWall.run(steps).toLine(), ThinWall::createScene),
        new Entry("Continuous", "Bounce House", steps -> BounceHouse.run(steps).toLine(), BounceHouse::createScene),
        new Entry("Continuous", "Spinning Stick", steps -> SpinningStick.run(steps).toLine(), SpinningStick::createScene),
        new Entry("Continuous", "Bullet vs Stack", steps -> BulletVersusStack.run(steps).toLine(), BulletVersusStack::createScene),
        new Entry("Continuous", "Needle Mesh", steps -> NeedleMesh.run(steps).toLine(), NeedleMesh::createScene),
        new Entry("Continuous", "Mesh Drop", steps -> MeshDrop.run(steps).toLine(), MeshDrop::createScene),
        new Entry("Continuous", "Mesh Drop Unit Test", steps -> MeshDropUnitTest.run(steps).toLine(), MeshDropUnitTest::createScene),
        new Entry("Continuous", "Hump Mesh", steps -> HumpMesh.run(steps).toLine(), HumpMesh::createScene),
        new Entry("Continuous", "Is Fast", steps -> IsFast.run(steps).toLine(), IsFast::createScene),
        new Entry("Continuous", "Stall", steps -> Stall.run(steps).toLine(), Stall::createScene),
        new Entry("Robustness", "HighMassRatio1", steps -> HighMassRatio1.run(steps).toLine(), HighMassRatio1::createScene),
        new Entry("Robustness", "Tiny Pyramid", steps -> TinyPyramid.run(steps).toLine(), TinyPyramid::createScene),
        new Entry("Robustness", "Overlap Recovery", steps -> OverlapRecovery.run(steps).toLine(), OverlapRecovery::createScene),
        new Entry("Robustness", "Overflow Color Pile", steps -> OverflowColorPile.run(steps).toLine(), OverflowColorPile::createScene),
        new Entry("Joints", "Distance Joint", steps -> DistanceJointSample.run(steps).toLine(), DistanceJointSample::createScene),
        new Entry("Joints", "Filter", steps -> FilterJointSample.run(steps).toLine(), FilterJointSample::createScene),
        new Entry("Joints", "Motor Joint", steps -> MotorJointSample.run(steps).toLine(), MotorJointSample::createScene),
        new Entry("Joints", "Prismatic", steps -> PrismaticJointSample.run(steps).toLine(), PrismaticJointSample::createScene),
        new Entry("Joints", "Spherical", steps -> SphericalJointSample.run(steps).toLine(), SphericalJointSample::createScene),
        new Entry("Joints", "Parallel Spring", steps -> ParallelJointSample.run(steps).toLine(), ParallelJointSample::createScene),
        new Entry("Joints", "Revolute", steps -> RevoluteJointSample.run(steps).toLine(), RevoluteJointSample::createScene),
        new Entry("Joints", "Weld", steps -> WeldJointSample.run(steps).toLine(), WeldJointSample::createScene),
        new Entry("Joints", "Wheel", steps -> WheelJointSample.run(steps).toLine(), WheelJointSample::createScene),
        new Entry("Joints", "Ball and Chain", steps -> BallAndChain.run(steps).toLine(), BallAndChain::createScene),
        new Entry("Joints", "Top Down Friction", steps -> TopDownFriction.run(steps).toLine(), TopDownFriction::createScene),
        new Entry("Joints", "Door", steps -> Door.run(steps).toLine(), Door::createScene),
        new Entry("Joints", "Bridge", steps -> Bridge.run(steps).toLine(), Bridge::createScene),
        new Entry("Joints", "Motion Locks", steps -> MotionLocksSample.run(steps).toLine(), MotionLocksSample::createScene),
        new Entry("Joints", "Driving", steps -> Driving.run(steps).toLine(), Driving::createScene),
        new Entry("Joints", "Gear Lift", steps -> GearLift.run(steps).toLine(), GearLift::createScene),
        new Entry("Events", "Sensor Visit", steps -> SensorVisit.run(steps).toLine(), SensorVisit::createScene),
        new Entry("Events", "Hit", steps -> HitEvent.run(steps).toLine(), HitEvent::createScene),
        new Entry("Events", "Move", steps -> MoveEvent.run(steps).toLine(), MoveEvent::createScene),
        new Entry("Events", "Joint", steps -> JointEvent.run(steps).toLine(), JointEvent::createScene),
        new Entry("Events", "Persistent Contact", steps -> PersistentContact.run(steps).toLine(), PersistentContact::createScene),
        new Entry("Events", "Sensor Hits", steps -> SensorHits.run(steps).toLine(), SensorHits::createScene),
        new Entry("Collision", "Ray Curtain", steps -> RayCurtain.run(steps).toLine(), RayCurtain::createScene),
        new Entry("Collision", "Cast World", steps -> CastWorld.run(steps).toLine(), CastWorld::createScene),
        new Entry("Collision", "Mesh Scale", steps -> MeshScale.run(steps).toLine(), MeshScale::createScene),
        new Entry("Collision", "Shape Cast", steps -> ShapeCast.run(steps).toLine(), ShapeCast::createScene),
        new Entry("Collision", "Overlap World", steps -> OverlapWorld.run(steps).toLine(), OverlapWorld::createScene),
        new Entry("Collision", "Long Ray Cast", steps -> LongRayCast.run(steps).toLine(), LongRayCast::createScene),
        new Entry("Collision", "Initial Overlap", steps -> InitialOverlap.run(steps).toLine(), InitialOverlap::createScene),
        new Entry("Collision", "Shape Cast Debug", steps -> ShapeCastDebug.run(steps).toLine(), ShapeCastDebug::createScene),
        new Entry("Collision", "Distance Debug", steps -> DistanceDebug.run(steps).toLine(), DistanceDebug::createScene),
        new Entry("Collision", "Shape Distance", steps -> ShapeDistance.run(steps).toLine(), ShapeDistance::createScene),
        new Entry("Collision", "Time of Impact", steps -> TimeOfImpact.run(steps).toLine(), TimeOfImpact::createScene),
        new Entry("Collision", "Capsule Cast Ray", steps -> CapsuleCastRay.run(steps).toLine(), CapsuleCastRay::createScene),
        new Entry("Collision", "Ray Cast", steps -> RayCast.run(steps).toLine(), null),
        new Entry("Compound", "Simple", steps -> SimpleCompound.run(steps).toLine(), SimpleCompound::createScene),
        new Entry("Compound", "Spheres", steps -> CompoundSpheres.run(steps).toLine(), CompoundSpheres::createScene),
        new Entry("Compound", "Hulls", steps -> CompoundHulls.run(steps).toLine(), CompoundHulls::createScene),
        new Entry("Compound", "Tile Floor", steps -> TileFloor.run(steps).toLine(), TileFloor::createScene),
        new Entry("Compound", "Mesh Tile", steps -> MeshTile.run(steps).toLine(), MeshTile::createScene),
        new Entry("Compound", "Village", steps -> Village.run(steps).toLine(), Village::createScene),
        new Entry("Mesh", "Grid", steps -> GridMesh.run(steps).toLine(), GridMesh::createScene),
        new Entry("Mesh", "Height Field", steps -> HeightField.run(steps).toLine(), HeightField::createScene),
        new Entry("Mesh", "Big Box", steps -> BigBoxMesh.run(steps).toLine(), BigBoxMesh::createScene),
        new Entry("Mesh", "Box", steps -> BoxMesh.run(steps).toLine(), BoxMesh::createScene),
        new Entry("Mesh", "Reflection", steps -> MeshReflection.run(steps).toLine(), MeshReflection::createScene),
        new Entry("Mesh", "Viewer", steps -> MeshViewer.run(steps).toLine(), MeshViewer::createScene),
        new Entry("Mesh", "Creation Benchmark", steps -> MeshCreationBenchmark.run(steps).toLine(), MeshCreationBenchmark::createScene),
        new Entry("Mesh", "Voxel", steps -> VoxelMesh.run(steps).toLine(), VoxelMesh::createScene),
        new Entry("Mesh", "Hollow Box", steps -> HollowBox.run(steps).toLine(), HollowBox::createScene),
        new Entry("Geometry", "Box Hull", steps -> BoxHullSample.run(steps).toLine(), BoxHullSample::createScene),
        new Entry("Geometry", "Hull", steps -> HullSample.run(steps).toLine(), HullSample::createScene),
        new Entry("Geometry", "Hull Reduction", steps -> HullReduction.run(steps).toLine(), HullReduction::createScene),
        new Entry("Geometry", "Hull Transform", steps -> HullTransformSample.run(steps).toLine(), HullTransformSample::createScene),
        new Entry("Geometry", "Capsule Mass", steps -> CapsuleMass.run(steps).toLine(), CapsuleMass::createScene),
        new Entry("Manifold", "Sphere vs Sphere", steps -> SphereAndSphere.run(steps).toLine(), SphereAndSphere::createScene),
        new Entry("Manifold", "Capsule vs Sphere", steps -> CapsuleAndSphere.run(steps).toLine(), CapsuleAndSphere::createScene),
        new Entry("Manifold", "Hull vs Sphere", steps -> HullAndSphere.run(steps).toLine(), HullAndSphere::createScene),
        new Entry("Manifold", "Triangle vs Sphere", steps -> TriangleAndSphere.run(steps).toLine(), TriangleAndSphere::createScene),
        new Entry("Manifold", "Capsule vs Capsule", steps -> CapsuleAndCapsule.run(steps).toLine(), CapsuleAndCapsule::createScene),
        new Entry("Manifold", "Capsule vs Hull", steps -> CapsuleAndHull.run(steps).toLine(), CapsuleAndHull::createScene),
        new Entry("Manifold", "Triangle vs Capsule", steps -> TriangleAndCapsule.run(steps).toLine(), TriangleAndCapsule::createScene),
        new Entry("Manifold", "Hull vs Hull", steps -> HullAndHull.run(steps).toLine(), HullAndHull::createScene),
        new Entry("Manifold", "Triangle vs Hull", steps -> TriangleAndHull.run(steps).toLine(), TriangleAndHull::createScene),
        new Entry("Ragdoll", "Box", steps -> RagdollBox.run(steps).toLine(), RagdollBox::createScene),
        new Entry("Ragdoll", "Mesh", steps -> RagdollMesh.run(steps).toLine(), RagdollMesh::createScene),
        new Entry("Ragdoll", "Pile", steps -> RagdollPile.run(steps).toLine(), RagdollPile::createScene),
        new Entry("Ragdoll", "Incline", steps -> RagdollIncline.run(steps).toLine(), RagdollIncline::createScene),
        new Entry("World", "Far Stack", steps -> FarStack.run(steps).toLine(), FarStack::createScene),
        new Entry("World", "Far Pyramid", steps -> FarPyramid.run(steps).toLine(), FarPyramid::createScene),
        new Entry("World", "Far Ragdolls", steps -> FarRagdolls.run(steps).toLine(), FarRagdolls::createScene),
        new Entry("World", "Far Mesh Drop", steps -> FarMeshDrop.run(steps).toLine(), FarMeshDrop::createScene),
        new Entry("Determinism", "Falling Ragdolls", steps -> FallingRagdolls.run(steps).toLine(), FallingRagdolls::createScene),
        new Entry("Issues", "Dump Loader", steps -> IssueDumpLoader.run(steps).toLine(), IssueDumpLoader::createScene),
        new Entry("Issues", "Crash", steps -> IssueCrash.run(steps).toLine(), IssueCrash::createScene),
        new Entry("Issues", "Multiple Prismatic", steps -> IssueMultiplePrismatic.run(steps).toLine(), IssueMultiplePrismatic::createScene),
        new Entry("Issues", "Hull Crash", steps -> IssueHullCrash.run(steps).toLine(), IssueHullCrash::createScene),
        new Entry("Issues", "Convex Jitter", steps -> IssueConvexJitter.run(steps).toLine(), IssueConvexJitter::createScene),
        new Entry("Issues", "s&box mover", steps -> IssueSBoxMover.run(steps).toLine(), IssueSBoxMover::createScene),
        new Entry("Issues", "Capsule Mesh", steps -> IssueCapsuleMesh.run(steps).toLine(), IssueCapsuleMesh::createScene),
        new Entry("Issues", "s&box Ghost Collisions", steps -> IssueSBoxGhostCollisions.run(steps).toLine(), IssueSBoxGhostCollisions::createScene),
        new Entry("Character", "CapsulePlane", steps -> CapsulePlane.run(steps).toLine(), CapsulePlane::createScene),
        new Entry("Character", "MoverOverlap", steps -> MoverOverlap.run(steps).toLine(), MoverOverlap::createScene),
        new Entry("Character", "Mover", steps -> BasicMover.run(steps).toLine(), BasicMover::createScene),
        new Entry("Character", "Rigid Body", steps -> RigidBodyCharacter.run(steps).toLine(), RigidBodyCharacter::createScene),
        new Entry("Bodies", "Spinning Capsule", steps -> SpinningCapsule.run(steps).toLine(), SpinningCapsule::createScene),
        new Entry("Bodies", "Class Ring", steps -> ClassRing.run(steps).toLine(), ClassRing::createScene),
        new Entry("Bodies", "Offset Kinematic", steps -> OffsetKinematic.run(steps).toLine(), OffsetKinematic::createScene),
        new Entry("Issues", "Huge Box", steps -> IssueHugeBox.run(steps).toLine(), IssueHugeBox::createScene),
        new Entry("Issues", "Slide Twist Off Center Shape", steps -> IssueSlideTwistOffCenterShape.run(steps).toLine(), IssueSlideTwistOffCenterShape::createScene),
        new Entry("Joints", "Fold Out", steps -> FoldOut.run(steps).toLine(), FoldOut::createScene),
        new Entry("Stacking", "Edge Crossing", steps -> EdgeCrossing.run(steps).toLine(), EdgeCrossing::createScene),
        new Entry("Character", "Geometric Mover", steps -> BasicMover.run(steps).toLine(), BasicMover::createScene),
        new Entry("Determinism", "Wave Pile", steps -> DeterminismScenes.run(DeterminismScenes.Scenario.WAVE_PILE, steps).toLine(), hooks -> DeterminismScenes.createScene(DeterminismScenes.Scenario.WAVE_PILE, hooks)),
        new Entry("Determinism", "Query Spawn", steps -> DeterminismScenes.run(DeterminismScenes.Scenario.QUERY_SPAWN, steps).toLine(), hooks -> DeterminismScenes.createScene(DeterminismScenes.Scenario.QUERY_SPAWN, hooks)),
        new Entry("Determinism", "Mesh Drop", steps -> DeterminismScenes.run(DeterminismScenes.Scenario.MESH_DROP, steps).toLine(), hooks -> DeterminismScenes.createScene(DeterminismScenes.Scenario.MESH_DROP, hooks)),
        new Entry("Restitution", "Varying", steps -> RestitutionScenes.run(RestitutionScenes.Kind.VARYING, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.VARYING, hooks)),
        new Entry("Restitution", "Single Box Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.SINGLE_BOX, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.SINGLE_BOX, hooks)),
        new Entry("Restitution", "Single Sphere Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.SINGLE_SPHERE, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.SINGLE_SPHERE, hooks)),
        new Entry("Restitution", "Sphere Stack Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.SPHERE_STACK, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.SPHERE_STACK, hooks)),
        new Entry("Restitution", "Restitution Propagation", steps -> RestitutionScenes.run(RestitutionScenes.Kind.PROPAGATION, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.PROPAGATION, hooks)),
        new Entry("Restitution", "Box Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.BOX, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.BOX, hooks)),
        new Entry("Restitution", "Rotated Box Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.ROTATED_BOX, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.ROTATED_BOX, hooks)),
        new Entry("Restitution", "Two Box Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.TWO_BOX, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.TWO_BOX, hooks)),
        new Entry("Restitution", "Sphere Restitution", steps -> RestitutionScenes.run(RestitutionScenes.Kind.SPHERE, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.SPHERE, hooks)),
        new Entry("Restitution", "Bounce Impulse", steps -> RestitutionScenes.run(RestitutionScenes.Kind.BOUNCE_IMPULSE, steps).toLine(), hooks -> RestitutionScenes.createScene(RestitutionScenes.Kind.BOUNCE_IMPULSE, hooks)),
        new Entry("Issues", "Restitution Overshoot", steps -> IssueRestitutionOvershoot.run(steps).toLine(), IssueRestitutionOvershoot::createScene),
        new Entry("Issues", "Heightfield", steps -> IssueHeightfield.run(steps).toLine(), IssueHeightfield::createScene),
        new Entry("Issues", "Thin Wall Push Out", steps -> IssueThinWallPushOut.run(steps).toLine(), IssueThinWallPushOut::createScene),
        new Entry("Issues", "GMod Wheel Stack", steps -> IssueWheelStack.run(steps).toLine(), IssueWheelStack::createScene),
        new Entry("Benchmark", "Mesh Drop", steps -> BenchmarkMeshDrop.run(steps).toLine(), BenchmarkMeshDrop::createScene),
        new Entry("Benchmark", "Spinner", steps -> BenchmarkSpinner.run(steps).toLine(), BenchmarkSpinner::createScene),
        new Entry("Benchmark", "Sleep", steps -> BenchmarkSleep.run(steps).toLine(), BenchmarkSleep::createScene),
        new Entry("Benchmark", "Village", steps -> BenchmarkVillage.run(steps).toLine(), BenchmarkVillage::createScene),
        new Entry("Manifold", "Edge Axis Wedge", steps -> EdgeAxisWedge.run(steps).toLine(), EdgeAxisWedge::createScene),
        new Entry("Manifold", "Hull Culling", steps -> HullCulling.run(steps).toLine(), HullCulling::createScene),
        new Entry("Benchmark", "SAT vs GJK", steps -> BenchmarkSatVsGjk.run(steps).toLine(), BenchmarkSatVsGjk::createScene),
        new Entry("Events", "Contact", steps -> ContactEvent.run(steps).toLine(), ContactEvent::createScene),
        new Entry("Collision", "Encroach Cast", steps -> EncroachCast.run(steps).toLine(), EncroachCast::createScene),
        new Entry("Collision", "Hull 2D", steps -> Hull2D.run(steps).toLine(), Hull2D::createScene),
        new Entry("Continuous", "Safety Factor", steps -> SafetyFactor.run(steps).toLine(), SafetyFactor::createScene)
    );

    private SampleCatalog() {
    }

    public static List<Entry> entries() {
        return ENTRIES;
    }

    public static final class Entry {
        public final String category;
        public final String name;
        private final IntFunction<String> headless;
        private final Function<WorldDebugHooks, SampleScene> sceneFactory;

        Entry(String category, String name, IntFunction<String> headless,
              Function<WorldDebugHooks, SampleScene> sceneFactory) {
            this.category = category;
            this.name = name;
            this.headless = headless;
            this.sceneFactory = sceneFactory;
        }

        public String qualifiedName() {
            return category + " / " + name;
        }

        public String run(int steps) {
            return headless.apply(steps);
        }

        public boolean hasLiveScene() {
            return sceneFactory != null;
        }

        public SampleScene createScene() {
            if (sceneFactory == null) throw new UnsupportedOperationException("sample has no live scene");
            return sceneFactory.apply(null);
        }

        public SampleScene createScene(WorldDebugHooks debugHooks) {
            if (sceneFactory == null) throw new UnsupportedOperationException("sample has no live scene");
            return sceneFactory.apply(debugHooks);
        }
    }
}
