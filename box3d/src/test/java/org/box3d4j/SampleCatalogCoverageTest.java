package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.LinkedHashSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.box3d4j.samples.SampleCatalog;
import org.junit.jupiter.api.Test;

/**
 * Executable inventory of the sample registry pinned in vendor/box3d.
 */
final class SampleCatalogParityTest {
    private static final Pattern REGISTRATION = Pattern.compile(
            "RegisterSample\\s*\\(\\s*\"([^\"]+)\"\\s*,\\s*\"([^\"]+)\"");

    @Test
    void catalogCoverageIsMeasuredAgainstPinnedUpstreamRegistry() throws IOException {
        Set<String> upstream = new LinkedHashSet<>();
        Set<String> activeUpstream = new LinkedHashSet<>();
        AtomicInteger registrationCount = new AtomicInteger();
        AtomicInteger activeRegistrationCount = new AtomicInteger();
        Path directory = Paths.get("vendor", "box3d", "samples");
        try (Stream<Path> files = Files.list(directory)) {
            files.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".cpp"))
                    .sorted()
                    .forEach((java.nio.file.Path path) -> collect(path, upstream, registrationCount,
                            activeUpstream, activeRegistrationCount));
        }
        assertEquals(217, registrationCount.get(), "pinned upstream RegisterSample inventory changed");
        assertEquals(216, upstream.size(), "pinned upstream unique category/name inventory changed");
        assertEquals(215, activeRegistrationCount.get(),
                "pinned upstream active RegisterSample inventory changed");
        assertEquals(215, activeUpstream.size(),
                "pinned upstream active unique category/name inventory changed");
        assertEquals(2, registrationCount.get() - activeRegistrationCount.get(),
                "pinned upstream #if 0 registration inventory changed");
        Set<String> disabledUpstream = new LinkedHashSet<>(upstream);
        disabledUpstream.removeAll(activeUpstream);
        assertEquals(Set.of("Ragdoll / Pose"), disabledUpstream,
                "the textual-only #if 0 registry boundary changed");

        Set<String> portedRegistrations = new LinkedHashSet<>();
        for (SampleCatalog.Entry entry : SampleCatalog.entries()) {
            if (upstream.contains(entry.qualifiedName())) {
                portedRegistrations.add(entry.qualifiedName());
            }
        }
        Set<String> missing = new LinkedHashSet<>(activeUpstream);
        missing.removeAll(portedRegistrations);
        assertEquals(Set.of(
                "Benchmark / Buoyancy",
                "Character / Dynamic Mover",
                "Continuous / Rough Mesh Drop",
                "Events / Shatter",
                "Ghost / Conveyor Circuit",
                "Ghost / Crest Ladder",
                "Ghost / Diagonal Roll",
                "Ghost / Fine Mesh Load",
                "Ghost / Hub Peak",
                "Ghost / Saddle Vertex",
                "Ghost / Scenarios",
                "Issues / Bollard Twist Spring",
                "Issues / Bullet Thin Plate",
                "Issues / Rolling Deck",
                "Issues / Static Load",
                "Issues / Thin Slab Hull",
                "Issues / Translation Locked Platform",
                "Issues / Turning Platform",
                "Joints / Locked Joints",
                "Joints / Motion Lock Joint",
                "Joints / Spherical Motor Frame",
                "Manifold / Ghost Oracle",
                "Manifold / Hull Ghost Manifold",
                "Manifold / Sphere Ghost Manifold",
                "Mesh / Wedged Sphere",
                "Ragdoll / Buoyancy",
                "Robustness / Bricard Linkage",
                "Robustness / Hinge Joint Motors",
                "Shapes / Buoyancy",
                "Vehicle / Raycast Vehicle",
                "Vehicle / Wagon",
                "World / Far Motion Lock"), missing);
        assertEquals(Set.of(
                "Benchmark / Candy Cups",
                "Benchmark / Chains",
                "Benchmark / Convex Pile",
                "Benchmark / Destruction",
                "Benchmark / Explosion",
                "Benchmark / Falling Boxes",
                "Benchmark / Falling Trees",
                "Benchmark / Height Field",
                "Benchmark / Hull",
                "Benchmark / Joint Grid",
                "Benchmark / Junkyard",
                "Benchmark / Large Pyramid",
                "Benchmark / Large World",
                "Benchmark / Many Pyramids",
                "Benchmark / Mesh Drop",
                "Benchmark / Rain",
                "Benchmark / SAT vs GJK",
                "Benchmark / Sensor",
                "Benchmark / Sleep",
                "Benchmark / Spinner",
                "Benchmark / Village",
                "Benchmark / Washer",
                "Benchmark / Wide Pyramid",
                "Bodies / Body Type",
                "Bodies / Cast",
                "Bodies / Class Ring",
                "Bodies / Disable",
                "Bodies / Fixed Rotation",
                "Bodies / Gyroscopic Precession",
                "Bodies / Gyroscopic Torque",
                "Bodies / Kinematic",
                "Bodies / Offset Kinematic",
                "Bodies / Spinning Book",
                "Bodies / Spinning Capsule",
                "Bodies / Weeble",
                "Character / CapsulePlane",
                "Character / Geometric Mover",
                "Character / MoverOverlap",
                "Character / Rigid Body",
                "Collision / Capsule Cast Ray",
                "Collision / Cast World",
                "Collision / Distance Debug",
                "Collision / Encroach Cast",
                "Collision / Hull 2D",
                "Collision / Initial Overlap",
                "Collision / Long Ray Cast",
                "Collision / Mesh Scale",
                "Collision / Overlap World",
                "Collision / Ray Curtain",
                "Collision / Shape Cast",
                "Collision / Shape Cast Debug",
                "Collision / Shape Distance",
                "Collision / Time of Impact",
                "Compound / Hulls",
                "Compound / Mesh Tile",
                "Compound / Simple",
                "Compound / Spheres",
                "Compound / Tile Floor",
                "Compound / Village",
                "Continuous / Bounce House",
                "Continuous / Bullet vs Stack",
                "Continuous / Hump Mesh",
                "Continuous / Is Fast",
                "Continuous / Mesh Drop",
                "Continuous / Needle Mesh",
                "Continuous / Safety Factor",
                "Continuous / Spinning Stick",
                "Continuous / Stall",
                "Continuous / Thin Wall",
                "Determinism / Falling Ragdolls",
                "Determinism / Mesh Drop",
                "Determinism / Query Spawn",
                "Determinism / Wave Pile",
                "Events / Contact",
                "Events / Hit",
                "Events / Joint",
                "Events / Move",
                "Events / Persistent Contact",
                "Events / Sensor Hits",
                "Events / Sensor Visit",
                "Geometry / Box Hull",
                "Geometry / Capsule Mass",
                "Geometry / Hull",
                "Geometry / Hull Reduction",
                "Geometry / Hull Transform",
                "Issues / Capsule Mesh",
                "Issues / Convex Jitter",
                "Issues / Crash",
                "Issues / GMod Wheel Stack",
                "Issues / Heightfield",
                "Issues / Huge Box",
                "Issues / Hull Crash",
                "Issues / Multiple Prismatic",
                "Issues / Restitution Overshoot",
                "Issues / Slide Twist Off Center Shape",
                "Issues / Thin Wall Push Out",
                "Issues / s&box Ghost Collisions",
                "Issues / s&box mover",
                "Joints / Ball and Chain",
                "Joints / Bridge",
                "Joints / Distance Joint",
                "Joints / Door",
                "Joints / Driving",
                "Joints / Filter",
                "Joints / Fold Out",
                "Joints / Gear Lift",
                "Joints / Motor Joint",
                "Joints / Parallel Spring",
                "Joints / Prismatic",
                "Joints / Revolute",
                "Joints / Spherical",
                "Joints / Top Down Friction",
                "Joints / Weld",
                "Joints / Wheel",
                "Manifold / Capsule vs Capsule",
                "Manifold / Capsule vs Hull",
                "Manifold / Capsule vs Sphere",
                "Manifold / Edge Axis Wedge",
                "Manifold / Hull Culling",
                "Manifold / Hull vs Hull",
                "Manifold / Hull vs Sphere",
                "Manifold / Sphere vs Sphere",
                "Manifold / Triangle vs Capsule",
                "Manifold / Triangle vs Hull",
                "Manifold / Triangle vs Sphere",
                "Mesh / Big Box",
                "Mesh / Box",
                "Mesh / Creation Benchmark",
                "Mesh / Grid",
                "Mesh / Height Field",
                "Mesh / Hollow Box",
                "Mesh / Reflection",
                "Mesh / Viewer",
                "Mesh / Voxel",
                "Ragdoll / Box",
                "Ragdoll / Incline",
                "Ragdoll / Mesh",
                "Ragdoll / Pile",
                "Restitution / Bounce Impulse",
                "Restitution / Box Restitution",
                "Restitution / Restitution Propagation",
                "Restitution / Rotated Box Restitution",
                "Restitution / Single Box Restitution",
                "Restitution / Single Sphere Restitution",
                "Restitution / Sphere Restitution",
                "Restitution / Sphere Stack Restitution",
                "Restitution / Two Box Restitution",
                "Restitution / Varying",
                "Robustness / HighMassRatio1",
                "Robustness / Overflow Color Pile",
                "Robustness / Overlap Recovery",
                "Robustness / Tiny Pyramid",
                "Shapes / Conveyor Belt",
                "Shapes / Conveyor Mesh",
                "Shapes / High Resistance",
                "Shapes / Inclined Plane",
                "Shapes / Isotropic Friction",
                "Shapes / Rolling Resistance",
                "Shapes / Single Buoyancy",
                "Shapes / Slide Twist",
                "Shapes / Static Invoke",
                "Shapes / Wind",
                "Shapes / Wind Drop",
                "Shapes / Wind Flap",
                "Stacking / Arch",
                "Stacking / Box Stack",
                "Stacking / Capsule Stack",
                "Stacking / Card House",
                "Stacking / Cylinder",
                "Stacking / Cylinder Stack",
                "Stacking / Dominoes",
                "Stacking / Double Domino",
                "Stacking / Edge Crossing",
                "Stacking / Jenga Stack",
                "Stacking / Pyramid2D",
                "Stacking / Single Box",
                "Stacking / Sphere Stack",
                "Stacking / Wedge",
                "Tree / Benchmark",
                "World / Far Mesh Drop",
                "World / Far Pyramid",
                "World / Far Ragdolls",
                "World / Far Stack"), portedRegistrations);

    }

    private static void collect(Path path, Set<String> registrations, AtomicInteger registrationCount,
            Set<String> activeRegistrations,
            AtomicInteger activeRegistrationCount) {
        try {
            String source = Files.readString(path);
            collectRegistrations(source, registrations, registrationCount);
            collectRegistrations(removeIfZeroBlocks(source), activeRegistrations,
                    activeRegistrationCount);
        } catch (IOException exception) {
            throw new IllegalStateException("cannot read " + path, exception);
        }
    }

    private static void collectRegistrations(String source, Set<String> registrations,
            AtomicInteger registrationCount) {
        Matcher matcher = REGISTRATION.matcher(source);
        while (matcher.find()) {
            registrationCount.incrementAndGet();
            registrations.add(matcher.group(1) + " / " + matcher.group(2));
        }
    }

    /**
     * Removes pinned C/C++ regions whose controlling directive is literally {@code #if 0}.
     */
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
