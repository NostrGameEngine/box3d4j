package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3SetLogFcn;
import static org.ngengine.box3d4j.B3.b3World_Dump;
import static org.ngengine.box3d4j.B3.b3World_DumpAwake;
import static org.ngengine.box3d4j.B3.b3World_DumpMemoryStats;
import static org.ngengine.box3d4j.B3.b3World_DumpShapeBounds;
import static org.ngengine.box3d4j.B3.b3World_GetMaxCapacity;
import static org.ngengine.box3d4j.B3.b3World_GetProfile;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

final class WorldDiagnosticsTest {
    @Test
    void profileCapacityAndDumpHelpersExposeWorldState() throws Exception {
        Path bounds = Path.of("box3d_bounds.txt");
        Path dump = Path.of("box3d_dump.inl");
        Files.deleteIfExists(bounds);
        Files.deleteIfExists(dump);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateSphereShape(ground, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.name = "diagnostic-body";
            bodyDef.position = new b3Pos(0.0f, 3.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));

            b3World_Step(world, 1.0f / 60.0f, 2);
            b3Profile profile = b3World_GetProfile(world);
            assertTrue(profile.step >= 0.0f);
            assertTrue(profile.pairs >= 0.0f);
            profile.step = -1.0f;
            assertTrue(b3World_GetProfile(world).step >= 0.0f, "profile must be returned by value");

            b3Capacity capacity = b3World_GetMaxCapacity(world);
            assertEquals(1, capacity.staticBodyCount);
            assertEquals(1, capacity.dynamicBodyCount);
            assertEquals(1, capacity.staticShapeCount);
            assertEquals(1, capacity.dynamicShapeCount);
            capacity.staticBodyCount = -1;
            assertEquals(1, b3World_GetMaxCapacity(world).staticBodyCount,
                    "capacity must be returned by value");

            List<String> messages = new ArrayList<>();
            b3SetLogFcn(messages::add);
            b3World_DumpMemoryStats(world);
            assertTrue(messages.contains("id pools"));
            assertTrue(messages.stream().anyMatch((String message) -> message.startsWith("total objects: ")));

            b3World_DumpShapeBounds(world, b3_staticBody);
            assertEquals(6, Files.readString(bounds).trim().split("\\s+").length);
            b3World_DumpAwake(world);
            String text = Files.readString(dump);
            assertTrue(text.contains("diagnostic-body"));
            assertTrue(text.contains("b3CreateSphereShape"));
            b3World_Dump(world);
            assertTrue(Files.size(dump) > 0);
        } finally {
            b3SetLogFcn((String message) -> System.out.println("Box3D: " + message));
            b3DestroyWorld(world);
            Files.deleteIfExists(bounds);
            Files.deleteIfExists(dump);
        }
    }
}
