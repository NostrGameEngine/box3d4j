package org.box3d4j;

import static org.box3d4j.B3.b3Alloc;
import static org.box3d4j.B3.b3Free;
import static org.box3d4j.B3.b3GetByteCount;
import static org.box3d4j.B3.b3SetAllocator;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.IntFunction;
import org.junit.jupiter.api.Test;

/**
 * Native allocator contract and JVM convenience-overload parity, matching Box2D4J policy.
 */
final class AllocatorParityTest {
    @Test
    void allocatorHookMatchesUpstreamC() throws Exception {
        String[] lines = runProbe().split("\\R");
        AtomicInteger allocationCount = new AtomicInteger();
        AtomicInteger freeCount = new AtomicInteger();
        AtomicInteger lastSize = new AtomicInteger();
        AtomicInteger lastAlignment = new AtomicInteger();
        long baseByteCount = b3GetByteCount();

        try {
            b3SetAllocator((b3AllocFcn) (int size, int alignment) -> {
                allocationCount.incrementAndGet();
                lastSize.set(size);
                lastAlignment.set(alignment);
                return ByteBuffer.allocate(size);
            }, (java.nio.ByteBuffer memory) -> freeCount.incrementAndGet());

            assertZeroLine(lines[0], allocationCount.get(), b3GetByteCount() - baseByteCount);

            ByteBuffer buffer = b3Alloc(65);
            assertNotNull(buffer);
            assertAllocLine(lines[1], buffer.capacity(), lastSize.get(), lastAlignment.get(),
                    allocationCount.get(), b3GetByteCount() - baseByteCount);
            b3Free(buffer, 65);
            assertFreeLine(lines[2], freeCount.get(), b3GetByteCount() - baseByteCount);

            buffer = b3Alloc(32);
            assertNotNull(buffer);
            assertAllocLine(lines[3], buffer.capacity(), lastSize.get(), lastAlignment.get(),
                    allocationCount.get(), b3GetByteCount() - baseByteCount);
            b3Free(buffer, 32);
            assertFreeLine(lines[4], freeCount.get(), b3GetByteCount() - baseByteCount);

            AtomicInteger intFunctionSize = new AtomicInteger();
            IntFunction<ByteBuffer> intFunctionAllocator = (int size) -> {
                intFunctionSize.set(size);
                return ByteBuffer.allocate(size);
            };
            b3SetAllocator(intFunctionAllocator);
            buffer = b3Alloc(33);
            assertEquals(64, intFunctionSize.get());
            assertEquals(64, buffer.capacity());
            b3Free(buffer, 33);
            assertEquals(baseByteCount, b3GetByteCount());
            assertEquals(2, freeCount.get(),
                    "JVM convenience allocator must detach the previous free callback");

            AtomicInteger convenienceSize = new AtomicInteger();
            b3SetAllocator((B3Allocator) (int size, int alignment) -> {
                convenienceSize.set(size);
                return ByteBuffer.allocate(size);
            });
            buffer = b3Alloc(17);
            assertEquals(32, convenienceSize.get());
            b3Free(buffer, 17);
            assertEquals(2, freeCount.get(),
                    "B3Allocator convenience overload must also detach the previous free callback");

            b3SetAllocator((b3AllocFcn) null, null);
            buffer = b3Alloc(1);
            assertTrue(buffer.isDirect());
            b3Free(buffer, 1);
            assertEquals(baseByteCount, b3GetByteCount());
        } finally {
            b3SetAllocator((b3AllocFcn) null, null);
            assertEquals(baseByteCount, b3GetByteCount());
        }
    }

    private static void assertZeroLine(String line, int allocationCount, long byteCount) {
        String[] parts = line.split("\\s+");
        assertEquals("zero", parts[0]);
        assertEquals(1, Integer.parseInt(parts[1]));
        assertNull(b3Alloc(0));
        assertEquals(Integer.parseInt(parts[2]), allocationCount);
        assertEquals(Integer.parseInt(parts[3]), byteCount);
    }

    private static void assertAllocLine(String line, int capacity, int size, int alignment,
            int allocationCount, long byteCount) {
        String[] parts = line.split("\\s+");
        assertEquals(1, Integer.parseInt(parts[1]));
        assertEquals(Integer.parseInt(parts[2]), capacity);
        assertEquals(Integer.parseInt(parts[2]), size);
        assertEquals(Integer.parseInt(parts[3]), alignment);
        assertEquals(Integer.parseInt(parts[4]), allocationCount);
        assertEquals(Integer.parseInt(parts[5]), byteCount);
    }

    private static void assertFreeLine(String line, int freeCount, long byteCount) {
        String[] parts = line.split("\\s+");
        assertEquals(freeCount, Integer.parseInt(parts[1]));
        assertEquals(Integer.parseInt(parts[2]), byteCount);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDirectory = root.resolve("build/parity");
        Files.createDirectories(outputDirectory);
        Path executable = outputDirectory.resolve("box3d_allocator_probe");

        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_allocator_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());

        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String output = new String(compile.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), output);
        Process run = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
