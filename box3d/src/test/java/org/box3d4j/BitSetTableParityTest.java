package org.box3d4j;

import static org.box3d4j.B3.b3AddKey;
import static org.box3d4j.B3.b3AllocId;
import static org.box3d4j.B3.b3BoundingPowerOf2;
import static org.box3d4j.B3.b3CountSetBits;
import static org.box3d4j.B3.b3CreateBitSet;
import static org.box3d4j.B3.b3CreateIdPool;
import static org.box3d4j.B3.b3CreateSet;
import static org.box3d4j.B3.b3DestroyBitSet;
import static org.box3d4j.B3.b3DestroyIdPool;
import static org.box3d4j.B3.b3DestroySet;
import static org.box3d4j.B3.b3FreeId;
import static org.box3d4j.B3.b3GetBitSetBytes;
import static org.box3d4j.B3.b3GetByteCount;
import static org.box3d4j.B3.b3GetHashSetBytes;
import static org.box3d4j.B3.b3GetIdBytes;
import static org.box3d4j.B3.b3GetIdCapacity;
import static org.box3d4j.B3.b3GetIdCount;
import static org.box3d4j.B3.b3RemoveKey;
import static org.box3d4j.B3.b3RoundUpPowerOf2;
import static org.box3d4j.B3.b3SetBit;
import static org.box3d4j.B3.b3SetBitCountAndClear;
import static org.box3d4j.B3.b3ShapePairKey;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class BitSetTableParityTest {
    private static final int COUNT = 169;
    private static final int SET_SPAN = 317;

    @Test
    void bitSetTableAndIdPoolObservablesMatchUpstreamC() throws Exception {
        List<String> actual = new ArrayList<>();

        b3BitSet bitSet = b3CreateBitSet(COUNT);
        b3SetBitCountAndClear(bitSet, COUNT);
        int i1 = 0;
        int i2 = 1;
        b3SetBit(bitSet, i1);
        while (i2 < COUNT) {
            b3SetBit(bitSet, i2);
            int next = i1 + i2;
            i1 = i2;
            i2 = next;
        }
        actual.add(format("bitset %d %d %d %d", bitSet.blockCapacity, bitSet.blockCount,
                b3GetBitSetBytes(bitSet), b3CountSetBits(bitSet)));
        b3DestroyBitSet(bitSet);

        b3HashSet set = b3CreateSet(16);
        for (int i = 0; i < SET_SPAN; ++i) {
            for (int j = i + 1; j < SET_SPAN; ++j) {
                b3AddKey(set, b3ShapePairKey(i, j, 0));
            }
        }
        int filled = set.count;
        int capacity = set.capacity;
        int bytes = b3GetHashSetBytes(set);
        int removed = 0;
        for (int i = 0; i < SET_SPAN; ++i) {
            if (b3RemoveKey(set, b3ShapePairKey(i, i + 1, 0))) {
                removed += 1;
            }
        }
        actual.add(format("table %d %d %d %d %d %d %d", b3BoundingPowerOf2(3008), b3RoundUpPowerOf2(3008),
                filled, capacity, bytes, removed, set.count));
        b3DestroySet(set);

        b3IdPool pool = b3CreateIdPool();
        for (int i = 0; i < 40; ++i) {
            b3AllocId(pool);
        }
        b3FreeId(pool, 5);
        b3FreeId(pool, 17);
        b3FreeId(pool, 39);
        int reused1 = b3AllocId(pool);
        int reused2 = b3AllocId(pool);
        int reused3 = b3AllocId(pool);
        actual.add(format("idpool %d %d %d %d %d %d", b3GetIdCount(pool), b3GetIdCapacity(pool),
                b3GetIdBytes(pool), reused1, reused2, reused3));
        b3DestroyIdPool(pool);
        actual.add(format("bytes %d", b3GetByteCount()));

        assertEquals(runProbe(), String.join("\n", actual));
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_bitset_table_probe");
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_bitset_table_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(probe.toString());

        Process compile = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
