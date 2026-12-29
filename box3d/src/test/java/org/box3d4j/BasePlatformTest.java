package org.box3d4j;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.*;

final class BasePlatformTest {
    @Test void timerYieldAndSleepUseMonotonicJavaTime() {
        long start = b3GetTicks();
        b3Yield();
        b3Sleep(2);
        assertTrue(b3GetMilliseconds(start) >= 0.0f);

        long[] reset = {start};
        assertTrue(b3GetMillisecondsAndReset(reset) >= 0.0f);
        assertTrue(reset[0] >= start);
        assertTrue(b3GetMilliseconds(reset[0]) >= 0.0f);
    }

    @Test void binaryFileHelpersRoundTripPrefixesAndSizes(@TempDir Path directory) throws Exception {
        byte[] source = {3, 1, 4, 1, 5};
        Path file = directory.resolve("blob.bin");
        b3WriteBinaryFile(source, 4, file.toString());
        assertArrayEquals(new byte[]{3, 1, 4, 1}, Files.readAllBytes(file));

        int[] size = {-1};
        byte[] result = b3ReadBinaryFile(directory.toString() + "/", "blob.bin", size);
        assertArrayEquals(new byte[]{3, 1, 4, 1}, result);
        assertEquals(4, size[0]);

        assertNull(b3ReadBinaryFile(directory.toString() + "/", "missing.bin", size));
        assertEquals(0, size[0]);
        Path empty = directory.resolve("empty.bin");
        Files.createFile(empty);
        assertNull(b3ReadBinaryFile("", empty.toString(), size));
        assertEquals(0, size[0]);
    }

    @Test void logCallbackReceivesInternalWarnings() {
        List<String> messages = new ArrayList<>();
        b3SetLogFcn(messages::add);
        try {
            B3.b3Log("warning text");
            assertEquals(List.of("warning text"), messages);
        } finally {
            b3SetLogFcn(message -> System.out.println("Box3D: " + message));
        }
    }
}
