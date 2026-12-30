package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_VERSION;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

final class HeightFieldFormatTest {
    @Test
    void currentNativeBlobsMatchGridsWavesHolesMaterialsAndWinding() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("height-field-format.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int cases = fixture.getInt();
        assertEquals(20, cases);
        for (int sample = 0; sample < cases; sample++) {
            int kind = fixture.getInt();
            int count = fixture.getInt();
            float[] parameters = new float[count];
            for (int i = 0; i < count; i++) {
                parameters[i] = fixture.getFloat();
            }
            byte[] nativeBlob = new byte[fixture.getInt()];
            fixture.get(nativeBlob);
            b3HeightFieldData field = create(kind, parameters);
            assertNotNull(field);
            byte[] originalBlob = B3HeightFieldPort.serialize(field, false);
            try {
                byte[] cleared = nativeBlob.clone();
                Arrays.fill(cleared, 8, 16, (byte) 0);
                assertArrayEquals(cleared, B3HeightFieldFormat.write(field, true),
                        "native layout sample=" + sample);
                assertArrayEquals(nativeBlob, B3HeightFieldFormat.write(field, false),
                        "native hash sample=" + sample);
                assertArrayEquals(originalBlob, B3HeightFieldPort.serialize(field, false));
                ByteBuffer nativeData = ByteBuffer.wrap(nativeBlob).order(ByteOrder.LITTLE_ENDIAN);
                assertEquals(B3_HEIGHT_FIELD_VERSION, field.version);
                assertEquals(nativeData.getLong(8), field.hash);
                assertEquals(nativeBlob.length, field.byteCount);
                assertEquals(nativeData.getInt(76), field.heightsOffset);
                assertEquals(nativeData.getInt(80), field.materialOffset);
                assertEquals(nativeData.getInt(84), field.flagsOffset);
                assertArrayEquals(nativeBlob, B3HeightFieldPort.serialize(field, false),
                        "default serializer sample=" + sample);
            } finally {
                b3DestroyHeightField(field);
            }
        }
        assertFalse(fixture.hasRemaining());
    }

    private static b3HeightFieldData create(int kind, float[] values) {
        int rows = (int) values[0];
        int columns = (int) values[1];
        b3Vec3 scale = new b3Vec3(values[2], values[3], values[4]);
        if (kind == 0) {
            return b3CreateGrid(rows, columns, scale, values[5] != 0);
        }
        if (kind == 1) {
            return b3CreateWave(rows, columns, scale, values[6], values[7], values[5] != 0);
        }
        assertEquals(2, kind);
        b3HeightFieldDef definition = new b3HeightFieldDef();
        definition.countX = columns;
        definition.countZ = rows;
        definition.scale = scale;
        definition.clockwiseWinding = values[5] != 0;
        definition.globalMinimumHeight = values[6];
        definition.globalMaximumHeight = values[7];
        definition.heights = Arrays.copyOfRange(values, 8, 8 + rows * columns);
        definition.materialIndices = new byte[(rows - 1) * (columns - 1)];
        for (int i = 0; i < definition.materialIndices.length; i++) {
            definition.materialIndices[i] = (byte) values[8 + rows * columns + i];
        }
        return b3CreateHeightField(definition);
    }
}
