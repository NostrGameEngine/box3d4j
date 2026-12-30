package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

final class PairedTreeFormatTest {
    @Test
    void nativeInsertionRotationsAndDenseRebuildMatchFor48Trees() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("paired-tree.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(48, fixture.getInt());
        for (int sample = 0; sample < 48; sample++) {
            int count = fixture.getInt();
            b3AABB[] boxes = new b3AABB[count];
            for (int i = 0; i < count; i++) {
                boxes[i] = new b3AABB(vec(fixture), vec(fixture));
            }
            byte[] expected = new byte[fixture.getInt() * 32];
            fixture.get(expected);
            b3TreeNode[] nodes = B3PairedTree.build(boxes);
            assertArrayEquals(expected, B3PairedTree.write(nodes), "sample=" + sample);
            assertEquals(2 * count, nodes.length);
            assertEquals(B3PairedTree.EMPTY, nodes[1].flagIndex);
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void constructionRejectsEmptyAndInvalidBounds() {
        assertThrows(IllegalArgumentException.class, () -> B3PairedTree.build(new b3AABB[0]));
        b3AABB invalid = new b3AABB(new b3Vec3(1, 0, 0), new b3Vec3(-1, 1, 1));
        assertThrows(IllegalArgumentException.class, () -> B3PairedTree.build(new b3AABB[] { invalid }));
    }

    private static b3Vec3 vec(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }
}
