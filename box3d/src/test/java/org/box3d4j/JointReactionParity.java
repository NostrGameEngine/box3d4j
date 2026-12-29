package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BiConsumer;

/**
 * Checks the complete revised reaction trace and every unaffected baseline column.
 */
final class JointReactionParity {
    private JointReactionParity() {
    }

    static void check(String joint, String baseline, List<String> actual, int firstReaction,
            int reactionCount, BiConsumer<String, String> compare) throws IOException {
        Path reference = Path.of("tools/parity/box3d_world_" + joint + "_joint_804557e.txt");
        List<String> revised = Files.readAllLines(reference);
        String[] pinned = baseline.split("\\R");
        assertEquals(revised.size(), actual.size());
        assertEquals(revised.size(), pinned.length);
        for (int i = 0; i < actual.size(); ++i) {
            String row = actual.get(i);
            compare.accept(revised.get(i), row);
            if (i == 0) {
                compare.accept(pinned[i], row);
            } else {
                compare.accept(baselineFields(pinned[i], firstReaction, reactionCount),
                        baselineFields(row, firstReaction, reactionCount));
            }
        }
    }

    private static String baselineFields(String row, int first, int count) {
        List<String> fields = new ArrayList<>(Arrays.asList(row.split("\\s+")));
        fields.subList(first, first + count).clear();
        if (fields.get(0).equals("suspension")) {
            // The old wheel warm start applied spin twice. The revised trace covers
            // the affected spin speed, angular velocity Z and quaternion Z.
            fields.remove(20 - count);
            fields.remove(13);
            fields.remove(6);
        }
        return String.join(" ", fields);
    }
}
