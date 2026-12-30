package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * Executable inventory of the remaining public-header gap.
 */
final class PublicApiSurfaceTest {
    private static final Pattern EXPORTED_FUNCTION = Pattern.compile(
            "B3_API\\s+[^;{}]*?\\b(b3[A-Za-z0-9_]+)\\s*\\(", Pattern.DOTALL);
    private static final Pattern INLINE_FUNCTION = Pattern.compile(
            "B3_(?:ID_|FORCE_)?INLINE\\s+[^;{}]*?\\b(b3[A-Za-z0-9_]+)\\s*\\(", Pattern.DOTALL);

    private static final Set<String> EXPECTED_MISSING_EXPORTS = Set.of();

    private static final Set<String> EXPECTED_MISSING_INLINE = Set.of();

    @Test
    void publicFunctionGapMatchesTheDocumentedPortingInventory() throws Exception {
        Set<String> javaApi = new TreeSet<>();
        for (Method method : B3.class.getDeclaredMethods()) {
            if (Modifier.isPublic(method.getModifiers()) && Modifier.isStatic(method.getModifiers())
                    && method.getName().startsWith("b3")) {
                javaApi.add(method.getName());
            }
        }

        Set<String> exports = headerFunctions(EXPORTED_FUNCTION);
        Set<String> inline = headerFunctions(INLINE_FUNCTION);
        Set<String> missingExports = new TreeSet<>(exports);
        Set<String> missingInline = new TreeSet<>(inline);
        missingExports.removeAll(javaApi);
        missingInline.removeAll(javaApi);

        assertEquals(651, exports.size(), "unexpected pinned Box3D exported API count");
        assertEquals(126, inline.size(), "unexpected pinned Box3D inline API count");
        assertEquals(EXPECTED_MISSING_EXPORTS, missingExports, "exported API inventory changed");
        assertEquals(EXPECTED_MISSING_INLINE, missingInline, "inline API inventory changed");
    }

    private static Set<String> headerFunctions(Pattern pattern) throws Exception {
        Set<String> result = new TreeSet<>();
        Path includeDirectory = Path.of("vendor", "box3d", "include", "box3d");
        try (Stream<Path> headers = Files.list(includeDirectory)) {
            for (Path header : (Iterable<Path>) headers
                    .filter((java.nio.file.Path path) -> path.toString().endsWith(".h"))::iterator) {
                Matcher matcher = pattern.matcher(Files.readString(header, StandardCharsets.UTF_8));
                while (matcher.find()) {
                    result.add(matcher.group(1));
                }
            }
        }
        return result;
    }
}
