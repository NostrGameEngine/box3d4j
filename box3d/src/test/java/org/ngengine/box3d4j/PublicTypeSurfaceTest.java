package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.lang.reflect.Field;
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
 * Executable audit of public C typedef names and their deliberate Java enum representation.
 */
final class PublicTypeSurfaceTest {
    private static final Pattern STRUCT_OR_ENUM = Pattern.compile("typedef\\s+(?:struct|enum)\\s+(b3\\w+)");
    private static final Pattern CALLBACK = Pattern.compile(
            "typedef\\s+[^;{}]*?\\b(b3\\w+)\\s*\\([^;]*?\\)\\s*;", Pattern.DOTALL);
    private static final Pattern ENUM = Pattern.compile(
            "typedef\\s+enum\\s+(b3\\w+)\\s*\\{(.*?)\\}\\s*\\1\\s*;", Pattern.DOTALL);
    private static final Pattern ENUMERATOR = Pattern.compile("\\b(b3[A-Za-z0-9_]+)\\s*(?:=|,)");

    private static final Set<String> INT_ENUM_TYPES = Set.of(
            "b3BodyType", "b3DebugMaterial", "b3HexColor", "b3JointType", "b3MeshEdgeFlags",
            "b3SeparatingFeature", "b3TriangleFeature",
            "b3TaskType", "b3MeshVertexFlags", "b3MeshContactFlags", "b3Hull2DFlags",
            "b3RecQueryType", "b3ShapeType", "b3TOIState");

    @Test
    void everyPublicTypedefHasAJavaTypeOrAnAuditedIntEnum() throws Exception {
        String headers = publicHeaders();
        String declarations = headers.replaceAll("(?s)/\\*.*?\\*/|//[^\\n]*", "");
        Set<String> typedefs = matches(STRUCT_OR_ENUM, declarations);
        typedefs.addAll(matches(CALLBACK, declarations));
        Set<String> missingJavaTypes = new TreeSet<>();
        for (String name : typedefs) {
            try {
                Class.forName("org.ngengine.box3d4j." + name);
            } catch (ClassNotFoundException missing) {
                missingJavaTypes.add(name);
            }
        }

        assertEquals(157, typedefs.size(), "unexpected public typedef inventory");
        assertEquals(INT_ENUM_TYPES, missingJavaTypes,
                "only C enum type wrappers may be represented directly as Java int constants");

        Set<String> constants = new TreeSet<>();
        for (Field field : B3.class.getFields()) {
            if (Modifier.isStatic(field.getModifiers())) {
                constants.add(field.getName());
            }
        }
        Matcher enumMatcher = ENUM.matcher(declarations);
        Set<String> auditedEnums = new TreeSet<>();
        while (enumMatcher.find()) {
            String enumName = enumMatcher.group(1);
            if (!INT_ENUM_TYPES.contains(enumName)) {
                continue;
            }
            auditedEnums.add(enumName);
            Matcher valueMatcher = ENUMERATOR.matcher(enumMatcher.group(2) + ",");
            while (valueMatcher.find()) {
                String value = valueMatcher.group(1);
                if (!constants.contains(value)) {
                    throw new AssertionError("missing Java enum constant " + value);
                }
            }
        }
        assertEquals(INT_ENUM_TYPES, auditedEnums);
    }

    private static Set<String> matches(Pattern pattern, String text) {
        Set<String> result = new TreeSet<>();
        Matcher matcher = pattern.matcher(text);
        while (matcher.find()) {
            result.add(matcher.group(1));
        }
        return result;
    }

    private static String publicHeaders() throws Exception {
        StringBuilder result = new StringBuilder();
        try (Stream<Path> paths = Files.list(Path.of("vendor", "box3d", "include", "box3d"))) {
            for (Path path : (Iterable<Path>) paths
                    .filter((java.nio.file.Path value) -> value.toString().endsWith(".h"))
                    .sorted()::iterator) {
                result.append(Files.readString(path, StandardCharsets.UTF_8)).append('\n');
            }
        }
        return result.toString();
    }
}
