package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;

/**
 * Clang-backed audit that every named C record field remains visible in Java.
 */
final class PublicRecordSurfaceParityTest {
    private static final Pattern RECORD = Pattern.compile("RecordDecl .*\\bstruct (b3\\w+) definition$");
    private static final Pattern FIELD = Pattern.compile("FieldDecl .*\\b([A-Za-z_]\\w*) '[^']+'");
    private static final Pattern NODE_KIND = Pattern.compile("[A-Za-z]+(?:Decl|Comment|Attr)\\b");

    @Test
    void publicRecordNamesAndNamedFieldsArePresentInJava() throws Exception {
        File root = new File(".").getCanonicalFile();
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-x", "c", "-std=c17",
                "-I" + new File(root, "vendor/box3d/include"), "-Xclang", "-ast-dump", "-fsyntax-only",
                "-include", "box3d/box3d.h", "/dev/null"));
        NativeProbe.addPrecisionFlag(command);
        Process process = new ProcessBuilder(command).directory(root).redirectErrorStream(true).start();
        String ast = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), ast);

        Map<String, Set<String>> records = parseRecords(ast);
        assertEquals(B3.b3IsDoublePrecision() ? 118 : 115, records.size(),
                "unexpected public C record inventory");
        for (Map.Entry<String, Set<String>> entry : records.entrySet()) {
            Class<?> javaType = Class.forName("org.ngengine.box3d4j." + entry.getKey());
            Set<String> javaFields = new TreeSet<>();
            for (Field field : javaType.getFields()) {
                if (!Modifier.isStatic(field.getModifiers())) {
                    javaFields.add(field.getName());
                }
            }
            Set<String> missing = new TreeSet<>(entry.getValue());
            missing.removeAll(javaFields);
            assertTrue(missing.isEmpty(), entry.getKey() + " missing fields " + missing);
        }
    }

    private static Map<String, Set<String>> parseRecords(String ast) {
        Map<String, Set<String>> records = new TreeMap<>();
        String current = null;
        int recordDepth = -1;
        for (String line : ast.split("\\R")) {
            Matcher kindMatcher = NODE_KIND.matcher(line);
            int nodeDepth = kindMatcher.find() ? kindMatcher.start() : -1;
            Matcher recordMatcher = RECORD.matcher(line);
            if (recordMatcher.find()) {
                current = recordMatcher.group(1);
                recordDepth = line.indexOf("RecordDecl");
                records.computeIfAbsent(current, (String ignored) -> new TreeSet<>());
                continue;
            }
            if (current == null) {
                continue;
            }
            if (nodeDepth == recordDepth) {
                current = null;
                continue;
            }
            boolean directField = line.indexOf("FieldDecl") == recordDepth + 2;
            boolean promotedAnonymousField = line.indexOf("IndirectFieldDecl") == recordDepth + 2;
            if (!directField && !promotedAnonymousField) {
                continue;
            }
            if (directField && line.contains(" implicit ")) {
                continue;
            }
            Matcher fieldMatcher = FIELD.matcher(line);
            if (fieldMatcher.find() && !"implicit".equals(fieldMatcher.group(1))) {
                records.get(current).add(fieldMatcher.group(1));
            }
        }
        return records;
    }
}
