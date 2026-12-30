package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * Builds the pinned, scalar C engine once per test JVM and links each parity probe independently.
 * Probes with different compiler flags or additional include paths use their own builds.
 */
final class NativeProbe {
    private static Path compiledRoot;
    private static List<String> objects;

    private NativeProbe() {
    }

    static void compile(Path root, String source, Path executable) throws IOException, InterruptedException {
        List<String> command = compiler(root);
        command.addAll(engineObjects(root));
        if ("box3d_all_ops_probe.c".equals(source)) {
            Path shared = root.resolve("vendor/box3d/shared");
            command.add("-I" + shared);
            command.add(shared.resolve("wagon.c").toString());
        }
        command.add(root.resolve("tools/parity").resolve(source).toString());
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        runCompiler(command, root);
    }

    private static List<String> compiler(Path root) {
        List<String> command = new ArrayList<>(List.of("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src"), "-pthread"));
        addPrecisionFlag(command);
        return command;
    }

    static void addPrecisionFlag(List<String> command) {
        if (B3.b3IsDoublePrecision()) {
            command.add("-DBOX3D_DOUBLE_PRECISION");
        }
    }

    private static synchronized List<String> engineObjects(Path root)
            throws IOException, InterruptedException {
        if (root.equals(compiledRoot)) {
            return objects;
        }
        List<Path> sources;
        try (Stream<Path> files = Files.list(root.resolve("vendor/box3d/src"))) {
            sources = files.filter((Path path) -> path.toString().endsWith(".c"))
                    .sorted()
                    .collect(Collectors.toList());
        }
        Path directory = Files.createTempDirectory("box3d-parity-");
        directory.toFile().deleteOnExit();
        List<String> command = compiler(root);
        command.add("-c");
        List<String> paths = new ArrayList<>(sources.size());
        for (Path source : sources) {
            command.add(source.toString());
            String name = source.getFileName().toString();
            Path object = directory.resolve(name.substring(0, name.length() - 2) + ".o");
            object.toFile().deleteOnExit();
            paths.add(object.toString());
        }
        runCompiler(command, directory);
        objects = List.copyOf(paths);
        compiledRoot = root;
        return objects;
    }

    private static void runCompiler(List<String> command, Path directory)
            throws IOException, InterruptedException {
        Process process = new ProcessBuilder(command).directory(directory.toFile())
                .redirectErrorStream(true).start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), output);
    }
}
