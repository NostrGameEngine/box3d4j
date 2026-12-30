package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.LinkedHashSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.ngengine.box3d4j.samples.SampleCatalog;
import org.junit.jupiter.api.Test;

/**
 * Executable inventory of the sample registry pinned in vendor/box3d.
 */
final class SampleCatalogParityTest {
    private static final Pattern REGISTRATION = Pattern.compile(
            "RegisterSample\\s*\\(\\s*\"([^\"]+)\"\\s*,\\s*\"([^\"]+)\"");

    @Test
    void catalogCoverageIsMeasuredAgainstPinnedUpstreamRegistry() throws IOException {
        Set<String> upstream = new LinkedHashSet<>();
        Set<String> activeUpstream = new LinkedHashSet<>();
        AtomicInteger registrationCount = new AtomicInteger();
        AtomicInteger activeRegistrationCount = new AtomicInteger();
        Path directory = Paths.get("vendor", "box3d", "samples");
        try (Stream<Path> files = Files.list(directory)) {
            files.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".cpp"))
                    .sorted()
                    .forEach((java.nio.file.Path path) -> collect(path, upstream, registrationCount,
                            activeUpstream, activeRegistrationCount));
        }
        assertEquals(217, registrationCount.get(), "pinned upstream RegisterSample inventory changed");
        assertEquals(216, upstream.size(), "pinned upstream unique category/name inventory changed");
        assertEquals(215, activeRegistrationCount.get(),
                "pinned upstream active RegisterSample inventory changed");
        assertEquals(215, activeUpstream.size(),
                "pinned upstream active unique category/name inventory changed");
        assertEquals(2, registrationCount.get() - activeRegistrationCount.get(),
                "pinned upstream #if 0 registration inventory changed");
        Set<String> disabledUpstream = new LinkedHashSet<>(upstream);
        disabledUpstream.removeAll(activeUpstream);
        assertEquals(Set.of("Ragdoll / Pose"), disabledUpstream,
                "the textual-only #if 0 registry boundary changed");

        Set<String> portedRegistrations = new LinkedHashSet<>();
        for (SampleCatalog.Entry entry : SampleCatalog.entries()) {
            if (upstream.contains(entry.qualifiedName())) {
                portedRegistrations.add(entry.qualifiedName());
            }
        }
        assertEquals(activeUpstream, portedRegistrations, "active Box3D sample coverage changed");
        assertEquals(SampleCatalog.entries().size(), SampleCatalog.entries().stream()
                .map(SampleCatalog.Entry::qualifiedName).distinct().count(), "duplicate sample");
    }

    private static void collect(Path path, Set<String> registrations, AtomicInteger registrationCount,
            Set<String> activeRegistrations,
            AtomicInteger activeRegistrationCount) {
        try {
            String source = Files.readString(path);
            collectRegistrations(source, registrations, registrationCount);
            collectRegistrations(removeIfZeroBlocks(source), activeRegistrations,
                    activeRegistrationCount);
        } catch (IOException exception) {
            throw new IllegalStateException("cannot read " + path, exception);
        }
    }

    private static void collectRegistrations(String source, Set<String> registrations,
            AtomicInteger registrationCount) {
        Matcher matcher = REGISTRATION.matcher(source);
        while (matcher.find()) {
            registrationCount.incrementAndGet();
            registrations.add(matcher.group(1) + " / " + matcher.group(2));
        }
    }

    /**
     * Removes pinned C/C++ regions whose controlling directive is literally {@code #if 0}.
     */
    private static String removeIfZeroBlocks(String source) {
        StringBuilder active = new StringBuilder(source.length());
        int disabledDepth = 0;
        for (String line : source.split("\\R", -1)) {
            String trimmed = line.trim();
            boolean conditionalStart = trimmed.startsWith("#if ")
                    || trimmed.startsWith("#ifdef") || trimmed.startsWith("#ifndef");
            if (disabledDepth > 0) {
                if (conditionalStart) {
                    disabledDepth += 1;
                } else if (trimmed.startsWith("#endif")) {
                    disabledDepth -= 1;
                }
                continue;
            }
            if (trimmed.matches("#if\\s+0(?:\\s.*)?")) {
                disabledDepth = 1;
                continue;
            }
            active.append(line).append('\n');
        }
        assertEquals(0, disabledDepth, "unterminated pinned #if 0 block");
        return active.toString();
    }
}
