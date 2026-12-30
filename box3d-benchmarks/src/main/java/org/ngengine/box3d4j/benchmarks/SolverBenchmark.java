package org.ngengine.box3d4j.benchmarks;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetProfile;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import jdk.jfr.Configuration;
import jdk.jfr.Recording;
import org.ngengine.box3d4j.B3SolverDiagnostics;
import org.ngengine.box3d4j.b3Counters;
import org.ngengine.box3d4j.b3Profile;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BenchmarkManyPyramids;
import org.ngengine.box3d4j.samples.SampleScene;

/**
 * Fork-friendly, renderer-free benchmark for comparing solver backends.
 */
public final class SolverBenchmark {
    private SolverBenchmark() {
    }

    public static void main(String[] args) {
        int workers = integerArgument(args, 0, 1);
        int warmupSteps = integerArgument(args, 1, 120);
        int measuredSteps = integerArgument(args, 2, 360);
        int rounds = integerArgument(args, 3, 5);
        String scenario = args.length > 4 ? args[4].trim().toLowerCase(Locale.ROOT) : "large";
        String jfrFile = System.getProperty("box3d4j.benchmark.jfr", "").trim();
        if (!scenario.equals("large") && !scenario.equals("many") && !scenario.equals("wide")) {
            throw new IllegalArgumentException("scenario must be large, many, or wide");
        }
        if (!jfrFile.isEmpty() && rounds != 1) {
            throw new IllegalArgumentException("JFR profiling requires exactly one round");
        }

        Result[] results = new Result[rounds];
        for (int round = 0; round < rounds; ++round) {
            results[round] = runRound(workers, warmupSteps, measuredSteps, scenario,
                    jfrFile.isEmpty() ? null : Path.of(jfrFile));
        }
        Arrays.sort(results, (Result a,
                Result b) -> Double.compare(a.medianStepMs, b.medianStepMs));
        Result median = results[rounds / 2];
        double mean = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanStepMs).average().orElseThrow();
        double meanSolve = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanSolveMs).average().orElseThrow();
        double meanPrepare = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanPrepareMs).average()
                .orElseThrow();
        double meanWarm = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanWarmMs).average().orElseThrow();
        double meanImpulse = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanImpulseMs).average()
                .orElseThrow();
        double meanRelax = Arrays.stream(results)
                .mapToDouble((Result r) -> r.meanRelaxMs).average().orElseThrow();
        System.out.printf(Locale.ROOT,
                "RESULT backend=%s mode=%s scenario=%s workers=%d warmup=%d measured=%d rounds=%d "
                        + "meanStepMs=%.6f medianStepMs=%.6f p95StepMs=%.6f meanSolveMs=%.6f "
                        + "meanPrepareMs=%.6f meanWarmMs=%.6f meanImpulseMs=%.6f meanRelaxMs=%.6f "
                        + "bodies=%d contacts=%d stateHash=%016x%n",
                B3SolverDiagnostics.backendId(), B3SolverDiagnostics.backendMode(), scenario, workers,
                warmupSteps, measuredSteps, rounds,
                mean, median.medianStepMs, median.p95StepMs, meanSolve,
                meanPrepare, meanWarm, meanImpulse, meanRelax, median.bodies,
                median.contacts, median.stateHash);
    }

    private static Result runRound(int workers, int warmupSteps, int measuredSteps, String scenario,
            Path jfrFile) {
        // Prime the JFR event configuration before scene creation and warm-up. At the measurement
        // boundary a second recording with identical settings takes over before the warm-up
        // recording stops, so the JVM does not invalidate hot code and the artifact contains only
        // measured samples.
        try (BenchmarkRecording recording = BenchmarkRecording.start(jfrFile);
                SampleScene scene = scenario.equals("many")
                        ? BenchmarkManyPyramids.createScene()
                        : BenchmarkLargePyramid.createScene()) {
            b3World_SetWorkerCount(scene.worldId(), workers);
            int subSteps = scenario.equals("wide") ? 32 : 4;
            for (int i = 0; i < warmupSteps; ++i) {
                scene.step(1.0f / 60.0f, subSteps);
            }
            if (recording != null) {
                recording.beginMeasurement();
            }
            long[] samples = new long[measuredSteps];
            double solveTotal = 0.0;
            double prepareTotal = 0.0;
            double warmTotal = 0.0;
            double impulseTotal = 0.0;
            double relaxTotal = 0.0;
            for (int i = 0; i < measuredSteps; ++i) {
                long start = System.nanoTime();
                scene.step(1.0f / 60.0f, subSteps);
                samples[i] = System.nanoTime() - start;
                b3Profile profile = b3World_GetProfile(scene.worldId());
                solveTotal += profile.solve;
                prepareTotal += profile.prepareConstraints;
                warmTotal += profile.warmStart;
                impulseTotal += profile.solveImpulses;
                relaxTotal += profile.relaxImpulses;
            }
            if (recording != null) {
                recording.finish();
            }
            Arrays.sort(samples);
            double mean = Arrays.stream(samples).average().orElseThrow() * 1.0e-6;
            double median = percentile(samples, 0.50) * 1.0e-6;
            double p95 = percentile(samples, 0.95) * 1.0e-6;
            b3Counters counters = b3World_GetCounters(scene.worldId());
            return new Result(mean, median, p95, solveTotal / measuredSteps,
                    prepareTotal / measuredSteps, warmTotal / measuredSteps,
                    impulseTotal / measuredSteps, relaxTotal / measuredSteps,
                    counters.bodyCount, counters.contactCount,
                    B3SolverDiagnostics.worldStateHash(scene.worldId()));
        }
    }

    private static long percentile(long[] sorted, double percentile) {
        int index = (int) Math.ceil(percentile * sorted.length) - 1;
        return sorted[Math.max(0, Math.min(index, sorted.length - 1))];
    }

    private static int integerArgument(String[] args, int index, int fallback) {
        if (index >= args.length) {
            return fallback;
        }
        int value = Integer.parseInt(args[index]);
        if (value <= 0) {
            throw new IllegalArgumentException("numeric arguments must be positive");
        }
        return value;
    }

    private record Result(double meanStepMs, double medianStepMs, double p95StepMs,
            double meanSolveMs, double meanPrepareMs, double meanWarmMs,
            double meanImpulseMs, double meanRelaxMs,
            int bodies, int contacts, long stateHash) {
    }

    private static final class BenchmarkRecording implements AutoCloseable {
        private final Configuration configuration;
        private final Path destination;
        private Recording warmup;
        private Recording measured;

        private BenchmarkRecording(Configuration configuration, Path destination) {
            this.configuration = configuration;
            this.destination = destination;
        }

        static BenchmarkRecording start(Path destination) {
            if (destination == null) {
                return null;
            }
            try {
                Path absolute = destination.toAbsolutePath();
                Path parent = absolute.getParent();
                if (parent != null) {
                    Files.createDirectories(parent);
                }
                BenchmarkRecording profile = new BenchmarkRecording(
                        Configuration.getConfiguration("profile"), absolute);
                profile.warmup = new Recording(profile.configuration);
                profile.warmup.setName("box3d4j-simd-warmup");
                profile.warmup.start();
                return profile;
            } catch (Exception failure) {
                throw new IllegalStateException("cannot prime benchmark JFR at " + destination,
                        failure);
            }
        }

        void beginMeasurement() {
            try {
                measured = new Recording(configuration);
                measured.setName("box3d4j-simd-measured");
                measured.setDestination(destination);
                measured.start();
                warmup.stop();
                warmup.close();
                warmup = null;
            } catch (Exception failure) {
                throw new IllegalStateException("cannot rotate benchmark JFR to " + destination,
                        failure);
            }
        }

        void finish() {
            if (measured != null) {
                measured.stop();
            }
        }

        @Override
        public void close() {
            if (measured != null) {
                measured.close();
                measured = null;
            }
            if (warmup != null) {
                warmup.close();
                warmup = null;
            }
        }
    }

}
