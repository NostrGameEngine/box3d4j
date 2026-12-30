package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;

import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Exact XorShift32 helper and deterministic trigonometry used by the upstream samples.
 */
final class SampleRandom {
    private int seed;

    SampleRandom(int seed) {
        this.seed = seed;
    }

    int seed() {
        return seed;
    }

    private int next() {
        int x = seed;
        x ^= x << 13;
        x ^= x >>> 17;
        x ^= x << 5;
        seed = x;
        return x & 32767;
    }

    float range(float lower, float upper) {
        float r = (float) (next() & 32767) / 32767.0f;
        return (upper - lower) * r + lower;
    }

    int intRange(int lower, int upper) {
        return lower + next() % (upper - lower + 1);
    }

    b3Vec3 vector(b3Vec3 lower, b3Vec3 upper) {
        return new b3Vec3(range(lower.x, upper.x), range(lower.y, upper.y),
                range(lower.z, upper.z));
    }

    b3Vec3 uniform(float lower, float upper) {
        return new b3Vec3(range(lower, upper), range(lower, upper), range(lower, upper));
    }

    b3Vec3 unitVector() {
        float u1 = range(0.0f, 1.0f);
        float u2 = range(0.0f, 2.0f * B3_PI);
        float u3 = range(0.0f, 2.0f * B3_PI);
        float a = (float) StrictMath.sqrt(1.0f - u1);
        float b = (float) StrictMath.sqrt(u1);
        b3CosSin cs2 = b3ComputeCosSin(u2);
        b3CosSin cs3 = b3ComputeCosSin(u3);
        return new b3Vec3(a * cs2.sine, a * cs2.cosine, b * cs3.sine);
    }

    b3Quat quaternion() {
        float u1 = range(0.0f, 1.0f);
        float u2 = range(0.0f, 2.0f * B3_PI);
        float u3 = range(0.0f, 2.0f * B3_PI);
        float a = (float) StrictMath.sqrt(1.0f - u1);
        float b = (float) StrictMath.sqrt(u1);
        b3CosSin cs2 = b3ComputeCosSin(u2);
        b3CosSin cs3 = b3ComputeCosSin(u3);
        return new b3Quat(new b3Vec3(a * cs2.sine, a * cs2.cosine, b * cs3.sine), b * cs3.cosine);
    }
}
