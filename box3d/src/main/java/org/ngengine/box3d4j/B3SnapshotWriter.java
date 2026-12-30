package org.ngengine.box3d4j;

import java.nio.charset.StandardCharsets;
import java.util.Arrays;

/**
 * Little-endian writer for Box3D native-layout snapshot images.
 */
final class B3SnapshotWriter {
    private byte[] data = new byte[1024];
    private int size;

    int position() {
        return size;
    }

    void u8(int value) {
        ensure(1);
        data[size++] = (byte) value;
    }

    void u16(int value) {
        u8(value);
        u8(value >>> 8);
    }

    void u32(int value) {
        u16(value);
        u16(value >>> 16);
    }

    void u64(long value) {
        u32((int) value);
        u32((int) (value >>> 32));
    }

    void i32(int value) {
        u32(value);
    }

    void f32(float value) {
        u32(Float.floatToRawIntBits(value));
    }

    void pos(b3Pos value) {
        if (B3.b3IsDoublePrecision()) {
            u64(Double.doubleToRawLongBits(value.x));
            u64(Double.doubleToRawLongBits(value.y));
            u64(Double.doubleToRawLongBits(value.z));
        } else {
            f32((float) value.x);
            f32((float) value.y);
            f32((float) value.z);
        }
    }

    void vec3(b3Vec3 value) {
        f32(value.x);
        f32(value.y);
        f32(value.z);
    }

    void quat(b3Quat value) {
        vec3(value.v);
        f32(value.s);
    }

    void vec3OrZero(b3Vec3 value) {
        if (value == null) {
            zeros(12);
        } else {
            vec3(value);
        }
    }

    void quatOrZero(b3Quat value) {
        if (value == null) {
            zeros(16);
        } else {
            quat(value);
        }
    }

    void transform(b3Transform value) {
        vec3(value.p);
        quat(value.q);
    }

    void matrix3(b3Matrix3 value) {
        vec3(value.cx);
        vec3(value.cy);
        vec3(value.cz);
    }

    void bytes(byte[] value) {
        ensure(value.length);
        System.arraycopy(value, 0, data, size, value.length);
        size += value.length;
    }

    void fixedAscii(String value, int count) {
        byte[] bytes = value == null ? new byte[0] : value.getBytes(StandardCharsets.UTF_8);
        int length = Math.min(bytes.length, count);
        ensure(count);
        System.arraycopy(bytes, 0, data, size, length);
        size += count;
    }

    void zeros(int count) {
        if (count < 0) {
            throw new IllegalStateException("Snapshot record exceeds its native layout");
        }
        ensure(count);
        size += count;
    }

    byte[] toByteArray() {
        return Arrays.copyOf(data, size);
    }

    private void ensure(int count) {
        int required = size + count;
        if (required > data.length) {
            data = Arrays.copyOf(data, Math.max(required, data.length * 2));
        }
    }
}
