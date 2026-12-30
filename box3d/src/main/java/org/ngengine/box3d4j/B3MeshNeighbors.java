package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Mul;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Sub;

import java.util.Arrays;

/**
 * Neighbor normals and vertex cones for the Box3D 804557e mesh contact pipeline.
 */
final class B3MeshNeighbors {
    static final float TOLERANCE = 0.0175f;
    static final float COS_SQUARED = 1 - TOLERANCE * TOLERANCE;

    // Even entries of Box3D's quantized angle table, one cosine and sine per signed edge step.
    private static final float[] ANGLES = {
            1.0f, 0.0f, 0.99969405f, 0.024734428f, 0.99877644f, 0.04945372f,
            0.99724764f, 0.074142754f, 0.99510866f, 0.09878642f, 0.9923608f, 0.12336964f,
            0.9890057f, 0.14787737f, 0.9850455f, 0.17229462f, 0.98048246f, 0.19660644f,
            0.97531956f, 0.22079796f, 0.96955985f, 0.24485438f, 0.9632069f, 0.26876098f,
            0.95626456f, 0.29250312f, 0.9487371f, 0.3160663f, 0.9406291f, 0.33943605f,
            0.9319456f, 0.36259815f, 0.9226918f, 0.38553834f, 0.91287345f, 0.40824264f,
            0.9024965f, 0.43069714f, 0.89156735f, 0.4528881f, 0.8800927f, 0.47480196f,
            0.8680794f, 0.4964253f, 0.8555351f, 0.51774484f, 0.8424672f, 0.5387476f,
            0.8288838f, 0.55942076f, 0.8147933f, 0.57975155f, 0.8002042f, 0.59972763f,
            0.78512543f, 0.6193367f, 0.7695663f, 0.6385669f, 0.7535363f, 0.65740633f,
            0.73704517f, 0.6758435f, 0.7201031f, 0.6938671f, 0.70272034f, 0.71146613f,
            0.6849077f, 0.7286299f, 0.66667587f, 0.74534774f, 0.6480362f, 0.76160955f,
            0.62899995f, 0.7774054f, 0.60957885f, 0.79272544f, 0.58978474f, 0.8075605f,
            0.5696297f, 0.82190144f, 0.5491262f, 0.83573943f, 0.52828664f, 0.8490661f,
            0.5071239f, 0.8618732f, 0.48565078f, 0.8741529f, 0.4638805f, 0.88589776f,
            0.44182643f, 0.89710057f, 0.419502f, 0.9077544f, 0.39692086f, 0.9178528f,
            0.37409684f, 0.9273896f, 0.35104394f, 0.936359f, 0.32777625f, 0.9447554f,
            0.304308f, 0.9525737f, 0.2806535f, 0.9598091f, 0.25682732f, 0.9664573f,
            0.23284398f, 0.9725141f, 0.20871817f, 0.97797585f, 0.18446463f, 0.98283917f,
            0.16009824f, 0.9871011f, 0.13563387f, 0.990759f, 0.111086525f, 0.9938107f,
            0.0864712f, 0.9962543f, 0.061802965f, 0.99808836f, 0.03709691f, 0.9993117f,
            0.012368159f, 0.9999235f, -0.012368159f, 0.9999235f, -0.03709691f, 0.9993117f,
            -0.061802965f, 0.99808836f, -0.0864712f, 0.9962543f, -0.111086525f, 0.9938107f,
            -0.13563387f, 0.990759f, -0.16009824f, 0.9871011f, -0.18446463f, 0.98283917f,
            -0.20871817f, 0.97797585f, -0.23284398f, 0.9725141f, -0.25682732f, 0.9664573f,
            -0.2806535f, 0.9598091f, -0.304308f, 0.9525737f, -0.32777625f, 0.9447554f,
            -0.35104394f, 0.936359f, -0.37409684f, 0.9273896f, -0.39692086f, 0.9178528f,
            -0.419502f, 0.9077544f, -0.44182643f, 0.89710057f, -0.4638805f, 0.88589776f,
            -0.48565078f, 0.8741529f, -0.5071239f, 0.8618732f, -0.52828664f, 0.8490661f,
            -0.5491262f, 0.83573943f, -0.5696297f, 0.82190144f, -0.58978474f, 0.8075605f,
            -0.60957885f, 0.79272544f, -0.62899995f, 0.7774054f, -0.6480362f, 0.76160955f,
            -0.66667587f, 0.74534774f, -0.6849077f, 0.7286299f, -0.70272034f, 0.71146613f,
            -0.7201031f, 0.6938671f, -0.73704517f, 0.6758435f, -0.7535363f, 0.65740633f,
            -0.7695663f, 0.6385669f, -0.78512543f, 0.6193367f, -0.8002042f, 0.59972763f,
            -0.8147933f, 0.57975155f, -0.8288838f, 0.55942076f, -0.8424672f, 0.5387476f,
            -0.8555351f, 0.51774484f, -0.8680794f, 0.4964253f, -0.8800927f, 0.47480196f,
            -0.89156735f, 0.4528881f, -0.9024965f, 0.43069714f, -0.91287345f, 0.40824264f,
            -0.9226918f, 0.38553834f, -0.9319456f, 0.36259815f, -0.9406291f, 0.33943605f,
            -0.9487371f, 0.3160663f, -0.95626456f, 0.29250312f, -0.9632069f, 0.26876098f,
            -0.96955985f, 0.24485438f, -0.97531956f, 0.22079796f, -0.98048246f, 0.19660644f,
            -0.9850455f, 0.17229462f, -0.9890057f, 0.14787737f, -0.9923608f, 0.12336964f,
            -0.99510866f, 0.09878642f, -0.99724764f, 0.074142754f, -0.99877644f, 0.04945372f,
            -0.99969405f, 0.024734428f, -1.0f, 0.0f,
    };

    private B3MeshNeighbors() {
    }

    static b3Vec3 normal(b3Vec3[] v) {
        return b3Normalize(b3Cross(b3Sub(v[1], v[0]), b3Sub(v[2], v[0])));
    }

    static void buildRings(b3MeshData mesh, b3Vec3[] normals) {
        int count = mesh.vertexCount;
        int[] starts = new int[count + 1];
        for (b3MeshTriangle triangle : mesh.triangles) {
            starts[triangle.index1 + 1]++;
            starts[triangle.index2 + 1]++;
            starts[triangle.index3 + 1]++;
        }
        for (int i = 1; i <= count; ++i) {
            starts[i] += starts[i - 1];
        }
        int[] cursor = Arrays.copyOf(starts, count);
        int[] fans = new int[starts[count]];
        for (int i = 0; i < mesh.triangleCount; ++i) {
            b3MeshTriangle triangle = mesh.triangles[i];
            fans[cursor[triangle.index1]++] = i;
            fans[cursor[triangle.index2]++] = i;
            fans[cursor[triangle.index3]++] = i;
        }
        int[] seen = new int[count];
        Arrays.fill(seen, -1);
        short[] entries = new short[count + 4 * fans.length];
        mesh.ringStarts = new int[count + 1];
        int size = 0;
        for (int vertex = 0; vertex < count; ++vertex) {
            mesh.ringStarts[vertex] = size;
            if ((mesh.vertexFlags[vertex] & B3.b3_flatVertex) != 0) {
                continue;
            }
            int header = size++;
            for (int i = starts[vertex]; i < starts[vertex + 1]; i++) {
                b3MeshTriangle triangle = mesh.triangles[fans[i]];
                int k = corner(triangle, vertex);
                for (int j = 1; j <= 2; j++) {
                    int other = index(triangle, (k + j) % 3);
                    if (seen[other] != vertex) {
                        seen[other] = vertex;
                        entries[size++] = encode(b3Sub(mesh.vertices[other], mesh.vertices[vertex]));
                    }
                }
            }
            int cliffStart = size;
            for (int i = starts[vertex]; i < starts[vertex + 1]; i++) {
                int triangle = fans[i];
                int k = corner(mesh.triangles[triangle], vertex);
                for (int j = 0; j < 2; ++j) {
                    int edge = (k + 3 - j) % 3;
                    if (mesh.edgeAngles[3 * triangle + edge] == B3.B3_BOUNDARY_EDGE_ANGLE) {
                        entries[size++] = encode(b3Neg(normals[triangle]));
                    }
                }
            }
            entries[header] = (short) (size - cliffStart);
        }
        mesh.ringStarts[count] = size;
        mesh.ringEntries = Arrays.copyOf(entries, size);
    }

    private static int corner(b3MeshTriangle triangle, int vertex) {
        return triangle.index1 == vertex ? 0 : triangle.index2 == vertex ? 1 : 2;
    }

    private static int index(b3MeshTriangle triangle, int corner) {
        return corner == 0 ? triangle.index1 : corner == 1 ? triangle.index2 : triangle.index3;
    }

    private static float fold(float x, float y) {
        return (1 - Math.abs(y)) * (x >= 0 ? 1 : -1);
    }

    private static short encode(b3Vec3 v) {
        float sum = Math.abs(v.x) + Math.abs(v.y) + Math.abs(v.z);
        float x = v.x / sum;
        float y = v.y / sum;
        float u = v.z < 0 ? fold(x, y) : x;
        float w = v.z < 0 ? fold(y, x) : y;
        return (short) ((int) (127.5f * (u + 1) + 0.5f) | (int) (127.5f * (w + 1) + 0.5f) << 8);
    }

    private static b3Vec3 decode(int code) {
        float x = (code & 255) * (2.0f / 255) - 1;
        float y = (code >>> 8) * (2.0f / 255) - 1;
        float z = 1 - Math.abs(x) - Math.abs(y);
        return b3Normalize(z < 0 ? new b3Vec3(fold(x, y), fold(y, x), z) : new b3Vec3(x, y, z));
    }

    private static boolean uniform(b3Vec3 s) {
        return Math.abs(s.x) == Math.abs(s.y) && Math.abs(s.x) == Math.abs(s.z);
    }

    private static b3Vec3 inverseScale(b3Vec3 s) {
        if (uniform(s)) {
            return new b3Vec3(Math.signum(s.x), Math.signum(s.y), Math.signum(s.z));
        }
        return new b3Vec3(1 / s.x, 1 / s.y, 1 / s.z);
    }

    static b3Vec3 neighbor(b3Mesh mesh, int triangle, int edge) {
        b3MeshData data = mesh.data;
        if (data.edgeAngles == null) {
            return null;
        }
        b3Vec3 scale = mesh.scale;
        if (scale.x * scale.y * scale.z < 0) {
            edge = 2 - edge;
        }
        int angle = data.edgeAngles[3 * triangle + edge];
        if (angle == B3.B3_BOUNDARY_EDGE_ANGLE) {
            return null;
        }
        b3MeshTriangle t = data.triangles[triangle];
        b3Vec3 a = data.vertices[index(t, edge)];
        b3Vec3 ab = b3Sub(data.vertices[index(t, (edge + 1) % 3)], a);
        b3Vec3 ac = b3Sub(data.vertices[index(t, (edge + 2) % 3)], a);
        b3Vec3 n = b3Normalize(b3Cross(ab, ac));
        b3Vec3 outward = b3Cross(b3Normalize(ab), n);
        int offset = 2 * Math.abs(angle);
        float sine = angle < 0 ? -ANGLES[offset + 1] : ANGLES[offset + 1];
        b3Vec3 result = b3Mul(inverseScale(scale), b3Add(b3MulSV(ANGLES[offset], n),
                b3MulSV(sine, outward)));
        return uniform(scale) ? result : b3Normalize(result);
    }

    static boolean inCone(b3Mesh mesh, int triangle, int vertex, b3Vec3 direction) {
        b3MeshData data = mesh.data;
        if (data.ringStarts == null) {
            return true;
        }
        int start = data.ringStarts[vertex];
        int end = data.ringStarts[vertex + 1];
        boolean uniform = uniform(mesh.scale);
        b3Vec3 cliffScale = inverseScale(mesh.scale);
        if (start == end) {
            b3MeshTriangle t = data.triangles[triangle];
            b3Vec3 a = data.vertices[t.index1];
            b3Vec3 n = b3Normalize(b3Cross(b3Sub(data.vertices[t.index2], a), b3Sub(data.vertices[t.index3], a)));
            float cosine = b3Dot(direction, b3Normalize(b3Mul(cliffScale, n)));
            return cosine > 0 && cosine * cosine >= COS_SQUARED;
        }
        int cliffStart = end - Short.toUnsignedInt(data.ringEntries[start]);
        b3Vec3 edgeScale = uniform ? cliffScale : mesh.scale;
        b3Vec3 edgeNormal = b3Mul(edgeScale, direction);
        b3Vec3 cliffNormal = b3Mul(cliffScale, direction);
        for (int i = start + 1; i < end; i++) {
            boolean cliff = i >= cliffStart;
            b3Vec3 axis = decode(Short.toUnsignedInt(data.ringEntries[i]));
            float limit = uniform ? TOLERANCE : TOLERANCE * b3Length(b3Mul(cliff ? cliffScale : edgeScale, axis));
            if (b3Dot(cliff ? cliffNormal : edgeNormal, axis) > limit) {
                return false;
            }
        }
        return true;
    }

    static byte[] heightFlags(b3HeightFieldData field) {
        int count = field.rowCount * field.columnCount;
        byte[] vertices = new byte[count];
        Arrays.fill(vertices, (byte) B3.b3_flatVertex);
        for (int cell = 0; cell < field.materialIndices.length; ++cell) {
            if (Byte.toUnsignedInt(field.materialIndices[cell]) == B3.B3_HEIGHT_FIELD_HOLE) {
                continue;
            }
            for (int parity = 0; parity < 2; ++parity) {
                int index = 2 * cell + parity;
                b3Triangle triangle = b3GetHeightFieldTriangle(field, index);
                int[] ids = { triangle.i1, triangle.i2, triangle.i3 };
                b3Vec3[] v = triangle.vertices;
                b3Vec3 face = normal(v);
                for (int i = 0; i < 3; i++) {
                    int next = (i + 1) % 3;
                    b3Vec3 adjacent = neighbor(field, index, i);
                    if (adjacent != null && parity == 1) {
                        continue;
                    }
                    int quantized = 1;
                    if (adjacent != null) {
                        b3Vec3 tangent = b3Cross(b3Normalize(b3Sub(v[next], v[i])), face);
                        float angle = B3.b3Atan2(b3Dot(adjacent, tangent), b3Dot(adjacent, face));
                        float scaled = angle * (127.0f / B3.B3_PI);
                        quantized = scaled >= 0 ? (int) (scaled + 0.5f) : -(int) (0.5f - scaled);
                    }
                    if (quantized != 0) {
                        vertices[ids[i]] &= ~B3.b3_flatVertex;
                        vertices[ids[next]] &= ~B3.b3_flatVertex;
                    }
                    if (quantized < 0) {
                        vertices[ids[i]] |= B3.b3_concaveVertex;
                        vertices[ids[next]] |= B3.b3_concaveVertex;
                    }
                }
            }
        }
        byte[] bits = new byte[(count + 7) / 8];
        for (int i = 0; i < count; ++i) {
            if (vertices[i] == 0) {
                bits[i >> 3] |= (byte) (1 << (i & 7));
            }
        }
        return bits;
    }

    private static int cell(b3HeightFieldData field, int row, int column) {
        if (row < 0 || column < 0 || row >= field.rowCount - 1 || column >= field.columnCount - 1) {
            return -1;
        }
        int cell = row * (field.columnCount - 1) + column;
        return Byte.toUnsignedInt(field.materialIndices[cell]) == B3.B3_HEIGHT_FIELD_HOLE ? -1 : cell;
    }

    static b3Vec3 neighbor(b3HeightFieldData field, int triangle, int edge) {
        int columns = field.columnCount - 1;
        int row = (triangle / 2) / columns;
        int column = (triangle / 2) % columns;
        int delta = (triangle & 1) == 1 ? 1 : -1;
        if (field.clockwise) {
            edge = 2 - edge;
        }
        int other = cell(field, row + (edge == 2 ? delta : 0), column + (edge == 0 ? delta : 0));
        return other < 0 ? null : normal(b3GetHeightFieldTriangle(field, 2 * other + 1 - (triangle & 1)).vertices);
    }

    static boolean inCone(b3HeightFieldData field, int vertex, b3Vec3 direction) {
        int row = vertex / field.columnCount;
        int column = vertex % field.columnCount;
        for (int i = 0; i < 4; ++i) {
            int cell = cell(field, row - i / 2, column - i % 2);
            if (cell < 0) {
                continue;
            }
            for (int parity = i == 3 ? 1 : 0; parity <= (i == 0 ? 0 : 1); ++parity) {
                int index = 2 * cell + parity;
                b3Triangle fan = b3GetHeightFieldTriangle(field, index);
                int k = fan.i1 == vertex ? 0 : fan.i2 == vertex ? 1 : 2;
                for (int j = 1; j <= 2; j++) {
                    b3Vec3 edge = b3Sub(fan.vertices[(k + j) % 3], fan.vertices[k]);
                    float lean = b3Dot(direction, edge);
                    if (lean > 0 && lean * lean > TOLERANCE * TOLERANCE * b3LengthSquared(edge)) {
                        return false;
                    }
                    if (neighbor(field, index, j == 1 ? k : (k + 2) % 3) == null
                            && b3Dot(direction, normal(fan.vertices)) < -TOLERANCE) {
                        return false;
                    }
                }
            }
        }
        return true;
    }
}
