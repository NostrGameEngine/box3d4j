package org.ngengine.box3d4j;

/*
 * rapidhash V3, Copyright (C) 2025 Nicolas De Carli.
 * Based on wyhash by Wang Yi <godspeed_china@yeah.net>.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

final class B3Hash64Port {
    private static final long S0 = 0x2d358dccaa6c78a5L;
    private static final long S1 = 0x8bb84b93962eacc9L;
    private static final long S2 = 0x4b33a62ed433d4a3L;
    private static final long S3 = 0x4d5a2da51de1aa47L;
    private static final long S4 = 0xa0761d6478bd642fL;
    private static final long S5 = 0xe7037ed1a0b428dbL;
    private static final long S6 = 0x90ed1765281c388cL;
    private static final long S7 = 0xaaaaaaaaaaaaaaaaL;

    private B3Hash64Port() {
    }

    static long hashNonZero(byte[] bytes, int count) {
        if (count <= 0) {
            return 1;
        }
        if (bytes == null || count > bytes.length) {
            throw new IllegalArgumentException("hash input is shorter than count");
        }
        long seed = mix(S2, S1);
        long a = 0;
        long b = 0;
        int remaining = count;
        int p = 0;
        if (count <= 16) {
            if (count >= 4) {
                seed ^= count;
                if (count >= 8) {
                    a = read64(bytes, 0);
                    b = read64(bytes, count - 8);
                } else {
                    a = read32(bytes, 0);
                    b = read32(bytes, count - 4);
                }
            } else {
                a = ((bytes[0] & 0xffL) << 45) | (bytes[count - 1] & 0xffL);
                b = bytes[count >>> 1] & 0xffL;
            }
        } else {
            if (count > 112) {
                long see1 = seed;
                long see2 = seed;
                long see3 = seed;
                long see4 = seed;
                long see5 = seed;
                long see6 = seed;
                do {
                    seed = mix(read64(bytes, p) ^ S0, read64(bytes, p + 8) ^ seed);
                    see1 = mix(read64(bytes, p + 16) ^ S1, read64(bytes, p + 24) ^ see1);
                    see2 = mix(read64(bytes, p + 32) ^ S2, read64(bytes, p + 40) ^ see2);
                    see3 = mix(read64(bytes, p + 48) ^ S3, read64(bytes, p + 56) ^ see3);
                    see4 = mix(read64(bytes, p + 64) ^ S4, read64(bytes, p + 72) ^ see4);
                    see5 = mix(read64(bytes, p + 80) ^ S5, read64(bytes, p + 88) ^ see5);
                    see6 = mix(read64(bytes, p + 96) ^ S6, read64(bytes, p + 104) ^ see6);
                    p += 112;
                    remaining -= 112;
                } while (remaining > 112);
                seed ^= see1;
                see2 ^= see3;
                see4 ^= see5;
                seed ^= see6;
                see2 ^= see4;
                seed ^= see2;
            }
            if (remaining > 16) {
                seed = mix(read64(bytes, p) ^ S2, read64(bytes, p + 8) ^ seed);
                if (remaining > 32) {
                    seed = mix(read64(bytes, p + 16) ^ S2, read64(bytes, p + 24) ^ seed);
                    if (remaining > 48) {
                        seed = mix(read64(bytes, p + 32) ^ S1, read64(bytes, p + 40) ^ seed);
                        if (remaining > 64) {
                            seed = mix(read64(bytes, p + 48) ^ S1, read64(bytes, p + 56) ^ seed);
                            if (remaining > 80) {
                                seed = mix(read64(bytes, p + 64) ^ S2, read64(bytes, p + 72) ^ seed);
                                if (remaining > 96) {
                                    seed = mix(read64(bytes, p + 80) ^ S1, read64(bytes, p + 88) ^ seed);
                                }
                            }
                        }
                    }
                }
            }
            a = read64(bytes, p + remaining - 16) ^ remaining;
            b = read64(bytes, p + remaining - 8);
        }
        a ^= S1;
        b ^= seed;
        long low = a * b;
        long high = unsignedMultiplyHigh(a, b);
        long hash = mix(low ^ S7, high ^ S1 ^ remaining);
        return hash == 0 ? 1 : hash;
    }

    private static long unsignedMultiplyHigh(long a, long b) {
        return Math.multiplyHigh(a, b) + ((a >> 63) & b) + ((b >> 63) & a);
    }

    private static long mix(long a, long b) {
        return (a * b) ^ unsignedMultiplyHigh(a, b);
    }

    private static long read32(byte[] bytes, int p) {
        return (bytes[p] & 0xffL) | ((bytes[p + 1] & 0xffL) << 8)
                | ((bytes[p + 2] & 0xffL) << 16) | ((bytes[p + 3] & 0xffL) << 24);
    }

    private static long read64(byte[] bytes, int p) {
        return read32(bytes, p) | (read32(bytes, p + 4) << 32);
    }
}
