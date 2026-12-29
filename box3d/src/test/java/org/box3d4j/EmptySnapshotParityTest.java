package org.box3d4j;

import org.junit.jupiter.api.Test;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

final class EmptySnapshotParityTest {
    @Test void completeEmptyWorldSnapshotMatchesNativeByteForByte()throws Exception{
        Path root=new File(".").getCanonicalFile().toPath(),out=root.resolve("build/parity"),nativeFile=out.resolve("empty.snapshot"),exe=out.resolve("box3d_empty_snapshot_probe");Files.createDirectories(out);compile(root,exe);Process p=new ProcessBuilder(exe.toString(),nativeFile.toString()).directory(root.toFile()).redirectErrorStream(true).start();String summary=new String(p.getInputStream().readAllBytes(),StandardCharsets.UTF_8).trim();assertEquals(0,p.waitFor(),summary);b3WorldId world=b3CreateWorld(b3DefaultWorldDef());try{byte[]javaBytes=B3WorldPort.getEmptySnapshotForTest(world),nativeBytes=Files.readAllBytes(nativeFile);assertEquals(nativeBytes.length,javaBytes.length);assertArrayEquals(nativeBytes,javaBytes);}finally{b3DestroyWorld(world);}
    }
    private static void compile(Path root,Path exe)throws Exception{List<String>cmd=new ArrayList<>(Arrays.asList("clang","-std=c17","-O2","-ffp-contract=off","-DBOX3D_DISABLE_SIMD","-I"+root.resolve("vendor/box3d/include"),"-I"+root.resolve("vendor/box3d/src")));try(java.util.stream.Stream<Path>paths=Files.list(root.resolve("vendor/box3d/src"))){paths.filter(p->p.getFileName().toString().endsWith(".c")).sorted().map(Path::toString).forEach(cmd::add);}cmd.add(root.resolve("tools/parity/box3d_empty_snapshot_probe.c").toString());cmd.addAll(Arrays.asList("-pthread","-lm","-o",exe.toString()));Process p=new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();String text=new String(p.getInputStream().readAllBytes(),StandardCharsets.UTF_8);assertEquals(0,p.waitFor(),text);}
}
