package org.ngengine.box3d4j;

import java.util.ArrayList;
import java.util.HashMap;

/**
 * Opaque incremental recording player. Create through {@link B3#b3RecPlayer_Create}.
 */
public final class b3RecPlayer {
    B3RecordingPort.ReplaySession session;
    final byte[] data;
    final int size;
    int workerCount;
    int frame;
    int frameCount;
    float recordedTimeStep;
    int recordedSubStepCount;
    float lengthScale;
    b3AABB bounds = new b3AABB();
    boolean atEnd;
    boolean atPreStep;
    int divergeFrame = -1;
    boolean destroyed;
    long pendingQueryKey;
    b3CreateDebugShapeCallback createDebugShape;
    b3DestroyDebugShapeCallback destroyDebugShape;
    Object debugShapeContext;
    final ArrayList<b3BodyId> bodyIds = new ArrayList<>();
    final HashMap<Long, Integer> bodyOrdinals = new HashMap<>();
    final ArrayList<b3RecQueryInfo> frameQueries = new ArrayList<>();
    final ArrayList<ArrayList<b3RecQueryHit>> frameQueryHits = new ArrayList<>();
    final ArrayList<B3RecPlayerPort.ParsedQuery> frameQueryData = new ArrayList<>();
    final HashMap<Long, B3RecPlayerPort.QueryTag> queryTags = new HashMap<>();
    final ArrayList<B3RecPlayerPort.Keyframe> keyframes = new ArrayList<>();
    b3Recording keyframeRegistry;
    long keyframeBudget = 512L * 1024L * 1024L;
    long keyframeBytes;
    int keyframeMinInterval = 16;
    int keyframeInterval = 16;
    int lastKeyframeFrame;

    b3RecPlayer(byte[] data, int size, int workerCount, B3RecordingPort.ReplaySession session) {
        this.data = data;
        this.size = size;
        this.workerCount = workerCount;
        this.session = session;
    }
}
