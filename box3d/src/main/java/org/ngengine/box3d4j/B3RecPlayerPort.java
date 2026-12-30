package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.ngengine.box3d4j.B3.B3_MAX_WORKERS;
import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3ClampInt;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3MakeAABB;
import static org.ngengine.box3d4j.B3.b3MaxInt;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Shape_GetAABB;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;
import static org.ngengine.box3d4j.B3.b3_colorLightGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightSkyBlue;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_colorMagenta;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorPlum;
import static org.ngengine.box3d4j.B3.b3_colorSkyBlue;
import static org.ngengine.box3d4j.B3.b3_colorTan;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_colorYellowGreen;
import static org.ngengine.box3d4j.B3.b3_recQueryCastMover;
import static org.ngengine.box3d4j.B3.b3_recQueryCastRay;
import static org.ngengine.box3d4j.B3.b3_recQueryCastRayClosest;
import static org.ngengine.box3d4j.B3.b3_recQueryCastShape;
import static org.ngengine.box3d4j.B3.b3_recQueryCollideMover;
import static org.ngengine.box3d4j.B3.b3_recQueryOverlapAABB;
import static org.ngengine.box3d4j.B3.b3_recQueryOverlapShape;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;

/**
 * Incremental replay state layered over the shared recording dispatcher.
 */
final class B3RecPlayerPort {
    private B3RecPlayerPort() {
    }

    static final class QueryTag {
        final long id;
        final String name;

        QueryTag(long id, String name) {
            this.id = id;
            this.name = name;
        }
    }

    static final class Keyframe {
        final byte[] image;
        final int frame;
        final int cursor;
        final int divergeFrame;
        final boolean diverged;
        final ArrayList<b3BodyId> bodyIds;
        final long byteCount;

        Keyframe(byte[] image, int frame, int cursor,
                int divergeFrame, boolean diverged, ArrayList<b3BodyId> bodyIds) {
            this.image = image;
            this.frame = frame;
            this.cursor = cursor;
            this.divergeFrame = divergeFrame;
            this.diverged = diverged;
            this.bodyIds = bodyIds;
            this.byteCount = image.length + 8L * bodyIds.size();
        }
    }

    static b3RecPlayer create(byte[] data, int size, int workerCount) {
        int clampedWorkers = b3ClampInt(workerCount, 1, B3_MAX_WORKERS);
        B3RecordingPort.ReplaySession session = B3RecordingPort.createReplaySession(
                data, size, clampedWorkers, null, null, null);
        if (session == null) {
            return null;
        }
        b3RecPlayer player = new b3RecPlayer(session.data, size, clampedWorkers, session);
        player.keyframeRegistry = B3RecordingPort.createKeyframeRegistry(session);
        player.lengthScale = session.lengthScale;
        scan(player);
        seedBodyIds(player);
        loadQueryTags(player);
        return player;
    }

    static void destroy(b3RecPlayer player) {
        if (player == null || player.destroyed) {
            return;
        }
        B3RecordingPort.destroyReplaySession(player.session);
        player.session = null;
        player.destroyed = true;
        player.bodyIds.clear();
        player.bodyOrdinals.clear();
        player.frameQueries.clear();
        player.frameQueryHits.clear();
        player.frameQueryData.clear();
        player.queryTags.clear();
        clearKeyframes(player);
        b3DestroyRecording(player.keyframeRegistry);
        player.keyframeRegistry = null;
    }

    static boolean stepFrame(b3RecPlayer player) {
        requireLive(player);
        if (player.atEnd) {
            return false;
        }
        player.atPreStep = false;
        player.frameQueries.clear();
        player.frameQueryHits.clear();
        player.frameQueryData.clear();
        boolean stepped = false;
        B3RecordingPort.ReplaySession session = player.session;
        while (true) {
            if (!session.reader.ok || session.reader.cursor >= session.registryEnd) {
                player.atEnd = true;
                return stepped;
            }
            int nextOpcode = session.data[session.reader.cursor] & 0xff;
            if (stepped && nextOpcode != 0xF1) {
                if (player.frame > player.lastKeyframeFrame
                        && player.frame % player.keyframeInterval == 0) {
                    captureKeyframe(player);
                }
                return true;
            }

            int recordStart = session.reader.cursor;
            if (recordStart + 4 > session.registryEnd) {
                player.atEnd = true;
                return stepped;
            }
            int payloadSize = u24(session.data, recordStart + 1);
            int payloadStart = recordStart + 4;
            int payloadEnd = payloadStart + payloadSize;
            if (payloadEnd > session.registryEnd) {
                player.atEnd = true;
                return stepped;
            }

            b3BodyId destroyedBody = null;
            long destroyedHandle = 0;
            if (nextOpcode == 0x11 && payloadSize >= 8) {
                destroyedHandle = u64(session.data, payloadStart);
                destroyedBody = session.bodies.get(handleKey(destroyedHandle));
            }
            ParsedQuery query = nextOpcode >= 0xE8 && nextOpcode <= 0xEE
                    ? parseQuery(player, nextOpcode, payloadStart, payloadEnd)
                    : null;

            if (!B3RecordingPort.dispatchReplayOne(session)) {
                player.atEnd = true;
                return stepped;
            }

            if (nextOpcode == 0x10 && payloadSize >= 8) {
                long stored = u64(session.data, payloadEnd - 8);
                b3BodyId actual = session.bodies.get(handleKey(stored));
                if (actual != null) {
                    trackBodyCreate(player, stored, actual);
                }
            } else if (nextOpcode == 0x11 && destroyedBody != null) {
                trackBodyDestroy(player, destroyedHandle, destroyedBody);
            } else if (nextOpcode == 0xEF && payloadSize >= 8) {
                player.pendingQueryKey = u64(session.data, payloadStart);
            } else if (query != null) {
                query.info.key = player.pendingQueryKey;
                QueryTag tag = player.queryTags.get(player.pendingQueryKey);
                if (tag != null) {
                    query.info.id = tag.id;
                    query.info.name = tag.name == null || tag.name.isEmpty() ? null : tag.name;
                }
                player.pendingQueryKey = 0;
                query.info.hitCount = query.hits.size();
                player.frameQueries.add(query.info);
                player.frameQueryHits.add(query.hits);
                player.frameQueryData.add(query);
            }

            if (nextOpcode == 0x80) {
                player.frame += 1;
                stepped = true;
            } else if (nextOpcode == 0xF1 && player.divergeFrame < 0 && session.diverged) {
                player.divergeFrame = player.frame;
            } else if (nextOpcode == 0x01) {
                player.atEnd = true;
                return stepped;
            }
        }
    }

    static void subStepFrame(b3RecPlayer player) {
        requireLive(player);
        if (player.atEnd) {
            return;
        }
        if (!player.atPreStep) {
            player.frameQueries.clear();
            player.frameQueryHits.clear();
            player.frameQueryData.clear();
        }
        boolean stepped = false;
        boolean haveCreateBody = false;
        B3RecordingPort.ReplaySession session = player.session;
        while (true) {
            if (!session.reader.ok || session.reader.cursor >= session.registryEnd) {
                player.atEnd = true;
                player.atPreStep = false;
                return;
            }
            int nextOpcode = session.data[session.reader.cursor] & 0xff;
            if (stepped && nextOpcode != 0xF1) {
                if (player.frame > player.lastKeyframeFrame
                        && player.frame % player.keyframeInterval == 0) {
                    captureKeyframe(player);
                }
                return;
            }
            if (!player.atPreStep && haveCreateBody && nextOpcode == 0x80) {
                player.atPreStep = true;
                return;
            }

            int recordStart = session.reader.cursor;
            if (recordStart + 4 > session.registryEnd) {
                player.atEnd = true;
                player.atPreStep = false;
                return;
            }
            int payloadSize = u24(session.data, recordStart + 1);
            int payloadStart = recordStart + 4;
            int payloadEnd = payloadStart + payloadSize;
            if (payloadEnd > session.registryEnd) {
                player.atEnd = true;
                player.atPreStep = false;
                return;
            }

            b3BodyId destroyedBody = null;
            long destroyedHandle = 0;
            if (nextOpcode == 0x11 && payloadSize >= 8) {
                destroyedHandle = u64(session.data, payloadStart);
                destroyedBody = session.bodies.get(handleKey(destroyedHandle));
            }
            ParsedQuery query = nextOpcode >= 0xE8 && nextOpcode <= 0xEE
                    ? parseQuery(player, nextOpcode, payloadStart, payloadEnd)
                    : null;

            if (!B3RecordingPort.dispatchReplayOne(session)) {
                player.atEnd = true;
                player.atPreStep = false;
                return;
            }

            if (nextOpcode == 0x10 && payloadSize >= 8) {
                long stored = u64(session.data, payloadEnd - 8);
                b3BodyId actual = session.bodies.get(handleKey(stored));
                if (actual != null) {
                    trackBodyCreate(player, stored, actual);
                }
                haveCreateBody = true;
            } else if (nextOpcode == 0x11 && destroyedBody != null) {
                trackBodyDestroy(player, destroyedHandle, destroyedBody);
            } else if (nextOpcode == 0xEF && payloadSize >= 8) {
                player.pendingQueryKey = u64(session.data, payloadStart);
            } else if (query != null) {
                query.info.key = player.pendingQueryKey;
                QueryTag tag = player.queryTags.get(player.pendingQueryKey);
                if (tag != null) {
                    query.info.id = tag.id;
                    query.info.name = tag.name == null || tag.name.isEmpty() ? null : tag.name;
                }
                player.pendingQueryKey = 0;
                query.info.hitCount = query.hits.size();
                player.frameQueries.add(query.info);
                player.frameQueryHits.add(query.hits);
                player.frameQueryData.add(query);
            }

            if (nextOpcode == 0x80) {
                player.atPreStep = false;
                player.frame += 1;
                stepped = true;
            } else if (nextOpcode == 0xF1 && player.divergeFrame < 0 && session.diverged) {
                player.divergeFrame = player.frame;
            } else if (nextOpcode == 0x01) {
                player.atEnd = true;
                player.atPreStep = false;
                return;
            }
        }
    }

    static void restart(b3RecPlayer player) {
        if (player == null || player.destroyed) {
            return;
        }
        if (!B3RecordingPort.restartReplaySession(player.session, player.workerCount,
                player.createDebugShape, player.destroyDebugShape, player.debugShapeContext)) {
            player.atEnd = true;
            return;
        }
        player.frame = 0;
        player.atEnd = false;
        player.atPreStep = false;
        player.divergeFrame = -1;
        player.pendingQueryKey = 0;
        player.bodyIds.clear();
        player.bodyOrdinals.clear();
        player.frameQueries.clear();
        player.frameQueryHits.clear();
        player.frameQueryData.clear();
        seedBodyIds(player);
    }

    static void seekFrame(b3RecPlayer player, int targetFrame) {
        if (player == null || player.destroyed) {
            return;
        }
        player.atPreStep = false;
        int target = b3MaxInt(0, targetFrame);
        Keyframe best = null;
        for (Keyframe keyframe : player.keyframes) {
            if (keyframe.frame < target && (best == null || keyframe.frame > best.frame)) {
                best = keyframe;
            }
        }
        if (target < player.frame) {
            if (best == null || !restoreKeyframe(player, best)) {
                restart(player);
            }
        } else if (best != null && best.frame > player.frame) {
            if (!restoreKeyframe(player, best)) {
                restart(player);
            }
        }
        while (player.frame < target && stepFrame(player)) {
        }
    }

    static void setKeyframePolicy(b3RecPlayer player, long budgetBytes, int minIntervalFrames) {
        if (player == null || player.destroyed) {
            return;
        }
        if (budgetBytes > 0) {
            player.keyframeBudget = budgetBytes;
        }
        if (minIntervalFrames > 0) {
            player.keyframeMinInterval = minIntervalFrames;
        }
        clearKeyframes(player);
        player.keyframeInterval = player.keyframeMinInterval;
        player.lastKeyframeFrame = 0;
    }

    static long getKeyframeBudget(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.keyframeBudget;
    }

    static int getKeyframeMinInterval(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.keyframeMinInterval;
    }

    static int getKeyframeInterval(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.keyframeInterval;
    }

    static long getKeyframeBytes(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.keyframeBytes;
    }

    static void setDebugShapeCallbacks(b3RecPlayer player,
            b3CreateDebugShapeCallback createDebugShape,
            b3DestroyDebugShapeCallback destroyDebugShape,
            Object context) {
        if (player == null || player.destroyed) {
            return;
        }
        player.createDebugShape = createDebugShape;
        player.destroyDebugShape = destroyDebugShape;
        player.debugShapeContext = context;
        restart(player);
    }

    static b3WorldId getWorldId(b3RecPlayer player) {
        if (player == null || player.destroyed || player.session == null) {
            return new b3WorldId();
        }
        b3WorldId id = player.session.worldId;
        return new b3WorldId(id.index1, id.generation);
    }

    static int getFrame(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.frame;
    }

    static int getFrameCount(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.frameCount;
    }

    static boolean isAtEnd(b3RecPlayer player) {
        return player == null || player.destroyed || player.atEnd;
    }

    static boolean isAtPreStep(b3RecPlayer player) {
        return player != null && !player.destroyed && player.atPreStep;
    }

    static boolean hasDiverged(b3RecPlayer player) {
        return player != null && !player.destroyed && player.session != null && player.session.diverged;
    }

    static int getDivergeFrame(b3RecPlayer player) {
        return player == null || player.destroyed ? -1 : player.divergeFrame;
    }

    static b3RecPlayerInfo getInfo(b3RecPlayer player) {
        b3RecPlayerInfo info = new b3RecPlayerInfo();
        if (player == null || player.destroyed) {
            return info;
        }
        info.frameCount = player.frameCount;
        info.workerCount = player.workerCount;
        info.timeStep = player.recordedTimeStep;
        info.subStepCount = player.recordedSubStepCount;
        info.lengthScale = player.lengthScale;
        info.bounds = player.bounds.copy();
        return info;
    }

    static void setWorkerCount(b3RecPlayer player, int count) {
        if (player == null || player.destroyed) {
            return;
        }
        player.workerCount = b3ClampInt(count, 1, B3_MAX_WORKERS);
        if (b3World_IsValid(player.session.worldId)) {
            b3World_SetWorkerCount(player.session.worldId, player.workerCount);
        }
    }

    static int getBodyCount(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.bodyIds.size();
    }

    static b3BodyId getBodyId(b3RecPlayer player, int index) {
        if (player == null || player.destroyed || index < 0 || index >= player.bodyIds.size()) {
            return new b3BodyId();
        }
        b3BodyId id = player.bodyIds.get(index);
        return id == null ? new b3BodyId() : new b3BodyId(id.index1, id.world0, id.generation);
    }

    static int getFrameQueryCount(b3RecPlayer player) {
        return player == null || player.destroyed ? 0 : player.frameQueries.size();
    }

    static b3RecQueryInfo getFrameQuery(b3RecPlayer player, int index) {
        if (player == null || player.destroyed || index < 0 || index >= player.frameQueries.size()) {
            return new b3RecQueryInfo();
        }
        return copyQueryInfo(player.frameQueries.get(index));
    }

    static b3RecQueryHit getFrameQueryHit(b3RecPlayer player, int queryIndex, int hitIndex) {
        if (player == null || player.destroyed || queryIndex < 0
                || queryIndex >= player.frameQueryHits.size()) {
            return new b3RecQueryHit();
        }
        ArrayList<b3RecQueryHit> hits = player.frameQueryHits.get(queryIndex);
        if (hitIndex < 0 || hitIndex >= hits.size()) {
            return new b3RecQueryHit();
        }
        return copyQueryHit(hits.get(hitIndex));
    }

    static void drawFrameQueries(b3RecPlayer player, b3DebugDraw draw, int queryIndex, int selectedIndex) {
        if (player == null || player.destroyed || draw == null) {
            return;
        }
        for (int qi = 0; qi < player.frameQueryData.size(); ++qi) {
            if (queryIndex >= 0 && qi != queryIndex) {
                continue;
            }
            ParsedQuery query = player.frameQueryData.get(qi);
            b3RecQueryInfo info = query.info;
            boolean selected = qi == selectedIndex;
            switch (info.type) {
                case b3_recQueryCastRay:
                case b3_recQueryCastRayClosest:
                    drawRayQuery(draw, query, selected);
                    break;
                case b3_recQueryCastShape:
                    drawShapeCastQuery(draw, query, selected);
                    break;
                case b3_recQueryCastMover:
                    drawMoverCastQuery(draw, query, selected);
                    break;
                case b3_recQueryCollideMover:
                    drawMoverCollisionQuery(draw, query, selected);
                    break;
                case b3_recQueryOverlapAABB:
                    if (draw.DrawBoundsFcn != null) {
                        draw.DrawBoundsFcn.invoke(info.aabb.copy(),
                                selectedColor(selected, b3_colorLimeGreen), draw.context);
                    }
                    drawHitBounds(draw, query, selectedColor(selected, b3_colorMagenta));
                    break;
                case b3_recQueryOverlapShape:
                    drawProxy(draw, info.origin, query, selectedColor(selected, b3_colorLimeGreen));
                    drawHitBounds(draw, query, selectedColor(selected, b3_colorMagenta));
                    break;
                default:
                    break;
            }
            if (selected && info.key != 0 && draw.DrawStringFcn != null) {
                drawQueryLabel(draw, query);
            }
        }
    }

    private static int selectedColor(boolean selected, int color) {
        return selected ? b3_colorPlum : color;
    }

    private static void drawHitBounds(b3DebugDraw draw, ParsedQuery query, int color) {
        if (draw.DrawBoundsFcn == null) {
            return;
        }
        for (b3RecQueryHit hit : query.hits) {
            if (b3Shape_IsValid(hit.shape)) {
                draw.DrawBoundsFcn.invoke(b3Shape_GetAABB(hit.shape), color, draw.context);
            }
        }
    }

    private static void drawProxy(b3DebugDraw draw, b3Pos base, ParsedQuery query, int color) {
        Proxy proxy = query.proxy;
        if (proxy == null) {
            return;
        }
        if (proxy.points.length == 1) {
            b3Pos point = b3OffsetPos(base, proxy.points[0]);
            if (proxy.radius > 0.0f) {
                if (draw.DrawSphereFcn != null) {
                    draw.DrawSphereFcn.invoke(point, proxy.radius, color, 0.5f, draw.context);
                }
            } else if (draw.DrawPointFcn != null) {
                draw.DrawPointFcn.invoke(point, 10.0f, color, draw.context);
            }
        } else if (proxy.points.length == 2 && proxy.radius > 0.0f) {
            if (draw.DrawCapsuleFcn != null) {
                draw.DrawCapsuleFcn.invoke(b3OffsetPos(base, proxy.points[0]),
                        b3OffsetPos(base, proxy.points[1]),
                        proxy.radius, color, 0.5f, draw.context);
            }
        } else if (proxy.points.length >= 2 && draw.DrawPointFcn != null) {
            for (b3Vec3 point : proxy.points) {
                draw.DrawPointFcn.invoke(b3OffsetPos(base, point), 6.0f, color, draw.context);
            }
        }
    }

    private static void drawRayQuery(b3DebugDraw draw, ParsedQuery query, boolean selected) {
        int rayColor = selectedColor(selected, b3_colorYellow);
        b3Pos end = b3OffsetPos(query.info.origin, query.info.translation);
        if (draw.DrawSegmentFcn != null) {
            draw.DrawSegmentFcn.invoke(query.info.origin, end, rayColor, draw.context);
        }
        for (b3RecQueryHit hit : query.hits) {
            if (draw.DrawPointFcn != null) {
                draw.DrawPointFcn.invoke(hit.point, 4.0f, rayColor, draw.context);
            }
            if (draw.DrawSegmentFcn != null) {
                draw.DrawSegmentFcn.invoke(hit.point, b3OffsetPos(hit.point, b3MulSV(0.2f, hit.normal)),
                        selectedColor(selected, b3_colorYellowGreen), draw.context);
            }
        }
    }

    private static void drawShapeCastQuery(b3DebugDraw draw, ParsedQuery query, boolean selected) {
        if (draw.DrawSegmentFcn != null) {
            draw.DrawSegmentFcn.invoke(query.info.origin,
                    b3OffsetPos(query.info.origin, query.info.translation),
                    selectedColor(selected, b3_colorSkyBlue), draw.context);
        }
        drawProxy(draw, query.info.origin, query, selectedColor(selected, b3_colorLightGreen));
        for (b3RecQueryHit hit : query.hits) {
            if (draw.DrawPointFcn != null) {
                draw.DrawPointFcn.invoke(hit.point, 4.0f, selectedColor(selected, b3_colorSkyBlue),
                        draw.context);
            }
            if (draw.DrawSegmentFcn != null) {
                draw.DrawSegmentFcn.invoke(hit.point, b3OffsetPos(hit.point, b3MulSV(0.2f, hit.normal)),
                        selectedColor(selected, b3_colorLightSkyBlue), draw.context);
            }
            b3Pos position = b3OffsetPos(query.info.origin, b3MulSV(hit.fraction, query.info.translation));
            drawProxy(draw, position, query, selectedColor(selected, b3_colorSkyBlue));
        }
    }

    private static void drawMoverCastQuery(b3DebugDraw draw, ParsedQuery query, boolean selected) {
        if (query.mover == null || draw.DrawCapsuleFcn == null) {
            return;
        }
        b3Pos c1 = b3OffsetPos(query.info.origin, query.mover.center1);
        b3Pos c2 = b3OffsetPos(query.info.origin, query.mover.center2);
        int color = b3_colorLightSkyBlue;
        draw.DrawCapsuleFcn.invoke(c1, c2, query.mover.radius, selectedColor(selected, color), 0.6f,
                draw.context);
        if (query.castFraction > 0.01f) {
            b3Vec3 delta = b3MulSV(query.castFraction, query.info.translation);
            draw.DrawCapsuleFcn.invoke(b3OffsetPos(c1, delta), b3OffsetPos(c2, delta), query.mover.radius,
                    color, 0.3f, draw.context);
        }
    }

    private static void drawMoverCollisionQuery(b3DebugDraw draw, ParsedQuery query, boolean selected) {
        if (query.mover == null) {
            return;
        }
        b3Pos c1 = b3OffsetPos(query.info.origin, query.mover.center1);
        b3Pos c2 = b3OffsetPos(query.info.origin, query.mover.center2);
        if (draw.DrawCapsuleFcn != null) {
            draw.DrawCapsuleFcn.invoke(c1, c2, query.mover.radius, selectedColor(selected, b3_colorTan), 0.6f,
                    draw.context);
        }
        if (draw.DrawSegmentFcn != null) {
            for (b3RecQueryHit hit : query.hits) {
                b3Pos point = b3OffsetPos(query.info.origin, b3ToVec3(hit.point));
                draw.DrawSegmentFcn.invoke(point, b3OffsetPos(point, b3MulSV(0.2f, hit.normal)),
                        selectedColor(selected, b3_colorOrange), draw.context);
            }
        }
    }

    private static void drawQueryLabel(b3DebugDraw draw, ParsedQuery query) {
        b3RecQueryInfo info = query.info;
        String id = Long.toUnsignedString(info.id);
        String label = info.name != null && !info.name.isEmpty()
                ? (info.id != 0 ? info.name + " (" + id + ")" : info.name)
                : "#" + id;
        b3Pos labelPosition = info.origin;
        if (info.type == b3_recQueryOverlapAABB) {
            labelPosition = new b3Pos(b3AABB_Center(info.aabb));
        } else if ((info.type == b3_recQueryCastMover || info.type == b3_recQueryCollideMover)
                && query.mover != null) {
            b3Pos c1 = b3OffsetPos(info.origin, query.mover.center1);
            b3Pos c2 = b3OffsetPos(info.origin, query.mover.center2);
            b3Vec3 direction = b3Normalize(b3SubPos(c2, c1));
            labelPosition = b3OffsetPos(c2, b3MulSV(1.25f * query.mover.radius, direction));
        }
        draw.DrawStringFcn.invoke(labelPosition, label, b3_colorWhite, draw.context);
    }

    private static void scan(b3RecPlayer player) {
        byte[] data = player.session.data;
        int cursor = player.session.headerEnd;
        boolean gotStep = false;
        while (cursor + 4 <= player.session.registryEnd) {
            int opcode = data[cursor] & 0xff;
            int payloadSize = u24(data, cursor + 1);
            int payloadStart = cursor + 4;
            int payloadEnd = payloadStart + payloadSize;
            if (payloadEnd > player.session.registryEnd) {
                break;
            }
            if (opcode == 0x80) {
                player.frameCount += 1;
                if (!gotStep && payloadSize >= 12) {
                    player.recordedTimeStep = f32(data, payloadStart + 4);
                    player.recordedSubStepCount = i32(data, payloadStart + 8);
                    gotStep = true;
                }
            } else if (opcode == 0xF2 && payloadSize >= 24) {
                player.bounds = new b3AABB(vec3(data, payloadStart), vec3(data, payloadStart + 12));
            }
            cursor = payloadEnd;
        }
    }

    private static void captureKeyframe(b3RecPlayer player) {
        int registryCount = player.keyframeRegistry.registryBytes.size();
        byte[] image = B3WorldPort.getRecordingSnapshotForTest(
                player.session.worldId, player.keyframeRegistry);
        if (player.keyframeRegistry.registryBytes.size() != registryCount) {
            throw new IllegalStateException("keyframe geometry registry grew during capture");
        }
        ArrayList<b3BodyId> bodies = new ArrayList<>(player.bodyIds.size());
        for (b3BodyId id : player.bodyIds) {
            bodies.add(id == null ? null : new b3BodyId(id.index1, id.world0, id.generation));
        }
        Keyframe keyframe = new Keyframe(image, player.frame, player.session.reader.cursor,
                player.divergeFrame, player.session.diverged, bodies);
        while (!player.keyframes.isEmpty()
                && player.keyframeBytes + keyframe.byteCount > player.keyframeBudget) {
            player.keyframeInterval *= 2;
            boolean progress = false;
            for (int i = player.keyframes.size() - 1; i >= 0; --i) {
                Keyframe old = player.keyframes.get(i);
                if (old.frame % player.keyframeInterval != 0) {
                    player.keyframes.remove(i);
                    player.keyframeBytes -= old.byteCount;
                    progress = true;
                }
            }
            if (!progress) {
                break;
            }
        }
        player.keyframes.add(keyframe);
        player.keyframeBytes += keyframe.byteCount;
        player.lastKeyframeFrame = player.frame;
    }

    private static boolean restoreKeyframe(b3RecPlayer player, Keyframe keyframe) {
        if (!B3RecordingPort.restoreReplayKeyframe(player.session, keyframe.image,
                keyframe.cursor, keyframe.diverged, player.workerCount,
                player.createDebugShape, player.destroyDebugShape, player.debugShapeContext)) {
            player.atEnd = true;
            return false;
        }
        player.frame = keyframe.frame;
        player.divergeFrame = keyframe.divergeFrame;
        player.atEnd = false;
        player.atPreStep = false;
        player.pendingQueryKey = 0;
        player.frameQueries.clear();
        player.frameQueryHits.clear();
        player.frameQueryData.clear();
        player.bodyIds.clear();
        player.bodyOrdinals.clear();
        for (b3BodyId id : keyframe.bodyIds) {
            b3BodyId copy = id == null ? null
                    : new b3BodyId(id.index1, player.session.worldId.index1 - 1, id.generation);
            player.bodyIds.add(copy);
            if (copy != null) {
                player.bodyOrdinals.put(handleKey(storedHandle(copy)), player.bodyIds.size() - 1);
            }
        }
        return true;
    }

    private static void clearKeyframes(b3RecPlayer player) {
        player.keyframes.clear();
        player.keyframeBytes = 0;
    }

    private static void seedBodyIds(b3RecPlayer player) {
        ArrayList<b3BodyId> ids = new ArrayList<>(player.session.bodies.values());
        ids.sort(Comparator.comparingInt((b3BodyId id) -> id.index1));
        HashSet<Integer> seen = new HashSet<>();
        for (b3BodyId id : ids) {
            if (seen.add(id.index1)) {
                trackBodyCreate(player, storedHandle(id), id);
            }
        }
    }

    private static void trackBodyCreate(b3RecPlayer player, long stored, b3BodyId id) {
        int ordinal = player.bodyIds.size();
        player.bodyIds.add(new b3BodyId(id.index1, id.world0, id.generation));
        player.bodyOrdinals.put(handleKey(stored), ordinal);
    }

    private static void trackBodyDestroy(b3RecPlayer player, long stored, b3BodyId id) {
        Integer ordinal = player.bodyOrdinals.remove(handleKey(stored));
        if (ordinal == null) {
            for (int i = 0; i < player.bodyIds.size(); ++i) {
                b3BodyId candidate = player.bodyIds.get(i);
                if (candidate != null && candidate.index1 == id.index1
                        && candidate.generation == id.generation) {
                    ordinal = i;
                    break;
                }
            }
        }
        if (ordinal != null) {
            player.bodyIds.set(ordinal, null);
        }
    }

    private static void loadQueryTags(b3RecPlayer player) {
        B3RecordingPort.WireReader r = new B3RecordingPort.WireReader(
                player.session.data, player.session.registryEnd, player.size);
        int geometryCount = r.i32();
        if (geometryCount < 0 || geometryCount > 100000) {
            return;
        }
        for (int i = 0; i < geometryCount; ++i) {
            r.u8();
            int byteCount = r.i32();
            if (byteCount < 0 || r.cursor + byteCount > r.limit) {
                return;
            }
            r.cursor += byteCount;
        }
        int tagCount = r.i32();
        if (tagCount < 0 || tagCount > 100000) {
            return;
        }
        for (int i = 0; i < tagCount; ++i) {
            long key = r.u64();
            long id = r.u64();
            String name = r.string();
            if (!r.ok) {
                return;
            }
            player.queryTags.putIfAbsent(key, new QueryTag(id, name));
        }
    }

    private static ParsedQuery parseQuery(b3RecPlayer player, int opcode, int start, int end) {
        B3RecordingPort.WireReader r = new B3RecordingPort.WireReader(player.session.data, start, end);
        r.u32();
        ParsedQuery parsed = new ParsedQuery();
        parsed.info.type = opcode - 0xE8;
        Proxy proxy = null;
        b3Capsule mover = null;
        if (opcode == 0xE8) {
            parsed.info.aabb = new b3AABB(r.vec3(), r.vec3());
        } else {
            parsed.info.origin = r.pos();
            if (opcode == 0xE9 || opcode == 0xEB) {
                proxy = readProxy(r);
            }
            if (opcode == 0xED || opcode == 0xEE) {
                mover = new b3Capsule(r.vec3(), r.vec3(), r.f32());
            }
            if (opcode == 0xEA || opcode == 0xEB || opcode == 0xEC || opcode == 0xED) {
                parsed.info.translation = r.vec3();
            }
        }
        parsed.proxy = proxy;
        parsed.mover = mover;
        parsed.info.filter.categoryBits = r.u64();
        parsed.info.filter.maskBits = r.u64();

        if (opcode == 0xE8 || opcode == 0xE9) {
            int count = checkedCount(r);
            for (int i = 0; i < count && r.ok; ++i) {
                b3RecQueryHit hit = new b3RecQueryHit();
                hit.shape = mapShape(player, r.u64());
                r.bool();
                parsed.hits.add(hit);
            }
        } else if (opcode == 0xEA || opcode == 0xEB) {
            int count = checkedCount(r);
            for (int i = 0; i < count && r.ok; ++i) {
                b3RecQueryHit hit = new b3RecQueryHit();
                hit.shape = mapShape(player, r.u64());
                hit.point = r.pos();
                hit.normal = r.vec3();
                hit.fraction = r.f32();
                r.u64();
                r.i32();
                r.i32();
                r.f32();
                parsed.hits.add(hit);
            }
        } else if (opcode == 0xEC) {
            b3RecQueryHit hit = new b3RecQueryHit();
            hit.shape = mapShape(player, r.u64());
            hit.point = r.pos();
            hit.normal = r.vec3();
            r.u64();
            hit.fraction = r.f32();
            r.i32();
            r.i32();
            if (r.bool()) {
                parsed.hits.add(hit);
            }
        } else if (opcode == 0xED) {
            int count = checkedCount(r);
            for (int i = 0; i < count && r.ok; ++i) {
                r.u64();
                r.bool();
            }
            parsed.castFraction = r.f32();
        } else if (opcode == 0xEE) {
            int shapeCount = checkedCount(r);
            for (int i = 0; i < shapeCount && r.ok; ++i) {
                b3ShapeId shape = mapShape(player, r.u64());
                int planeCount = checkedCount(r);
                for (int j = 0; j < planeCount && r.ok; ++j) {
                    b3RecQueryHit hit = new b3RecQueryHit();
                    hit.shape = new b3ShapeId(shape.index1, shape.world0, shape.generation);
                    hit.normal = r.vec3();
                    r.f32();
                    hit.point = new b3Pos(r.vec3());
                    r.i32();
                    r.i32();
                    r.i32();
                    parsed.hits.add(hit);
                }
                r.bool();
            }
        }
        if (!r.ok) {
            return null;
        }
        if (opcode != 0xE8) {
            parsed.info.aabb = computeBounds(parsed.info.origin, parsed.info.translation, proxy, mover);
        }
        return parsed;
    }

    private static b3AABB computeBounds(b3Pos origin, b3Vec3 translation, Proxy proxy, b3Capsule mover) {
        b3Vec3[] local;
        float radius;
        if (mover != null) {
            local = new b3Vec3[] { mover.center1, mover.center2 };
            radius = mover.radius;
        } else if (proxy != null && proxy.points.length > 0) {
            local = proxy.points;
            radius = proxy.radius;
        } else {
            local = new b3Vec3[] { new b3Vec3() };
            radius = 0.0f;
        }
        b3Vec3[] world = new b3Vec3[2 * local.length];
        b3Pos end = b3OffsetPos(origin, translation);
        for (int i = 0; i < local.length; ++i) {
            world[2 * i] = b3ToVec3(b3OffsetPos(origin, local[i]));
            world[2 * i + 1] = b3ToVec3(b3OffsetPos(end, local[i]));
        }
        return b3MakeAABB(world, world.length, radius);
    }

    private static Proxy readProxy(B3RecordingPort.WireReader r) {
        int count = checkedCount(r);
        if (count > B3_MAX_SHAPE_CAST_POINTS) {
            r.ok = false;
            return new Proxy();
        }
        Proxy proxy = new Proxy();
        proxy.points = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            proxy.points[i] = r.vec3();
        }
        proxy.radius = r.f32();
        return proxy;
    }

    private static int checkedCount(B3RecordingPort.WireReader r) {
        int count = r.i32();
        if (count < 0 || count > 100000) {
            r.ok = false;
            return 0;
        }
        return count;
    }

    private static b3ShapeId mapShape(b3RecPlayer player, long stored) {
        b3ShapeId id = player.session.shapes.get(handleKey(stored));
        return id == null ? new b3ShapeId() : new b3ShapeId(id.index1, id.world0, id.generation);
    }

    private static b3RecQueryInfo copyQueryInfo(b3RecQueryInfo source) {
        b3RecQueryInfo result = new b3RecQueryInfo();
        result.type = source.type;
        result.filter.categoryBits = source.filter.categoryBits;
        result.filter.maskBits = source.filter.maskBits;
        result.aabb = source.aabb.copy();
        result.origin = source.origin.copy();
        result.translation = source.translation.copy();
        result.hitCount = source.hitCount;
        result.key = source.key;
        result.id = source.id;
        result.name = source.name;
        return result;
    }

    private static b3RecQueryHit copyQueryHit(b3RecQueryHit source) {
        b3RecQueryHit result = new b3RecQueryHit();
        result.shape = new b3ShapeId(source.shape.index1, source.shape.world0, source.shape.generation);
        result.point = source.point.copy();
        result.normal = source.normal.copy();
        result.fraction = source.fraction;
        return result;
    }

    private static void requireLive(b3RecPlayer player) {
        if (player == null || player.destroyed || player.session == null) {
            throw new IllegalStateException("recording player is null or destroyed");
        }
    }

    private static int u24(byte[] data, int offset) {
        return (data[offset] & 0xff) | (data[offset + 1] & 0xff) << 8 | (data[offset + 2] & 0xff) << 16;
    }

    private static int i32(byte[] data, int offset) {
        return (data[offset] & 0xff) | (data[offset + 1] & 0xff) << 8
                | (data[offset + 2] & 0xff) << 16 | data[offset + 3] << 24;
    }

    private static long u64(byte[] data, int offset) {
        return (i32(data, offset) & 0xffffffffL) | (long) i32(data, offset + 4) << 32;
    }

    private static float f32(byte[] data, int offset) {
        return Float.intBitsToFloat(i32(data, offset));
    }

    private static b3Vec3 vec3(byte[] data, int offset) {
        return new b3Vec3(f32(data, offset), f32(data, offset + 4), f32(data, offset + 8));
    }

    private static long handleKey(long value) {
        return value & 0xffffffff0000ffffL;
    }

    private static long storedHandle(b3BodyId id) {
        return (long) id.index1 << 32 | id.generation & 0xffffL;
    }

    private static final class Proxy {
        b3Vec3[] points = new b3Vec3[0];
        float radius;
    }

    static final class ParsedQuery {
        final b3RecQueryInfo info = new b3RecQueryInfo();
        final ArrayList<b3RecQueryHit> hits = new ArrayList<>();
        Proxy proxy;
        b3Capsule mover;
        float castFraction;
    }
}
