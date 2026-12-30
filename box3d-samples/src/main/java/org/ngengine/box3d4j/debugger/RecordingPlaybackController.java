package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrameCount;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetInfo;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Recording_GetSize;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;

import org.ngengine.box3d4j.b3RecPlayer;
import org.ngengine.box3d4j.b3RecPlayerInfo;
import org.ngengine.box3d4j.b3Recording;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Owns debugger capture and replay resources independently from the live sample scene.
 */
final class RecordingPlaybackController implements AutoCloseable {
    private static final int INITIAL_RECORDING_CAPACITY = 1024 * 1024;

    private b3Recording recording;
    private b3RecPlayer player;
    private b3WorldId captureWorld = new b3WorldId();
    private boolean capturing;

    boolean isCapturing() {
        return capturing;
    }

    boolean isPlayingBack() {
        return player != null;
    }

    boolean hasRecording() {
        return recording != null && !capturing && b3Recording_GetSize(recording) > 0;
    }

    int recordingSize() {
        return recording == null ? 0 : b3Recording_GetSize(recording);
    }

    void startCapture(b3WorldId worldId) {
        if (!b3World_IsValid(worldId)) {
            return;
        }
        clear(worldId);
        recording = b3CreateRecording(INITIAL_RECORDING_CAPACITY);
        captureWorld = copy(worldId);
        b3World_StartRecording(worldId, recording);
        capturing = true;
    }

    void stopCapture() {
        if (!capturing) {
            return;
        }
        if (b3World_IsValid(captureWorld)) {
            b3World_StopRecording(captureWorld);
        }
        capturing = false;
        captureWorld = new b3WorldId();
    }

    boolean enterPlayback(int workerCount) {
        stopCapture();
        destroyPlayer();
        if (!hasRecording()) {
            return false;
        }
        byte[] data = b3Recording_GetData(recording);
        player = b3RecPlayer_Create(data, data.length, workerCount);
        return player != null;
    }

    void leavePlayback() {
        destroyPlayer();
    }

    boolean stepFrame() {
        return player != null && b3RecPlayer_StepFrame(player);
    }

    void seekFrame(int frame) {
        if (player == null) {
            return;
        }
        b3RecPlayer_SeekFrame(player, Math.max(0, Math.min(frame, frameCount())));
    }

    b3WorldId worldId() {
        return player == null ? new b3WorldId() : b3RecPlayer_GetWorldId(player);
    }

    int frame() {
        return player == null ? 0 : b3RecPlayer_GetFrame(player);
    }

    int frameCount() {
        return player == null ? 0 : b3RecPlayer_GetFrameCount(player);
    }

    boolean isAtEnd() {
        return player == null || frame() >= frameCount() || b3RecPlayer_IsAtEnd(player);
    }

    boolean hasDiverged() {
        return player != null && b3RecPlayer_HasDiverged(player);
    }

    b3RecPlayerInfo info() {
        return player == null ? new b3RecPlayerInfo() : b3RecPlayer_GetInfo(player);
    }

    void clear(b3WorldId liveWorld) {
        if (capturing) {
            if (b3World_IsValid(captureWorld)) {
                b3World_StopRecording(captureWorld);
            } else if (b3World_IsValid(liveWorld)) {
                b3World_StopRecording(liveWorld);
            }
        }
        capturing = false;
        captureWorld = new b3WorldId();
        destroyPlayer();
        if (recording != null) {
            b3DestroyRecording(recording);
            recording = null;
        }
    }

    @Override
    public void close() {
        clear(new b3WorldId());
    }

    private void destroyPlayer() {
        if (player != null) {
            b3RecPlayer_Destroy(player);
            player = null;
        }
    }

    private static b3WorldId copy(b3WorldId id) {
        return new b3WorldId(id.index1, id.generation);
    }
}
