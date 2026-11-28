package org.firstinspires.ftc.teamcode.vision;

/**
 * Where {@link org.firstinspires.ftc.teamcode.subsystems.Mirror} gets its samples: the
 * Limelight running the mirror pipeline ({@link LimelightMirrorSource}), a fake in tests, or
 * {@link #NONE}. The mirror camera's counterpart of {@link VisionSource}.
 *
 * <p>Both methods are called on the control thread every cycle, so they must not block.
 */
public interface MirrorSource {

    /** The newest result, or {@code null} if there has never been one. Never blocks. */
    MirrorSample latest();

    /** The camera has answered recently. Never blocks. */
    boolean online();

    /** OpMode exit. */
    default void close() {}

    /** No mirror camera: always offline. */
    MirrorSource NONE = new MirrorSource() {
        @Override public MirrorSample latest() { return null; }
        @Override public boolean online() { return false; }
    };
}
