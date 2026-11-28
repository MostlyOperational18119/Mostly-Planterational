package org.firstinspires.ftc.teamcode.vision;

/**
 * One Limelight result from the mirror pipeline, reduced to plain values: the Python output and
 * when its frame was captured. The mirror camera's counterpart of {@link VisionSample}, for the
 * same reason ({@code LLResult} can't exist in a unit test). Decoding is
 * {@link MirrorFrame#decode}'s job. No SDK imports.
 */
public final class MirrorSample {

    /** {@code LLResult.getPythonOutput()}, as received. Do not mutate. */
    public final double[] pythonOutput;

    /** {@code System.currentTimeMillis()} when the driver parsed the reply — wall clock. */
    public final long parsedAtMs;

    /** Capture + targeting latency on the camera, ms. */
    public final double pipelineLatencyMs;

    public MirrorSample(double[] pythonOutput, long parsedAtMs, double pipelineLatencyMs) {
        this.pythonOutput = pythonOutput;
        this.parsedAtMs = parsedAtMs;
        this.pipelineLatencyMs = pipelineLatencyMs;
    }

    /** When the shutter fired, in the wall-clock domain (architecture doc §7.4). */
    public long captureTimeMs() {
        return parsedAtMs - Math.round(pipelineLatencyMs);
    }
}
