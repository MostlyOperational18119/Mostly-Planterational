package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The Limelight 3A running the mirror pipeline ({@code limelight/mirror_pipeline.py}) behind
 * {@link MirrorSource}. Used only when {@link LimelightSource#ROLE} is {@code MIRROR}.
 *
 * <p>Per-cycle calls are the two CLAUDE.md allows on the control thread:
 * {@code getLatestResult()} and {@code isConnected()}. {@code pipelineSwitch} and
 * {@code start} block, so they are in {@link #fromHardwareMap}, at init.
 * {@code updatePythonInputs} (sending llrobot) is a blocking POST and is not used: the script
 * runs on its own constants.
 */
public final class LimelightMirrorSource implements MirrorSource {

    /**
     * The mirror pipeline's index in the Limelight UI (a Python pipeline with the script pasted
     * in). <b>Placeholder</b>: set it to wherever the pipeline is saved.
     */
    public static int PIPELINE = 1;

    private final Limelight3A limelight;

    private LLResult lastResult;
    private MirrorSample lastSample;

    /** Init only. {@link MirrorSource#NONE} unless the Limelight's role is the mirror and it is configured. */
    public static MirrorSource fromHardwareMap(HardwareMap hardwareMap) {
        if (LimelightSource.ROLE != LimelightSource.Role.MIRROR) return MirrorSource.NONE;
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, LimelightSource.NAME);
        if (limelight == null) return MirrorSource.NONE;
        limelight.setPollRateHz(100);       // must precede start(); ignored once running
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
        return new LimelightMirrorSource(limelight);
    }

    private LimelightMirrorSource(Limelight3A limelight) {
        this.limelight = limelight;
    }

    @Override
    public MirrorSample latest() {
        LLResult result = limelight.getLatestResult();
        if (result == null) return null;
        // The driver replaces the result on every poll (≤100 Hz); convert each one once.
        if (result != lastResult) {
            lastResult = result;
            lastSample = new MirrorSample(result.getPythonOutput(), result.getControlHubTimeStamp(),
                    result.getCaptureLatency() + result.getTargetingLatency());
        }
        return lastSample;
    }

    @Override
    public boolean online() {
        return limelight.isConnected();
    }

    @Override
    public void close() {
        limelight.stop();
    }
}
