package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.vision.MirrorSample;
import org.firstinspires.ftc.teamcode.vision.MirrorSource;

/** A mirror camera the test controls: set {@link #online} and {@link #sample} directly. */
public final class FakeMirrorSource implements MirrorSource {

    public boolean online;
    public MirrorSample sample;
    public boolean closed;

    @Override public MirrorSample latest() { return sample; }
    @Override public boolean online() { return online; }
    @Override public void close() { closed = true; }
}
