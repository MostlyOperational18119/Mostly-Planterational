package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.routines.ShootingRoutines;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

// Keep the planner branch's tunings local to the simulator and its tests.
public final class PlannerTuning implements AutoCloseable {
    private final double feed = Transfer.FEED_POWER;
    private final double idle = Transfer.IDLE_POWER;
    private final double dwell = ShootingRoutines.FLOWER_COLLECT_DWELL_MS;

    public PlannerTuning() {
        Transfer.FEED_POWER = 0.65;
        Transfer.IDLE_POWER = 0.1;
        ShootingRoutines.FLOWER_COLLECT_DWELL_MS = 1250;
    }

    @Override public void close() {
        Transfer.FEED_POWER = feed;
        Transfer.IDLE_POWER = idle;
        ShootingRoutines.FLOWER_COLLECT_DWELL_MS = dwell;
    }
}
