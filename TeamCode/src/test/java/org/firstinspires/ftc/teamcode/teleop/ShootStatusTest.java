package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ShootStatusTest {

    @Test public void readyButNotHeldDoesNotClaimToFeed() {
        assertEquals("READY (hold Y to feed)", ShootStatus.of("", false, false));
    }

    @Test public void heldAndReadyWaitsOnTheGate() {
        assertEquals("READY — settling gate", ShootStatus.of("", false, true));
    }

    @Test public void openGateIsFeeding() {
        assertEquals("READY — feeding", ShootStatus.of("", true, true));
        assertEquals("feeding", ShootStatus.of(" flywheel (spinning up)", true, true));
    }

    @Test public void blockersAreNamed() {
        assertEquals("waiting on aim (no target)", ShootStatus.of(" aim (no target)", false, true));
    }
}
