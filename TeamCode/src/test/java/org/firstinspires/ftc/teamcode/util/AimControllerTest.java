package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

public class AimControllerTest {

    private static final double EPS = 1e-9;
    private final double launchDirection = AimController.LAUNCH_DIRECTION;
    private final double leftOffset = AimController.LAUNCHER_LEFT_OFFSET_IN;

    @After
    public void restoreTunables() {
        AimController.LAUNCH_DIRECTION = launchDirection;
        AimController.LAUNCHER_LEFT_OFFSET_IN = leftOffset;
    }

    @Test
    public void targetAheadNeedsNoTurnAndTargetLeftIsPositive() {
        assertEquals(0, AimController.error(60, 0), EPS);
        assertEquals(Math.PI / 4, AimController.error(40, 40), EPS);
        assertEquals(-Math.PI / 4, AimController.error(40, -40), EPS);
    }

    @Test
    public void aRearFacingLauncherTurnsTheBackToTheTarget() {
        AimController.LAUNCH_DIRECTION = Math.PI;
        assertEquals(0, Math.abs(AimController.error(-60, 0)), EPS);
        assertEquals(Math.PI, Math.abs(AimController.error(60, 0)), EPS);
    }

    @Test
    public void anOffsetLauncherIsAimedAlongItsOwnLine() {
        // Launcher 6 in left of centre: after turning by the error, a target at (60, 0) must
        // lie on the launcher's line y' = 6 in the rotated frame.
        AimController.LAUNCHER_LEFT_OFFSET_IN = 6;
        double e = AimController.error(60, 0);
        double yAfter = -60 * Math.sin(e);         // target's y in the turned robot frame
        assertEquals(6, yAfter, 1e-9);
        assertTrue("must turn right, putting the target on the launcher's left side", e < 0);
    }

    @Test
    public void turnHasADeadbandAKickAndACap() {
        assertEquals(0, AimController.turn(AimController.TOLERANCE / 2), EPS);
        double small = AimController.TOLERANCE * 2;
        assertEquals(AimController.KP * small + AimController.KS, AimController.turn(small), EPS);
        assertEquals(-(AimController.KP * small + AimController.KS), AimController.turn(-small), EPS);
        assertEquals(AimController.MAX_TURN, AimController.turn(Math.PI), EPS);
        assertEquals(-AimController.MAX_TURN, AimController.turn(-Math.PI), EPS);
        assertTrue(Double.isNaN(AimController.turn(Double.NaN)));
    }

    @Test
    public void onceAimedItHoldsStillUntilTheErrorPassesReaim() {
        AimController.Settle settle = new AimController.Settle();
        double between = (AimController.TOLERANCE + AimController.REAIM) / 2;
        // Not yet aimed: between the two thresholds it still turns.
        assertTrue(settle.turn(between) > 0);
        // Aimed...
        assertEquals(0, settle.turn(AimController.TOLERANCE / 2), EPS);
        // ...so drifting back out past TOLERANCE, either way, does not start it hunting.
        assertEquals(0, settle.turn(between), EPS);
        assertEquals(0, settle.turn(-between), EPS);
        // Past REAIM it turns again, and keeps turning until aimed once more.
        assertTrue(settle.turn(AimController.REAIM * 1.5) > 0);
        assertTrue(settle.turn(between) > 0);
    }

    @Test
    public void aLostTargetOrAResetStartsTheAimAfresh() {
        AimController.Settle settle = new AimController.Settle();
        double between = (AimController.TOLERANCE + AimController.REAIM) / 2;
        settle.turn(0);
        assertEquals(0, settle.turn(between), EPS);
        assertTrue(Double.isNaN(settle.turn(Double.NaN)));
        assertTrue(settle.turn(between) > 0);

        settle.turn(0);
        settle.reset();
        assertTrue(settle.turn(between) > 0);
    }

    @Test
    public void reaimIsWiderThanTheDeadbandAndNoWiderThanTheShot() {
        assertTrue(AimController.REAIM > AimController.TOLERANCE);
        assertTrue(Math.toDegrees(AimController.REAIM)
                <= org.firstinspires.ftc.teamcode.routines.ShootingRoutines.SHOOT_AIM_TOLERANCE_DEG + 1e-9);
    }
}
