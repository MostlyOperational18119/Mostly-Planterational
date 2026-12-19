package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

public class ChaseControllerTest {

    private static final double EPSILON = 1e-9;
    private final double intakeDirection = ChaseController.INTAKE_DIRECTION;
    private final double maxSpeed = ChaseController.MAX_SPEED;
    private final double maxTurn = ChaseController.MAX_TURN;
    private final double turnKp = ChaseController.TURN_KP;

    @After
    public void restoreTunables() {
        ChaseController.INTAKE_DIRECTION = intakeDirection;
        ChaseController.MAX_SPEED = maxSpeed;
        ChaseController.MAX_TURN = maxTurn;
        ChaseController.TURN_KP = turnKp;
    }

    @Test
    public void aheadDrivesStraightTowardTheBallInTheRobotsFrame() {
        ChaseController.Powers p = ChaseController.powers(40, 50, Math.PI / 2, 40, 80);
        assertEquals(ChaseController.MAX_SPEED, p.forward, EPSILON);
        assertEquals(0, p.strafe, EPSILON);
        assertEquals(0, p.turn, EPSILON);
    }

    @Test
    public void leftTurnsCounterclockwiseWithLittleTranslation() {
        ChaseController.Powers p = ChaseController.powers(0, 0, 0, 1, 20);
        assertTrue(p.turn > 0);
        assertTrue(p.forward > 0 && p.forward < 0.05);
        assertEquals(0, p.strafe, EPSILON);
    }

    @Test
    public void behindTurnsWithoutTranslatingAway() {
        ChaseController.Powers p = ChaseController.powers(0, 0, 0, -20, 0);
        assertEquals(ChaseController.MAX_TURN, Math.abs(p.turn), EPSILON);
        assertEquals(0, p.forward, EPSILON);
        assertEquals(0, p.strafe, EPSILON);
    }

    @Test
    public void rearIntakeBacksOntoTheBall() {
        ChaseController.INTAKE_DIRECTION = Math.PI;
        ChaseController.Powers p = ChaseController.powers(0, 0, 0, -20, 0);
        assertTrue(p.forward < 0);
        assertEquals(0, p.strafe, EPSILON);
        assertEquals(0, p.turn, EPSILON);
    }

    @Test
    public void nearTheBallKeepsTheSpeedFloor() {
        ChaseController.Powers p = ChaseController.powers(0, 0, 0, 0.1, 0);
        assertEquals(ChaseController.MIN_SPEED, p.forward, EPSILON);
    }

    @Test
    public void capsStayInsidePedroPowerRangeWhenTunedHigh() {
        ChaseController.MAX_SPEED = 2;
        ChaseController.MAX_TURN = 2;
        ChaseController.TURN_KP = 10;
        assertEquals(1, ChaseController.powers(0, 0, 0, 100, 0).forward, EPSILON);
        assertEquals(-1, ChaseController.powers(0, 0, 0, 0, -20).turn, EPSILON);
        ChaseController.INTAKE_DIRECTION = Math.PI / 2;
        assertEquals(1, ChaseController.powers(0, 0, 0, 0, 100).strafe, EPSILON);
    }

    @Test
    public void invalidCoordinatesYieldNoPowers() {
        assertNull(ChaseController.powers(0, 0, 0, Double.NaN, 0));
        assertNull(ChaseController.powers(0, 0, 0, 0, Double.NaN));
        assertNull(ChaseController.powers(0, 0, Double.NaN, 10, 0));
    }
}
