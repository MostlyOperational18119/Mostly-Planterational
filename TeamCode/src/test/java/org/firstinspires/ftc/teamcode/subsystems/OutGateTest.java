package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.sim.FakeServo;
import org.junit.Before;
import org.junit.Test;

public class OutGateTest {

    private FakeServo servo;
    private OutGate gate;

    @Before
    public void setUp() {
        Scheduler.reset();
        servo = new FakeServo();
        gate = new OutGate(servo.servo);
    }

    private void cycle() {
        gate.read();
        Scheduler.execute();
        gate.write();
    }

    @Test
    public void closesAtConstructionAndDoesNotRewrite() {
        assertEquals(1, servo.writes().size());
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
        for (int i = 0; i < 10; i++) cycle();
        assertEquals(1, servo.writes().size());
        assertFalse(gate.isOpen());
    }

    @Test
    public void openHoldsUntilCancelledThenCloses() {
        Command open = gate.open();
        open.schedule();
        for (int i = 0; i < 50; i++) cycle();
        assertEquals(OutGate.OPEN_POSITION, servo.position(), 0.0);
        assertTrue(gate.isOpen());

        open.cancel();
        cycle();
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
        assertFalse(gate.isOpen());
    }

    @Test
    public void stopClosesAnOpenGateAtOnce() {
        gate.open().schedule();
        cycle();
        assertEquals(OutGate.OPEN_POSITION, servo.position(), 0.0);
        gate.stop();
        assertFalse(gate.isOpen());
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
        gate.write();   // the invalidated gate resends the same closed position
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
    }

    @Test
    public void closeEndsOpen() {
        Command open = gate.open();
        open.schedule();
        cycle();
        gate.close().schedule();
        cycle();
        assertFalse(open.isScheduled());
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
    }

    @Test
    public void deadlineClosesTheGateWhenItEnds() {
        Groups.deadline(Commands.waitUntil(() -> true), gate.open()).schedule();
        cycle();
        cycle();
        assertEquals(OutGate.CLOSED_POSITION, servo.position(), 0.0);
    }
}
