package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallMap;
import org.firstinspires.ftc.teamcode.vision.FieldMap;
import org.firstinspires.ftc.teamcode.vision.MirrorFrame;
import org.firstinspires.ftc.teamcode.vision.MirrorWorld;
import org.junit.Before;
import org.junit.Test;

public class ChaseTargetTest {

    private final Pose capture = new Pose(25, 72, 0);
    private final MirrorWorld world = new MirrorWorld()
            .ball(MirrorFrame.BallType.POLLEN, 50, 72)
            .ball(MirrorFrame.BallType.POLLEN, 65, 72);
    private final BallMap map = new BallMap(world.cal, FieldMap.NONE);
    private long ms;
    private BallMap.Piece first, second;

    @Before
    public void confirmPieces() {
        frame(capture);
        frame(capture);
        first = map.nearestCollectible(Alliance.RED, 50, 72);
        second = map.nearestCollectible(Alliance.RED, 65, 72);
    }

    @Test
    public void holdsTheTargetUntilTheOtherIsCloserByMoreThanTheMargin() {
        assertSame(second, map.nearestCollectible(Alliance.RED, 59, 72));
        assertSame(first, select(first, 59));
        double atMargin = (first.x() + second.x() + ChaseTarget.SWITCH_MARGIN_IN) / 2;
        assertSame(first, select(first, atMargin));
        assertSame(second, select(first, atMargin + 0.1));
        assertSame(second, select(second, 57));
    }

    @Test
    public void selectsAnotherTargetWhenThePreviousDisappears() {
        world.balls.remove(0);
        frame(new Pose(50, 72, 0));
        assertNull(ChaseTarget.find(map.pieces(), first.id));
        assertSame(second, select(first, 50));
    }

    @Test
    public void nearbyOpponentNectarInvalidatesALockedTarget() {
        world.ball(MirrorFrame.BallType.BLUE_NECTAR, 52, 72);
        frame(capture);
        frame(capture);
        assertSame(first, ChaseTarget.find(map.pieces(), first.id));
        assertSame(second, select(first, 50));
        assertNull(ChaseTarget.select(first, map.pieces(), null, Alliance.RED, 50, 72));
    }

    private BallMap.Piece select(BallMap.Piece previous, double x) {
        return ChaseTarget.select(previous, map.pieces(), map.nearestCollectible(Alliance.RED, x, 72),
                Alliance.RED, x, 72);
    }

    private void frame(Pose pose) {
        ms += 25;
        map.update(world.frame(pose), ms, pose);
    }
}
