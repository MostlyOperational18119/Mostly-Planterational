package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.FieldMap;
import org.firstinspires.ftc.teamcode.routines.ShootingRoutines;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * What each alliance's menu offers, in menu order; the first is the default. Kept out of the
 * OpModes because touching an OpMode class loads {@code LinearOpMode}, which a JVM test cannot.
 */
final class AutoMenus {

    private AutoMenus() {}

    /** The index {@code by} places along a menu of {@code size}, wrapping at either end. */
    static int step(int index, int by, int size) {
        return (index + by % size + size) % size;
    }

    // The WAIT options that drive to the HIVE's far end face its other CELL from there, so they
    // shoot at the menu target's partner.
    static final List<AutoOption> BLUE = Collections.unmodifiableList(Arrays.asList(
            new AutoOption("Blue Audience: move to audience wall, shoot, park",
                    AutoPaths.Side.SCORING,
                    (r, alliance, target, p, d) -> ShootingRoutines.driveToHiveThenShootAndPark(r,
                            alliance, target, p.toHive, p.shootFrom, p.toPark, d)),
            new AutoOption("Blue Audience: drive to HIVE far end, WAIT, shoot, park",
                    AutoPaths.Side.SCORING,
                    (r, alliance, target, p, d) -> ShootingRoutines.driveToHiveThenWaitThenShoot(r,
                            alliance, target.partner(), p.toFieldShoot, p.fieldShoot,
                            p.toParkFromField, d)),
            new AutoOption("Blue Scoring: shoot preload, park", AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.shootIfUpThenPark(r, alliance,
                            target, p.shootFrom, p.toPark, d)),
            new AutoOption("Blue Scoring: WAIT, shoot preload, park", AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.waitToShootThenPark(r, alliance,
                            target, p.shootFrom, p.toPark, d)),
            new AutoOption("Blue Scoring: shoot preload, collect 4, shoot, park",
                    AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.preloadThenFieldCycle(r,
                            alliance, target, p.fieldTurned, p.toFieldEnd, p.toFieldShoot,
                            p.fieldShoot, p.toParkFromField, d)),
            new AutoOption("Blue Scoring: 2 tip: shoot, collect 4, shoot, flower, shoot, park",
                    AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.twoTipWithFlower(r,
                            alliance, target, p.fieldTurned, p.toFieldEnd, p.toFieldShoot,
                            p.fieldShoot, p.flowerTurned, p.toFlower, p.fromFlower,
                            p.toParkFromField, d)),
            AutoOption.planned("Blue Planner: audience start (back on wall, 3rd TILE)",
                    FieldMap.Start.AUDIENCE),
            AutoOption.planned("Blue Planner: scoring corner (shooter to far wall)",
                    FieldMap.Start.SCORING)));

    static final List<AutoOption> RED = Collections.unmodifiableList(Arrays.asList(
            new AutoOption("Red Scoring: move to audience wall, shoot, park",
                    AutoPaths.Side.SCORING,
                    (r, alliance, target, p, d) -> ShootingRoutines.driveToHiveThenShootAndPark(r,
                            alliance, target, p.toHive, p.shootFrom, p.toPark, d)),
            new AutoOption("Red Scoring: drive to HIVE far end, WAIT, shoot, park",
                    AutoPaths.Side.SCORING,
                    (r, alliance, target, p, d) -> ShootingRoutines.driveToHiveThenWaitThenShoot(r,
                            alliance, target.partner(), p.toFieldShoot, p.fieldShoot,
                            p.toParkFromField, d)),
            new AutoOption("Red Audience: shoot preload, park", AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.shootIfUpThenPark(r, alliance,
                            target, p.shootFrom, p.toPark, d)),
            new AutoOption("Red Audience: WAIT, shoot preload, park", AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.waitToShootThenPark(r, alliance,
                            target, p.shootFrom, p.toPark, d)),
            new AutoOption("Red Audience: shoot preload, collect 4, shoot, park",
                    AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.preloadThenFieldCycle(r,
                            alliance, target, p.fieldTurned, p.toFieldEnd, p.toFieldShoot,
                            p.fieldShoot, p.toParkFromField, d)),
            new AutoOption("Red Audience: 2 tip: shoot, collect 4, shoot, flower, shoot, park",
                    AutoPaths.Side.AUDIENCE,
                    (r, alliance, target, p, d) -> ShootingRoutines.twoTipWithFlower(r,
                            alliance, target, p.fieldTurned, p.toFieldEnd, p.toFieldShoot,
                            p.fieldShoot, p.flowerTurned, p.toFlower, p.fromFlower,
                            p.toParkFromField, d)),
            AutoOption.planned("Red Planner: audience start (back on wall, 3rd TILE)",
                    FieldMap.Start.AUDIENCE),
            AutoOption.planned("Red Planner: scoring corner (shooter to far wall)",
                    FieldMap.Start.SCORING)));
}
