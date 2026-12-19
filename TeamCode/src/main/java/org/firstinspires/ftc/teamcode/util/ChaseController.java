package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Points the intake at a floor ball and drives along the intake's axis. Proportional turn
 * brings the ball onto that axis, and the cosine of the remaining error fades translation
 * out as the ball moves to the side or behind the intake.
 */
@Configurable
public final class ChaseController {

    /**
     * Intake bearing from robot forward, radians CCW: 0, the intake is at the front (as
     * {@code FieldMap} and {@code PlannedRoutine}'s pickups drive it).
     */
    public static double INTAKE_DIRECTION = 0;
    /** Turn power per radian of bearing error. Untuned starting point. */
    public static double TURN_KP = 0.85;
    /** Maximum magnitude of turn power. Untuned starting point. */
    public static double MAX_TURN = 0.55;
    /** Translation power per inch to the target. Untuned starting point. */
    public static double DRIVE_KP = 0.04;
    /** Maximum translation power. Untuned starting point. */
    public static double MAX_SPEED = 0.55;
    /** Translation floor before angle scaling, so the intake drives over the ball. Untuned. */
    public static double MIN_SPEED = 0.20;

    private ChaseController() {}

    /** Robot-centric Pedro powers in [−1, 1]: forward, left strafe, CCW turn. */
    public static final class Powers {
        public final double forward, strafe, turn;

        private Powers(double forward, double strafe, double turn) {
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
        }
    }

    /**
     * Computes powers from a robot pose and target in the same frame (inches, radians).
     * Returns null for non-finite input or an invalid tuning result, so callers can fall back.
     * Strafe is zero for a front or rear intake; a side-mounted intake needs the left/right
     * component of translation to follow its intake axis.
     */
    public static Powers powers(double x, double y, double heading, double targetX, double targetY) {
        double dx = targetX - x, dy = targetY - y;
        double distance = Math.hypot(dx, dy);
        double intake = INTAKE_DIRECTION;
        if (!Double.isFinite(distance) || !Double.isFinite(heading) || !Double.isFinite(intake)) {
            return null;
        }

        double error = distance == 0 ? 0 : PoseHistory.wrap(Math.atan2(dy, dx) - heading - intake);
        double maxTurn = Math.max(0, Math.min(1, MAX_TURN));
        double turn = Math.max(-maxTurn, Math.min(maxTurn, TURN_KP * error));
        double maxSpeed = Math.max(0, Math.min(1, MAX_SPEED));
        double speed = Math.min(maxSpeed, Math.max(0, Math.max(MIN_SPEED, DRIVE_KP * distance)))
                * Math.max(0, Math.cos(error));
        if (!Double.isFinite(turn) || !Double.isFinite(speed)) return null;
        return new Powers(speed * Math.cos(intake), speed * Math.sin(intake), turn);
    }
}
