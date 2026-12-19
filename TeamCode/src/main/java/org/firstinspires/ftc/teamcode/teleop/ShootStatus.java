package org.firstinspires.ftc.teamcode.teleop;

/**
 * The TeleOp's "shoot (Y)" status text, kept out of {@link DriveTeleOp} because touching an
 * OpMode class loads {@code LinearOpMode}, which a JVM test cannot.
 */
final class ShootStatus {

    private ShootStatus() {}

    /**
     * @param blockers what the shot still waits on (empty when aimed, in range and at speed)
     * @param gateOpen the out gate is actually open, i.e. feeding
     * @param held     Y is held, so the shoot command is running
     */
    static String of(String blockers, boolean gateOpen, boolean held) {
        if (gateOpen) return blockers.isEmpty() ? "READY — feeding" : "feeding";
        if (!blockers.isEmpty()) return "waiting on" + blockers;
        return held ? "READY — settling gate" : "READY (hold Y to feed)";
    }
}
