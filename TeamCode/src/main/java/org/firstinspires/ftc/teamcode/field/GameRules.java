package org.firstinspires.ftc.teamcode.field;

/**
 * The BIOBUZZ rules that decisions depend on, in one place, so a planner (autonomous now,
 * TeleOp later) checks its choices against the rules rather than against habits baked into
 * routes. Each constant says where it comes from. Pure Java: no SDK imports.
 *
 * <p><b>Encoded and used by {@code Planner}:</b> the match clock, the possession limit, the
 * preload count, and that PARK needs the robot only partly in the LOADING ZONE.
 *
 * <p><b>Known, not yet needed by any decision</b> (they matter once the mirror camera finds
 * pieces and tracks robots, and once the planner runs in TeleOp):
 * <ul>
 *   <li>Collect only pollen and our own alliance's nectar (notebook {@code robot/field.md};
 *       G408 anticipates discarding opponent nectar). Matters when collecting from a piece map.
 *   <li>The robot must stay under control (G412) and stop on the Driver Station's stop button
 *       (G413); any stick input hands control back in TeleOp (the team's own rule).
 *   <li>Pinning and blocking penalties come from contact: never hold a robot against anything.
 * </ul>
 *
 * <p><b>Not yet checked against the manual:</b> the TeleOp and endgame lengths, what counts as
 * possessing a piece (pushing?), and whether launching is restricted to a zone. Add them here,
 * with the rule number, before a TeleOp planner relies on them.
 */
public final class GameRules {

    private GameRules() {}

    /** The autonomous period, ms (manual §10.4). */
    public static final double AUTO_MS = 30_000;

    /** Pieces, pollen and nectar combined, a robot may possess at once (notebook robot/field.md). */
    public static final int MAX_POSSESSION = 4;

    /**
     * Pollen a robot starts with. Every preload auto feeds this many; <b>check the manual</b>
     * (the ROBOT pre-load rule) if it changes.
     */
    public static final int PRELOAD_COUNT = 3;

    /**
     * Whether a robot footprint (an axis-aligned box in the alliance frame, see
     * {@link FieldMap}) counts as PARKED: any part of it over the alliance's LOADING ZONE
     * (§10.5.4 needs the robot only partly in it).
     */
    public static boolean parked(FieldMap.Box footprint) {
        return footprint.overlaps(FieldMap.LOADING_ZONE);
    }
}
