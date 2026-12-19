package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallMap;

import java.util.List;

/** Keeps a chase from changing direction whenever the order of two nearby balls changes. */
@Configurable
public final class ChaseTarget {

    /** Inches a different ball must be closer before switching. Untuned starting point. */
    public static double SWITCH_MARGIN_IN = 6;

    private ChaseTarget() {}

    /**
     * Holds the previous piece by ID while it remains mapped and collectible. As the map
     * updates its position or detects nearby opponent nectar, use the current map entry.
     */
    public static BallMap.Piece select(BallMap.Piece previous, List<BallMap.Piece> pieces,
                                       BallMap.Piece nearest, Alliance alliance, double x, double y) {
        if (nearest == null || previous == null || nearest.id == previous.id) return nearest;
        BallMap.Piece current = find(pieces, previous.id);
        if (current == null || !BallMap.isCollectible(current, alliance, pieces)
                || current.distanceTo(x, y) - nearest.distanceTo(x, y) > SWITCH_MARGIN_IN) {
            return nearest;
        }
        return current;
    }

    /** The map entry with this ID, or null when the piece is gone. */
    public static BallMap.Piece find(List<BallMap.Piece> pieces, int id) {
        for (BallMap.Piece p : pieces) if (p.id == id) return p;
        return null;
    }
}
