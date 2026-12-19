package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The balls on the floor around us, from the mirror camera, in the pose's frame (inches): a
 * piece map that keeps each ball, and its type, while it is out of view. Pure Java (Pedro's
 * {@code Pose} is from its plain core jar): no SDK, no threads.
 *
 * <p>Each new frame ({@link #update}):
 * <ol>
 *   <li>Each ball the camera sent becomes a floor position, through the
 *       {@link MirrorCalibration} (corrected for the ball's centre being above the floor), with
 *       our pose <em>at the frame's capture</em>. One outside the field's walls is not on the
 *       field (an audience shirt, a reflection), and dropped.</li>
 *   <li>Each is matched to the nearest piece of the same type within {@link #GATE_IN}; a matched
 *       piece moves part way ({@link #SMOOTHING}) to it, an unmatched ball starts a new piece.</li>
 *   <li>A piece not matched is only counted as missed if the camera <em>should</em> have seen it:
 *       its image falls in the floor ring, outside the masked sector (the mast), nearer than any
 *       obstacle in its direction, and, if the camera sent only its nearest
 *       {@value MirrorFrame#MAX_BALLS}, nearer than the furthest it sent. Most of the time a ball
 *       out of view is simply out of view: behind a robot, in the blind ring round our own robot
 *       (the hemisphere sees no floor nearer than about 2 ft), or beyond the eighth.</li>
 *   <li>A piece missed {@link #MISSES_TO_DROP} frames running is gone (collected, or knocked
 *       away); one never confirmed goes on its first miss. A piece our own robot drives over is
 *       gone at once: we collected it or pushed it. A piece unseen for {@link #FORGET_AFTER_MS}
 *       is forgotten, wherever it is: something else probably moved it.</li>
 * </ol>
 *
 * <p>Known limits: another robot collecting a ball hidden behind it leaves the ball in the map
 * until {@link #FORGET_AFTER_MS}. Two balls of a type closer than about a ball's width are one
 * blob to the camera, so one piece. A ball rolling faster than {@link #GATE_IN} per frame becomes
 * a new piece, and the old one is dropped once its spot is seen empty.
 */
public final class BallMap {

    /** A ball within this of a piece of its type is that piece. */
    public static double GATE_IN = 8;
    /** How far a matched piece moves towards the new sighting, 0–1. */
    public static double SMOOTHING = 0.5;
    /** Sightings before a piece is trusted. */
    public static int CONFIRM_HITS = 2;
    /** Frames running it should have been seen, and wasn't, before a piece is dropped. */
    public static int MISSES_TO_DROP = 3;
    /** Unseen this long, a piece is forgotten even if it was never in view. */
    public static long FORGET_AFTER_MS = 15_000;
    /** A piece this close to our centre is under us: collected or pushed. */
    public static double OUR_RADIUS_IN = 9;
    /** A ball must image this much nearer than an obstacle's nearest point to count as in view. */
    public static double OCCLUSION_MARGIN_PX = 2;
    /** A collection target with an opponent's nectar this close would bring that in too. */
    public static double CLEAR_OF_OPPONENT_NECTAR_IN = 6;
    public static int MAX_PIECES = 24;

    /** Ball diameters (manual): pollen 2.8 in, nectar 3.6 in. */
    public static double POLLEN_DIAMETER_IN = 2.8, NECTAR_DIAMETER_IN = 3.6;

    public static final class Piece {
        public final int id;
        public final MirrorFrame.BallType type;
        private double x, y;
        private long lastSeenMs;
        private int hits, misses;

        private Piece(int id, MirrorFrame.BallType type, double x, double y, long seenMs) {
            this.id = id;
            this.type = type;
            this.x = x;
            this.y = y;
            this.lastSeenMs = seenMs;
            this.hits = 1;
        }

        public double x() { return x; }
        public double y() { return y; }
        public long lastSeenMs() { return lastSeenMs; }
        public int hits() { return hits; }
        public boolean confirmed() { return hits >= CONFIRM_HITS; }

        public double distanceTo(double px, double py) {
            return Math.hypot(x - px, y - py);
        }
    }

    private final MirrorCalibration cal;
    private final FieldMap map;
    private final List<Piece> pieces = new ArrayList<>();
    private int nextId = 1;
    private int lastFrame = -1;

    public BallMap(MirrorCalibration cal, FieldMap map) {
        this.cal = cal;
        this.map = map;
    }

    /** The confirmed pieces. */
    public List<Piece> pieces() {
        List<Piece> out = new ArrayList<>();
        for (Piece p : pieces) if (p.confirmed()) out.add(p);
        return out;
    }

    /** Every piece, confirmed or not. Read-only, updated in place. */
    public List<Piece> allPieces() {
        return Collections.unmodifiableList(pieces);
    }

    /** Forget every piece (a new match). */
    public void reset() {
        pieces.clear();
        lastFrame = -1;
    }

    /** Centre height of a ball of this type, inches. */
    public static double centreHeight(MirrorFrame.BallType type) {
        return (type == MirrorFrame.BallType.POLLEN ? POLLEN_DIAMETER_IN : NECTAR_DIAMETER_IN) / 2;
    }

    /**
     * The nearest confirmed piece to (x, y) worth collecting for {@code alliance}: pollen, or the
     * alliance's own nectar, and not within {@link #CLEAR_OF_OPPONENT_NECTAR_IN} of the
     * opponent's nectar (the intake would take both). Null alliance: pollen clear of any nectar.
     * Null if none.
     */
    public Piece nearestCollectible(Alliance alliance, double x, double y) {
        List<Piece> confirmed = pieces();
        Piece best = null;
        double bestD = Double.POSITIVE_INFINITY;
        for (Piece p : confirmed) {
            double d = p.distanceTo(x, y);
            if (d < bestD && isCollectible(p, alliance, confirmed)) {
                best = p;
                bestD = d;
            }
        }
        return best;
    }

    /**
     * Whether {@code p} is worth collecting for {@code alliance} among {@code confirmed}: pollen
     * or the alliance's own nectar, clear of the opponent's (null alliance: pollen clear of any
     * nectar). {@link #nearestCollectible}'s test, for callers holding a target by ID.
     */
    public static boolean isCollectible(Piece p, Alliance alliance, List<Piece> confirmed) {
        MirrorFrame.BallType ours = alliance == Alliance.RED ? MirrorFrame.BallType.RED_NECTAR
                : alliance == Alliance.BLUE ? MirrorFrame.BallType.BLUE_NECTAR : null;
        MirrorFrame.BallType theirs = alliance == Alliance.RED ? MirrorFrame.BallType.BLUE_NECTAR
                : alliance == Alliance.BLUE ? MirrorFrame.BallType.RED_NECTAR : null;
        if (p.type != MirrorFrame.BallType.POLLEN && p.type != ours) return false;
        for (Piece q : confirmed) {
            boolean avoid = alliance == null ? q.type != MirrorFrame.BallType.POLLEN : q.type == theirs;
            if (avoid && q.distanceTo(p.x, p.y) <= CLEAR_OF_OPPONENT_NECTAR_IN) return false;
        }
        return true;
    }

    /**
     * Folds in one camera frame; see the class comment.
     *
     * @return false if this frame number was already folded in, true otherwise
     */
    public boolean update(MirrorFrame f, long captureMs, Pose poseAtCapture) {
        if (f.frame == lastFrame) return false;
        lastFrame = f.frame;

        double h = poseAtCapture.heading();
        double[] cam = cal.cameraAt(poseAtCapture);

        // 1. Sightings in the pose's frame, on the field.
        List<double[]> seen = new ArrayList<>();          // {x, y, type ordinal}
        for (MirrorFrame.Ball b : f.balls) {
            double d = cal.ballDistance(b.radiusPx, centreHeight(b.type));
            if (Double.isNaN(d)) continue;
            double bearing = h + cal.bearing(b.imageAngle);
            double x = cam[0] + d * Math.cos(bearing), y = cam[1] + d * Math.sin(bearing);
            if (x < map.minX || x > map.maxX || y < map.minY || y > map.maxY) continue;
            seen.add(new double[] {x, y, b.type.ordinal()});
        }

        // 2. Match, nearest pairs first.
        List<double[]> pairs = new ArrayList<>();         // {distance, piece, sighting}
        for (int pi = 0; pi < pieces.size(); pi++) {
            Piece p = pieces.get(pi);
            for (int si = 0; si < seen.size(); si++) {
                double[] s = seen.get(si);
                if ((int) s[2] != p.type.ordinal()) continue;
                double d = p.distanceTo(s[0], s[1]);
                if (d <= GATE_IN) pairs.add(new double[] {d, pi, si});
            }
        }
        Collections.sort(pairs, (a, b) -> Double.compare(a[0], b[0]));
        boolean[] pieceMatched = new boolean[pieces.size()], seenUsed = new boolean[seen.size()];
        for (double[] pr : pairs) {
            int pi = (int) pr[1], si = (int) pr[2];
            if (pieceMatched[pi] || seenUsed[si]) continue;
            pieceMatched[pi] = seenUsed[si] = true;
            Piece p = pieces.get(pi);
            double[] s = seen.get(si);
            p.x += SMOOTHING * (s[0] - p.x);
            p.y += SMOOTHING * (s[1] - p.y);
            p.hits++;
            p.misses = 0;
            p.lastSeenMs = captureMs;
        }

        // 3-4. Pieces not matched: under us, missed in plain view, or just out of view.
        double furthestSentPx = Double.POSITIVE_INFINITY;
        if (f.truncated && !f.balls.isEmpty()) furthestSentPx = f.balls.get(f.balls.size() - 1).radiusPx;
        for (int pi = pieces.size() - 1; pi >= 0; pi--) {
            Piece p = pieces.get(pi);
            if (p.distanceTo(poseAtCapture.x(), poseAtCapture.y()) <= OUR_RADIUS_IN) {
                pieces.remove(pi);
                continue;
            }
            if (pieceMatched[pi]) continue;
            if (inView(p, f, cam, h, furthestSentPx)) {
                p.misses++;
                if (!p.confirmed() || p.misses >= MISSES_TO_DROP) {
                    pieces.remove(pi);
                    continue;
                }
            }
            if (captureMs - p.lastSeenMs > FORGET_AFTER_MS) pieces.remove(pi);
        }

        // New pieces; when full, the longest unseen makes room.
        for (int si = 0; si < seen.size(); si++) {
            if (seenUsed[si]) continue;
            double[] s = seen.get(si);
            if (pieces.size() >= MAX_PIECES) {
                Piece oldest = pieces.get(0);
                for (Piece p : pieces) if (p.lastSeenMs < oldest.lastSeenMs) oldest = p;
                pieces.remove(oldest);
            }
            pieces.add(new Piece(nextId++, MirrorFrame.BallType.values()[(int) s[2]], s[0], s[1], captureMs));
        }
        return true;
    }

    /** The camera would have sent this piece this frame, had it been there. */
    private boolean inView(Piece p, MirrorFrame f, double[] cam, double heading, double furthestSentPx) {
        double dx = p.x - cam[0], dy = p.y - cam[1];
        double r = cal.ballRadiusPx(Math.hypot(dx, dy), centreHeight(p.type));
        if (Double.isNaN(r) || r < f.innerRadiusPx || r > f.outerRadiusPx) return false;
        if (r > furthestSentPx) return false;
        double angle = cal.imageAngle(Math.atan2(dy, dx) - heading);
        if (f.hasMask && MirrorFrame.wrap(angle - f.maskStartAngle)
                < MirrorFrame.wrap(f.maskEndAngle - f.maskStartAngle)) {
            return false;
        }
        MirrorFrame.Obstacle o = f.obstacleAt(angle);
        if (o != null && r > o.nearRadiusPx - OCCLUSION_MARGIN_PX) return false;
        if (o == null && f.obstaclesTruncated && !f.obstacles.isEmpty()
                && r > f.obstacles.get(f.obstacles.size() - 1).nearRadiusPx - OCCLUSION_MARGIN_PX) {
            return false;                    // an obstacle the camera didn't send may stand there
        }
        return true;
    }
}
