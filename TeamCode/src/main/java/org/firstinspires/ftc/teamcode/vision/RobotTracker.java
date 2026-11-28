package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Other robots, tracked over time from the mirror camera's obstacles. Signs are not
 * needed to find a robot: a robot is whatever stands on the floor that the {@link FieldMap}
 * doesn't explain. A ROBOT SIGN seen on it only adds its alliance, when one is in view.
 * Pure Java (Pedro's {@code Pose} is from its plain core jar): no SDK, no threads.
 *
 * <p>Each new frame ({@link #update}):
 * <ol>
 *   <li>Each obstacle's two ends and nearest point become floor points (where it meets the
 *       floor), through the {@link MirrorCalibration}, then into the pose's frame with the
 *       robot's pose <em>at the frame's capture</em>. An obstacle whose three points are all at
 *       a wall or on a mapped structure is that structure, and dropped.</li>
 *   <li>The camera splits obstacles on small pixel jumps, since it can't tell inches; here,
 *       neighbouring pieces less than {@link #JOIN_GAP_IN} apart whose facing ends are within
 *       {@link #RANGE_JUMP_IN} in distance are joined again. That also joins the corners of a
 *       robot whose plain faces have no vertical edges between them. An object wider than
 *       {@link #MAX_OBJECT_WIDTH_IN} is structure the map doesn't know, not a robot.</li>
 *   <li>Each object's centre is its nearest distance plus {@link #ROBOT_HALF_DEPTH_IN}, along
 *       the bearing of its middle: the camera only sees a robot's near face.</li>
 *   <li>Objects are matched to tracks, nearest first, within a gate that grows with the time
 *       since the track was last seen. A matched track is updated by an alpha-beta filter
 *       (position and velocity); an unmatched object starts a new track.</li>
 *   <li>Sign candidates within an object's span vote on its track's alliance, if they are as
 *       wide as a sign at that distance ({@link #SIGN_MIN_WIDTH_IN}); narrower red/blue patches
 *       on a robot are taken for nectar it is holding.</li>
 *   <li>Tracks not seen for {@link #DROP_AFTER_MS} are dropped; a track that hasn't yet been
 *       seen {@link #CONFIRM_HITS} times is dropped the first frame it is missed.</li>
 * </ol>
 *
 * <p>Accuracy (on simulated frames): see {@code RobotTrackerTest}. Edges come to about a
 * degree (format v3; v2's 8° sectors made the sideways estimate wander several inches).
 *
 * <p>Known limits: a robot behind another, or in a masked sector, is coasted on its last
 * velocity until dropped. Two robots touching are one object until they part. Two tracks that
 * cross can swap, alliance and all.
 */
public final class RobotTracker {

    /** Neighbouring pieces whose facing ends differ more than this in distance stay apart. */
    public static double RANGE_JUMP_IN = 12;
    /** Pieces closer than this across (inches) can be one object: about a robot's face. */
    public static double JOIN_GAP_IN = 18;
    /** Wider than this is structure the map doesn't know (two robots side by side are ~36 in). */
    public static double MAX_OBJECT_WIDTH_IN = 48;
    /** Obstacle points this close to a wall or structure are taken for it. */
    public static double STRUCTURE_MARGIN_IN = 4;
    /** Half a robot's depth: from the face the camera sees to the robot's centre. */
    public static double ROBOT_HALF_DEPTH_IN = 9;
    /** How far an object may be from a track's prediction and still be it, plus speed × time. */
    public static double GATE_IN = 18;
    /** Faster than any FTC robot; caps the estimated velocity and widens the gate. */
    public static double MAX_SPEED_IN_PER_S = 90;
    /**
     * Alpha-beta gains: how far each sighting moves the position (α) and velocity (β), separately
     * along the line of sight (range, measured to about half an inch) and across it (bearing,
     * to about a degree, but a robot's visible outline changes as it turns). Closing speed, what
     * avoidance needs, is a range quantity, so it can react fast; sideways is smoothed more.
     */
    public static double ALPHA_RANGE = 0.6, BETA_RANGE = 0.3;
    public static double ALPHA_CROSS = 0.3, BETA_CROSS = 0.05;
    /** Three other robots, plus one spare for something the map doesn't explain. */
    public static int MAX_TRACKS = 4;
    public static int CONFIRM_HITS = 3;
    public static long DROP_AFTER_MS = 600;
    /** Between nectar (3.6 in) and a sign's colour rectangle (≥ 6.5 in, R402). */
    public static double SIGN_MIN_WIDTH_IN = 5.0;
    /** Sign sightings of one colour, more than of the other, before a track takes an alliance. */
    public static int SIGN_VOTES = 2;

    /** One other robot. Field-frame (the pose's frame) inches, inches per second. */
    public static final class Track {
        public final int id;
        private double x, y, vx, vy;
        private long updatedMs, lastSeenMs;
        private int hits, redVotes, blueVotes;
        private double nearX, nearY;

        private Track(int id) {
            this.id = id;
        }

        /** Estimated centre at the last update. */
        public double x() { return x; }
        public double y() { return y; }
        public double vx() { return vx; }
        public double vy() { return vy; }
        /** The nearest point of its face to us when last seen: what a collision would hit. */
        public double nearX() { return nearX; }
        public double nearY() { return nearY; }
        public long lastSeenMs() { return lastSeenMs; }
        public int hits() { return hits; }

        /** Seen often enough to believe. */
        public boolean confirmed() { return hits >= CONFIRM_HITS; }

        /** Centre predicted at {@code timeMs}, on its last velocity. */
        public double xAt(long timeMs) { return x + vx * (timeMs - updatedMs) / 1000.0; }
        public double yAt(long timeMs) { return y + vy * (timeMs - updatedMs) / 1000.0; }

        /** From its signs, or null if not seen clearly enough yet. */
        public Alliance alliance() {
            if (redVotes >= SIGN_VOTES && redVotes > blueVotes) return Alliance.RED;
            if (blueVotes >= SIGN_VOTES && blueVotes > redVotes) return Alliance.BLUE;
            return null;
        }

        /**
         * How fast it and we are closing, inches per second (positive: getting nearer), from
         * our position and velocity at {@code timeMs}.
         */
        public double closingSpeed(long timeMs, double usX, double usY, double usVx, double usVy) {
            double rx = xAt(timeMs) - usX, ry = yAt(timeMs) - usY;
            double d = Math.hypot(rx, ry);
            if (d == 0) return 0;
            return -(rx * (vx - usVx) + ry * (vy - usVy)) / d;
        }

        /**
         * Seconds until the centres are {@code contactIn} apart (about one robot's width) at the
         * current closing speed; infinity if not closing.
         */
        public double timeToContact(long timeMs, double usX, double usY, double usVx, double usVy,
                                    double contactIn) {
            double closing = closingSpeed(timeMs, usX, usY, usVx, usVy);
            if (closing <= 0) return Double.POSITIVE_INFINITY;
            double gap = Math.hypot(xAt(timeMs) - usX, yAt(timeMs) - usY) - contactIn;
            return Math.max(0, gap) / closing;
        }
    }

    /** One object in one frame. */
    private static final class Detection {
        double x, y, nearX, nearY, nearestIn = Double.POSITIVE_INFINITY;
        double camX, camY;              // where it was seen from
        double imgStart, imgSpan;       // image angles it covers, for the signs
        double startIn, endIn;          // distance at each end, for joining
        Track track;
    }

    private final MirrorCalibration cal;
    private final FieldMap map;
    private final List<Track> tracks = new ArrayList<>();
    private final List<Track> view = Collections.unmodifiableList(tracks);
    private int nextId = 1;
    private int lastFrame = -1;

    public RobotTracker(MirrorCalibration cal, FieldMap map) {
        this.cal = cal;
        this.map = map;
    }

    /** Every live track, confirmed or not. Read-only, updated in place. */
    public List<Track> tracks() {
        return view;
    }

    /** The confirmed tracks. */
    public List<Track> confirmed() {
        List<Track> out = new ArrayList<>();
        for (Track t : tracks) if (t.confirmed()) out.add(t);
        return out;
    }

    /**
     * Folds in one camera frame. {@code captureMs} is when the frame was exposed (wall clock, as
     * the Limelight's latencies give it) and {@code poseAtCapture} our pose then; using the pose
     * at capture, not now, keeps a turning robot from smearing the others across the field.
     *
     * @return false if this frame number was already folded in (the Limelight result is polled
     *         faster than the camera's frame rate), true otherwise
     */
    public boolean update(MirrorFrame f, long captureMs, Pose poseAtCapture) {
        if (f.frame == lastFrame) return false;
        lastFrame = f.frame;

        List<Detection> found = detect(f, poseAtCapture);
        associate(found, captureMs);
        vote(f, found);

        for (int i = tracks.size() - 1; i >= 0; i--) {
            Track t = tracks.get(i);
            if (t.lastSeenMs == captureMs) continue;
            if (!t.confirmed() || captureMs - t.lastSeenMs > DROP_AFTER_MS) tracks.remove(i);
        }
        return true;
    }

    /** Forget every track (a new match). */
    public void reset() {
        tracks.clear();
        lastFrame = -1;
    }

    // ---------------------------------------------------------------- step 1-2: objects

    private List<Detection> detect(MirrorFrame f, Pose pose) {
        double h = pose.heading(), c = Math.cos(h), s = Math.sin(h);
        double camX = pose.x() + c * cal.cameraXIn - s * cal.cameraYIn;
        double camY = pose.y() + s * cal.cameraXIn + c * cal.cameraYIn;

        // Pieces: every obstacle that isn't mapped structure, in image-angle order.
        List<Detection> pieces = new ArrayList<>();
        for (MirrorFrame.Obstacle o : f.obstacles) {
            double dn = cal.floorDistance(o.nearRadiusPx);
            if (Double.isNaN(dn)) continue;                    // beyond the calibration
            double ds = orElse(cal.floorDistance(o.startRadiusPx), dn);
            double de = orElse(cal.floorDistance(o.endRadiusPx), dn);
            double bn = h + cal.bearing(o.nearAngle);
            double nx = camX + dn * Math.cos(bn), ny = camY + dn * Math.sin(bn);
            if (onStructure(camX, camY, h + cal.bearing(o.firstRowAngle()), ds)
                    && onStructure(camX, camY, h + cal.bearing(o.lastRowAngle()), de)
                    && map.isStructure(nx, ny, STRUCTURE_MARGIN_IN)) {
                continue;
            }
            Detection d = new Detection();
            d.imgStart = o.startAngle;
            d.imgSpan = o.span;
            d.nearestIn = dn;
            d.nearX = nx;
            d.nearY = ny;
            d.startIn = ds;
            d.endIn = de;
            pieces.add(d);
        }
        Collections.sort(pieces, (a, b) -> Double.compare(a.imgStart, b.imgStart));

        // Join neighbours: close across, and no jump in distance between their facing ends.
        List<Detection> joined = new ArrayList<>();
        for (Detection p : pieces) {
            Detection last = joined.isEmpty() ? null : joined.get(joined.size() - 1);
            if (last != null && joinable(last, p)) absorb(last, p);
            else joined.add(p);
        }
        if (joined.size() > 1 && joinable(joined.get(joined.size() - 1), joined.get(0))) {
            absorb(joined.get(joined.size() - 1), joined.get(0));       // across image angle 0
            joined.remove(0);
        }

        List<Detection> out = new ArrayList<>();
        for (Detection d : joined) {
            if (d.imgSpan * d.nearestIn > MAX_OBJECT_WIDTH_IN) continue;
            double mid = h + cal.bearing(MirrorFrame.wrap(d.imgStart + d.imgSpan / 2));
            double r = d.nearestIn + ROBOT_HALF_DEPTH_IN;
            d.x = camX + r * Math.cos(mid);
            d.y = camY + r * Math.sin(mid);
            d.camX = camX;
            d.camY = camY;
            out.add(d);
        }
        return out;
    }

    private boolean onStructure(double camX, double camY, double bearing, double dist) {
        return map.isStructure(camX + dist * Math.cos(bearing), camY + dist * Math.sin(bearing),
                STRUCTURE_MARGIN_IN);
    }

    /** b follows a counter-clockwise in the image, close across and at about the same distance. */
    private static boolean joinable(Detection a, Detection b) {
        double gap = MirrorFrame.wrap(b.imgStart - (a.imgStart + a.imgSpan));
        if (gap > Math.PI) return false;                       // b isn't after a
        return gap * Math.min(a.endIn, b.startIn) <= JOIN_GAP_IN
                && Math.abs(a.endIn - b.startIn) <= RANGE_JUMP_IN;
    }

    private static void absorb(Detection a, Detection b) {
        a.imgSpan = Math.min(2 * Math.PI, MirrorFrame.wrap(b.imgStart + b.imgSpan - a.imgStart));
        if (a.imgSpan == 0) a.imgSpan = 2 * Math.PI;
        a.endIn = b.endIn;
        if (b.nearestIn < a.nearestIn) {
            a.nearestIn = b.nearestIn;
            a.nearX = b.nearX;
            a.nearY = b.nearY;
        }
    }

    private static double orElse(double v, double fallback) {
        return Double.isNaN(v) ? fallback : v;
    }

    // ---------------------------------------------------------------- step 3: tracks

    private void associate(List<Detection> found, long now) {
        // Every (track, object) pair inside the track's gate, nearest first; take greedily.
        List<double[]> pairs = new ArrayList<>();
        for (int ti = 0; ti < tracks.size(); ti++) {
            Track t = tracks.get(ti);
            double dt = Math.max(0, now - t.lastSeenMs) / 1000.0;
            double gate = GATE_IN + MAX_SPEED_IN_PER_S * dt;
            double tx = t.xAt(now), ty = t.yAt(now);
            for (int di = 0; di < found.size(); di++) {
                Detection det = found.get(di);
                double e = Math.hypot(det.x - tx, det.y - ty);
                if (e <= gate) pairs.add(new double[] {e, ti, di});
            }
        }
        Collections.sort(pairs, (a, b) -> Double.compare(a[0], b[0]));
        boolean[] trackUsed = new boolean[tracks.size()];
        for (double[] p : pairs) {
            int ti = (int) p[1], di = (int) p[2];
            Detection det = found.get(di);
            if (trackUsed[ti] || det.track != null) continue;
            trackUsed[ti] = true;
            det.track = tracks.get(ti);
            correct(det.track, det, now);
        }

        // Unmatched objects start tracks, nearest first, while there is room.
        List<Detection> fresh = new ArrayList<>();
        for (Detection det : found) if (det.track == null) fresh.add(det);
        Collections.sort(fresh, (a, b) -> Double.compare(a.nearestIn, b.nearestIn));
        for (Detection det : fresh) {
            if (tracks.size() >= MAX_TRACKS) break;
            Track t = new Track(nextId++);
            t.x = det.x;
            t.y = det.y;
            t.updatedMs = now;
            t.lastSeenMs = now;
            t.hits = 1;
            t.nearX = det.nearX;
            t.nearY = det.nearY;
            tracks.add(t);
            det.track = t;
        }
    }

    /** Alpha-beta update of a track with this frame's sighting, range and cross separately. */
    private static void correct(Track t, Detection det, long now) {
        double dt = (now - t.updatedMs) / 1000.0;
        double px = t.x + t.vx * dt, py = t.y + t.vy * dt;
        double rx = det.x - px, ry = det.y - py;
        // Line of sight from where we saw it: u along it, (-uy, ux) across.
        double lx = det.x - det.camX, ly = det.y - det.camY, l = Math.hypot(lx, ly);
        double ux = l > 0 ? lx / l : 1, uy = l > 0 ? ly / l : 0;
        double along = rx * ux + ry * uy, across = -rx * uy + ry * ux;
        t.x = px + ALPHA_RANGE * along * ux - ALPHA_CROSS * across * uy;
        t.y = py + ALPHA_RANGE * along * uy + ALPHA_CROSS * across * ux;
        if (dt > 0) {
            t.vx += (BETA_RANGE * along * ux - BETA_CROSS * across * uy) / dt;
            t.vy += (BETA_RANGE * along * uy + BETA_CROSS * across * ux) / dt;
            double v = Math.hypot(t.vx, t.vy);
            if (v > MAX_SPEED_IN_PER_S) {
                t.vx *= MAX_SPEED_IN_PER_S / v;
                t.vy *= MAX_SPEED_IN_PER_S / v;
            }
        }
        t.updatedMs = now;
        t.lastSeenMs = now;
        t.hits++;
        t.nearX = det.nearX;
        t.nearY = det.nearY;
    }

    // ---------------------------------------------------------------- step 4: signs

    private void vote(MirrorFrame f, List<Detection> found) {
        for (MirrorFrame.Patch p : f.patches) {
            for (Detection det : found) {
                if (det.track == null || MirrorFrame.wrap(p.imageAngle - det.imgStart) >= det.imgSpan) continue;
                // The sign stands on the robot's face, about as far away as the face meets the floor.
                if (p.angularWidth * det.nearestIn < SIGN_MIN_WIDTH_IN) break;
                if (p.colour == Alliance.RED) det.track.redVotes++;
                else det.track.blueVotes++;
                break;
            }
        }
    }
}
