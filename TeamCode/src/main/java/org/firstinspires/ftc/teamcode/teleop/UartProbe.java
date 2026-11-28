package org.firstinspires.ftc.teamcode.teleop;

import android.system.Os;
import android.system.StructStat;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.usb.serial.SerialPort;

import org.firstinspires.ftc.robotcore.internal.hardware.android.AndroidBoard;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileReader;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import java.util.regex.Pattern;

/**
 * Finds out which of the Control Hub's serial ports team code can use, for a LiDAR or radar on
 * the UART header. Nothing needs to be plugged in.
 *
 * <p>For every hardware serial device in {@code /dev} it shows the permissions, whether this app
 * can open it (a real read-only open, so SELinux counts too, not just the file mode), and whether
 * the kernel uses it as its console ({@code console=} in {@code /proc/cmdline}). The app's own
 * user and groups are on the top line, to compare with each port's owner and group.
 *
 * <p>Safety: it never writes to any port. It never opens the port the SDK uses to talk to the
 * built-in REV hub ({@code AndroidBoard.getUartLocation()}): reading from that would steal the
 * hub's replies. The opens run on a worker thread with a timeout, because opening a serial port
 * can block.
 *
 * <p>With a sensor wired to the header: dpad up/down picks a port, A cycles the baud rate, and X
 * listens for one second and shows how many bytes arrived plus the first few. Listening sets the
 * port's baud rate through the SDK's {@code SerialPort}; it still never transmits.
 *
 * <p>A diagnostic, deliberately outside the {@code Robot} loop contract: nothing else runs.
 */
@TeleOp(name = "Test: UART Probe", group = "BIOBUZZ Test")
public class UartProbe extends LinearOpMode {

    /** Hardware serial devices: 8250/Rockchip (ttyS), Rockchip's debug console (ttyFIQ), Qualcomm (ttyHS, ttyMSM), PL011 (ttyAMA), USB serial. */
    private static final Pattern SERIAL = Pattern.compile("tty(S|FIQ|HS|MSM|AMA|USB|ACM)\\d+");
    private static final int[] BAUDS = {115200, 230400, 256000, 460800, 921600};
    private static final long OPEN_TIMEOUT_MS = 500;
    private static final long LISTEN_MS = 1000;
    private static final int SHOW_BYTES = 16;

    private static final class Port {
        final String path;
        final String name;
        String mode = "?";
        String owner = "?";
        boolean sdkHubLink;
        boolean console;
        String open = "not tried";
        volatile String listen = "";
        Port(File f) { path = f.getAbsolutePath(); name = f.getName(); }
    }

    private final ExecutorService worker = Executors.newCachedThreadPool(r -> {
        Thread t = new Thread(r, "uart-probe");
        t.setDaemon(true);
        return t;
    });

    @Override
    public void runOpMode() {
        String lynx = lynxUartPath();
        String cmdline = firstLine("/proc/cmdline");
        String consoles = consoleNames(cmdline);
        String me = "uid " + android.os.Process.myUid() + ", groups " + procSelfGroups();

        telemetry.addLine("Scanning /dev…");
        telemetry.update();
        List<Port> ports = scan(lynx, consoles);

        int sel = firstOpenable(ports);
        int baud = 1; // 230400, the T-Mini's rate
        Future<?> listening = null;
        boolean upWas = false, downWas = false, aWas = false, xWas = false;

        while (!isStopRequested()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, a = gamepad1.a, x = gamepad1.x;
            if (!ports.isEmpty()) {
                if (up && !upWas) sel = (sel + ports.size() - 1) % ports.size();
                if (down && !downWas) sel = (sel + 1) % ports.size();
            }
            if (a && !aWas) baud = (baud + 1) % BAUDS.length;
            if (x && !xWas && !ports.isEmpty() && (listening == null || listening.isDone())) {
                Port p = ports.get(sel);
                if (p.sdkHubLink) p.listen = "refused: this is the SDK's link to the built-in REV hub";
                else listening = listen(p, BAUDS[baud]);
            }
            upWas = up; downWas = down; aWas = a; xWas = x;

            telemetry.addLine("App: " + me);
            telemetry.addLine("SDK hub link: " + (lynx == null ? "unknown" : lynx));
            telemetry.addLine("Kernel console: " + (consoles.isEmpty() ? (cmdline == null ? "unknown (/proc/cmdline unreadable)" : "none set") : consoles));
            telemetry.addLine("");
            if (ports.isEmpty()) telemetry.addLine("No hardware serial devices found in /dev.");
            for (int i = 0; i < ports.size(); i++) {
                Port p = ports.get(i);
                String tags = (p.sdkHubLink ? " [SDK hub link]" : "") + (p.console ? " [console]" : "");
                telemetry.addLine((i == sel ? "▶ " : "  ") + p.path + tags);
                telemetry.addLine("    " + p.mode + " " + p.owner + " · open: " + p.open);
                if (!p.listen.isEmpty()) telemetry.addLine("    listen: " + p.listen);
            }
            telemetry.addLine("");
            telemetry.addLine("dpad ↑/↓ pick · A baud " + BAUDS[baud] + " · X listen " + LISTEN_MS + " ms");
            telemetry.update();
            sleep(50); // a diagnostic with nothing else running; no loop contract to keep
        }
        worker.shutdownNow();
    }

    // ---------------------------------------------------------------- scanning

    private List<Port> scan(String lynx, String consoles) {
        List<Port> ports = new ArrayList<>();
        File[] all = new File("/dev").listFiles();
        if (all == null) return ports;
        Arrays.sort(all);
        for (File f : all) {
            if (!SERIAL.matcher(f.getName()).matches()) continue;
            Port p = new Port(f);
            p.sdkHubLink = lynx != null && lynx.equals(p.path);
            p.console = (" " + consoles + " ").contains(" " + p.name + " ");
            try {
                StructStat st = Os.stat(p.path);
                p.mode = modeString(st.st_mode);
                p.owner = st.st_uid + ":" + st.st_gid;
            } catch (Exception e) {
                p.mode = "stat failed (" + e.getMessage() + ")";
            }
            p.open = p.sdkHubLink ? "skipped (in use by the SDK)" : tryOpen(p.path);
            ports.add(p);
        }
        return ports;
    }

    /** A read-only open and immediate close, off this thread in case the open blocks. */
    private String tryOpen(String path) {
        Future<String> f = worker.submit(() -> {
            try (FileInputStream in = new FileInputStream(path)) {
                return "OK (read)" + (new File(path).canWrite() ? ", writable" : ", not writable");
            }
        });
        try {
            return f.get(OPEN_TIMEOUT_MS, TimeUnit.MILLISECONDS);
        } catch (TimeoutException e) {
            f.cancel(true);
            return "timed out (open blocked)";
        } catch (ExecutionException e) {
            Throwable c = e.getCause();
            return "DENIED: " + (c == null ? e.getMessage() : c.getMessage());
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return "interrupted";
        }
    }

    private static int firstOpenable(List<Port> ports) {
        for (int i = 0; i < ports.size(); i++) if (ports.get(i).open.startsWith("OK")) return i;
        return 0;
    }

    // ---------------------------------------------------------------- listening

    /** Opens the port at {@code baud} and counts bytes for {@link #LISTEN_MS}. Never writes. */
    private Future<?> listen(Port p, int baud) {
        p.listen = "listening at " + baud + "…";
        return worker.submit(() -> {
            SerialPort sp = null;
            try {
                sp = new SerialPort(new File(p.path), baud);
                InputStream in = sp.getInputStream();
                byte[] buf = new byte[4096], first = new byte[SHOW_BYTES];
                int total = 0, kept = 0;
                long end = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(LISTEN_MS);
                while (System.nanoTime() < end && !Thread.currentThread().isInterrupted()) {
                    int avail = in.available();
                    if (avail <= 0) { Thread.sleep(5); continue; }
                    int n = in.read(buf, 0, Math.min(avail, buf.length));
                    if (n <= 0) continue;
                    for (int i = 0; i < n && kept < SHOW_BYTES; i++) first[kept++] = buf[i];
                    total += n;
                }
                p.listen = String.format(Locale.US, "%d bytes in %d ms at %d baud%s", total, LISTEN_MS, baud,
                        total == 0 ? " (nothing: no sensor, wrong pins or wrong baud)" : ": " + hex(first, kept));
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                p.listen = "interrupted";
            } catch (Exception e) {
                p.listen = "FAILED: " + e.getMessage();
            } finally {
                if (sp != null) sp.close();
            }
        });
    }

    // ---------------------------------------------------------------- helpers

    private static String lynxUartPath() {
        try {
            return AndroidBoard.getInstance().getUartLocation().getAbsolutePath();
        } catch (Throwable t) {
            return null; // not a Control Hub, or the internal API changed
        }
    }

    /** The device names in every {@code console=} entry, e.g. {@code "ttyFIQ0"}. */
    private static String consoleNames(String cmdline) {
        if (cmdline == null) return "";
        StringBuilder sb = new StringBuilder();
        for (String arg : cmdline.trim().split("\\s+")) {
            if (!arg.startsWith("console=")) continue;
            String dev = arg.substring("console=".length()).split(",")[0];
            if (sb.length() > 0) sb.append(' ');
            sb.append(dev);
        }
        return sb.toString();
    }

    private static String procSelfGroups() {
        try (BufferedReader r = new BufferedReader(new FileReader("/proc/self/status"))) {
            for (String line; (line = r.readLine()) != null; ) {
                if (line.startsWith("Groups:")) return line.substring("Groups:".length()).trim();
            }
        } catch (IOException ignored) {
        }
        return "?";
    }

    private static String firstLine(String path) {
        try (BufferedReader r = new BufferedReader(new FileReader(path))) {
            return r.readLine();
        } catch (IOException e) {
            return null;
        }
    }

    /** {@code crw-rw----} style, from {@code st_mode}. */
    private static String modeString(int mode) {
        char type = (mode & 0170000) == 0020000 ? 'c' : (mode & 0170000) == 0120000 ? 'l' : '-';
        String rwx = "rwxrwxrwx";
        StringBuilder sb = new StringBuilder().append(type);
        for (int i = 0; i < 9; i++) sb.append((mode & (1 << (8 - i))) != 0 ? rwx.charAt(i) : '-');
        return sb.toString();
    }

    private static String hex(byte[] b, int n) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < n; i++) sb.append(String.format(Locale.US, "%02X ", b[i] & 0xFF));
        return sb.toString().trim();
    }
}
