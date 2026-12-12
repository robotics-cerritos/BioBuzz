package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Recorder TeleOp: drive the auto route by hand and save a REC v1 CSV
 * to /sdcard/FIRST/recordings/ for the Record-to-Auto converter.
 *
 * Init:      gamepad1 dpad left/right = start spot, X = blue, B = red.
 * Running:   gamepad1 drives. BACK stops and saves. Auto-stops at 28 s.
 *            After saving, gamepad1 Y within 3 s deletes that file.
 * gamepad2 action buttons:
     *   A          LIFT_HIGH
     *   B          CLAW_OPEN
     *   X          LIFT_DOWN
     *   Y          INTAKE_ON
     *   dpad up    INTAKE_OFF
 */
@TeleOp(name = "Recorder", group = "Recorded")
public class Recorder extends OpMode {
    // Starting spots: measure each on the field in Pedro coordinates (inches, degrees)
    private static final String[] START_NAMES = {"close"};
    private static final Pose[] START_POSES = {
            new Pose(55.97, 7.97, Math.toRadians(90.0))
    };
    private static final String[] ACTIONS = {"LIFT_HIGH", "CLAW_OPEN", "LIFT_DOWN", "INTAKE_ON", "INTAKE_OFF"};

    private static final long SAMPLE_MS = 40;
    private static final long MAX_MS = 28000;
    private static final double DRIVE_SPEED = 0.7;

    private Follower follower;
    private Mechanisms mech;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime savedTimer = new ElapsedTime();
    private final List<String> rows = new ArrayList<>();
    private final boolean[] wasPressed = new boolean[ACTIONS.length];
    private int startIdx = 0;
    private boolean blue = true;
    private boolean recording = false;
    private boolean prevLeft = false, prevRight = false;
    private long lastSample = -SAMPLE_MS;
    private String lastEvent = "none";
    private String status = "";
    private File savedFile = null;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        mech = new Mechanisms(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_right && !prevRight) startIdx = (startIdx + 1) % START_POSES.length;
        if (gamepad1.dpad_left && !prevLeft) startIdx = (startIdx + START_POSES.length - 1) % START_POSES.length;
        prevRight = gamepad1.dpad_right;
        prevLeft = gamepad1.dpad_left;
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        telemetry.addData("Alliance (X blue, B red)", blue ? "BLUE" : "RED");
        telemetry.addData("Start (dpad left/right)", START_NAMES[startIdx]);
        telemetry.addData("Saves as", nextFile().getName());
        telemetry.addLine("Put the robot on its start mark, then press PLAY to record.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setStartingPose(START_POSES[startIdx]);
        follower.update();
        follower.startTeleopDrive();
        rows.clear();
        recording = true;
        runTimer.reset();
        lastSample = -SAMPLE_MS;
    }

    @Override
    public void loop() {
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y * DRIVE_SPEED,
                -gamepad1.left_stick_x * DRIVE_SPEED,
                -gamepad1.right_stick_x * DRIVE_SPEED,
                true);
        follower.update();
        mech.update();
        long t = (long) runTimer.milliseconds();

        if (recording) {
            for (int i = 0; i < ACTIONS.length; i++) {
                boolean now = pressed(i);
                if (now && !wasPressed[i]) {
                    mech.start(ACTIONS[i]);
                    addRow(t, ACTIONS[i]);
                    lastEvent = ACTIONS[i];
                }
                wasPressed[i] = now;
            }
            if (t - lastSample >= SAMPLE_MS) {
                addRow(t, "");
                lastSample = t;
            }
            if (t >= MAX_MS || gamepad1.back) save();
        } else if (savedFile != null && savedTimer.seconds() < 3 && gamepad1.y) {
            status = savedFile.delete() ? "Deleted " + savedFile.getName() : "Could not delete " + savedFile.getName();
            savedFile = null;
        }

        telemetry.addData("Recording", recording ? String.format(Locale.US, "%.1f s left", (MAX_MS - t) / 1000.0) : "stopped");
        telemetry.addData("Rows", rows.size());
        telemetry.addData("Pose", String.format(Locale.US, "%.1f, %.1f, %.0f deg",
                follower.getPose().getX(), follower.getPose().getY(), Math.toDegrees(follower.getPose().getHeading())));
        telemetry.addData("Last action", lastEvent);
        if (!status.isEmpty()) telemetry.addLine(status);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (recording) save();
    }

    private void addRow(long t, String event) {
        Pose p = follower.getPose();
        rows.add(String.format(Locale.US, "%d,%.2f,%.2f,%.2f,%s",
                t, p.getX(), p.getY(), Math.toDegrees(p.getHeading()), event));
    }

    private void save() {
        recording = false;
        File file = nextFile();
        file.getParentFile().mkdirs();
        try (FileWriter w = new FileWriter(file)) {
            w.write("# FTC15305 REC v1\n");
            w.write("# name=" + file.getName().replace(".csv", "") + "\n");
            w.write("# alliance=" + (blue ? "BLUE" : "RED") + "\n");
            w.write("# start=" + START_NAMES[startIdx].toUpperCase(Locale.US) + "\n");
            w.write("# recorded=" + new SimpleDateFormat("yyyy-MM-dd'T'HH:mm", Locale.US).format(new Date()) + "\n");
            w.write("t_ms,x,y,h_deg,event\n");
            for (String r : rows) w.write(r + "\n");
            savedFile = file;
            savedTimer.reset();
            status = "Saved " + file.getName() + " (" + rows.size() + " rows). Y within 3 s deletes it.";
        } catch (IOException e) {
            status = "Save failed: " + e.getMessage();
        }
    }

    private File nextFile() {
        File dir = new File(AppUtil.FIRST_FOLDER, "recordings");
        String base = (blue ? "blue" : "red") + "_" + START_NAMES[startIdx] + "_v";
        int v = 1;
        while (new File(dir, base + v + ".csv").exists()) v++;
        return new File(dir, base + v + ".csv");
    }

    private boolean pressed(int i) {
        switch (i) {
            case 0: return gamepad2.a;
            case 1: return gamepad2.b;
            case 2: return gamepad2.x;
            case 3: return gamepad2.y;
            case 4: return gamepad2.dpad_up;
            default: return false;
        }
    }
}
