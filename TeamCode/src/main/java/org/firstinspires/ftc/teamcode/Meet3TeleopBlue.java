package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Meet 3 TeleOp (Blue)", group = "TeleOp")
public class Meet3TeleopBlue extends OpMode {

    private Follower follower;
    private Limelight3A limelight;

    private DcMotorEx launcher;
    private DcMotorEx intake;

    private boolean launcherOn = false;
    private boolean intakeOn = false;

    // Measured PIDF Constants and Fallback / Base Velocity for Launcher
    private static final double LAUNCHER_TARGET_VELOCITY = 1100.0;
    // Scale ready threshold relative to LAUNCHER_READY_VELOCITY / LAUNCHER_TARGET_VELOCITY
    private static final double LAUNCHER_READY_VELOCITY  = 1130.0;
    private static final double READY_VELOCITY_RATIO     = LAUNCHER_READY_VELOCITY / LAUNCHER_TARGET_VELOCITY;
    private static final double TUNED_P = 127.6;
    private static final double TUNED_F = 18.1;

    // Replace with your tested {distanceInches, launcherTicksPerSec} pairs (sorted low to high)
    private static final double[][] VELOCITY_TABLE = {
            {9.0, 1050.0},
            {15.0, 1100.0},
            {20.0, 1050},
            {25.0, 1175},
            {32.0, 1175.0},
            {33, 1130.0},
            {42.0 , 1250}
    };

    private static final double METERS_TO_INCHES = 39.3701;
    private static final double INTAKE_POWER = 1.0;

    private Servo servo;
    private Servo leftArm;
    private Servo rightArm;

    private boolean armUp = false;

    // Angles are given for the LEFT arm; the right arm is mirrored automatically
    private static final double ARM_START_DEG = 90.0;
    private static final double ARM_STOP_DEG  = 10.0;
    // Trigger hysteresis thresholds to prevent flicker
    private static final double TRIGGER_PRESS_THRESHOLD = 0.50;
    private static final double TRIGGER_RESET_THRESHOLD = 0.15;
    private boolean rightTriggerArmed = true;
    private boolean leftTriggerArmed = true;

    // Macro timing and state variables for Button A
    private ElapsedTime gateTimer = new ElapsedTime();
    private boolean macroRunning = false;
    private boolean gateOpened = false;

    private static final double GATE_OPEN_DURATION = 4.0;

    private static final double SERVO_START_POS = 0.475;
    private static final double SERVO_OPEN_POS  = 0.530;

    // Range & shot velocity tracking
    private double lastKnownRangeInches = -1.0;
    private double activeShotVelocity = LAUNCHER_TARGET_VELOCITY;

    // --- Limelight AprilTag Tracking Constants ---
    // Side 0 = scoring, side 1 = audience. Each entry is that side's middle pair.
    private static final int[][] SIDE_TAGS = {
            {43, 44},
            {39, 40}
    };
    private static final String[] SIDE_NAMES = {"SCORING (43/44)", "AUDIENCE (39/40)"};

    // [side][tag]: TX (deg) you read from that tag when aimed at the center of its pair
    private static final double[][] TAG_AIM_OFFSET_DEG = {
            {-4.5, -4.5},   // scoring
            {-4.5, -4.5}    // audience
    };

    // [side][tag]: inches added to that tag's measured range
    private static final double[][] TAG_RANGE_OFFSET_IN = {
            {0.0, 0.0},     // scoring
            {0.0, 0.0}      // audience
    };

    private int activeSide = 0;

    private static final double KP = 0.02;
    private static final double MIN_POWER = 0.08;
    private static final double MAX_POWER = 0.4;
    private static final double TOLERANCE_DEG = 1.0;
    // Note: Pedro Pathing uses positive rx = counter-clockwise (left),
    // whereas your raw motor test used positive = clockwise (right).
    // Flip between -1.0 and 1.0 if the robot turns away from the tag.
    private static final double TURN_DIRECTION = -1.0;

    private double degToPos(double deg) {
        return Math.max(0.0, Math.min(1.0, deg / 180.0));
    }

    private void setArms(double leftDeg) {
        leftArm.setPosition(degToPos(leftDeg));
        rightArm.setPosition(degToPos(180.0 - leftDeg));
    }

    // Returns the index of the tag within the given side's pair, or -1 if it isn't one of them
    private int tagIndex(int side, int id) {
        int[] tags = SIDE_TAGS[side];
        for (int i = 0; i < tags.length; i++) {
            if (tags[i] == id) return i;
        }
        return -1;
    }

    // Switches the active side and clears the stale range from the other side
    private void switchSide(int side) {
        if (side != activeSide) {
            activeSide = side;
            lastKnownRangeInches = -1.0;
        }
    }

    private double interpolateVelocity(double distanceInches) {
        if (distanceInches <= VELOCITY_TABLE[0][0]) {
            return VELOCITY_TABLE[0][1];
        }
        int last = VELOCITY_TABLE.length - 1;
        if (distanceInches >= VELOCITY_TABLE[last][0]) {
            return VELOCITY_TABLE[last][1];
        }

        for (int i = 0; i < last; i++) {
            double d0 = VELOCITY_TABLE[i][0];
            double v0 = VELOCITY_TABLE[i][1];
            double d1 = VELOCITY_TABLE[i + 1][0];
            double v1 = VELOCITY_TABLE[i + 1][1];

            if (distanceInches >= d0 && distanceInches <= d1) {
                double t = (distanceInches - d0) / (d1 - d0);
                return v0 + t * (v1 - v0);
            }
        }
        return LAUNCHER_TARGET_VELOCITY;
    }

    private double computeRangeVelocity() {
        return (lastKnownRangeInches > 0.0)
                ? interpolateVelocity(lastKnownRangeInches)
                : LAUNCHER_TARGET_VELOCITY;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        // Initialize Limelight3A
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(TUNED_P, 0.0, 0.0, TUNED_F);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servo = hardwareMap.get(Servo.class, "servo");
        servo.setPosition(SERVO_START_POS);

        leftArm = hardwareMap.get(Servo.class, "left_arm");
        rightArm = hardwareMap.get(Servo.class, "right_arm");
        setArms(ARM_START_DEG);

        telemetry.setMsTransmissionInterval(11);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {}

    @Override
    public void loop() {
        // --- 1. Vision: track both middle tags of whichever side is in view ---
        LLResult result = limelight.getLatestResult();
        double autoTurnPower = 0.0;

        int[] seen = new int[2];
        int[] rangeCount = new int[2];
        double[] errorSum = new double[2];
        double[] rangeSum = new double[2];
        StringBuilder[] ids = {new StringBuilder(), new StringBuilder()};

        if (result != null && result.isValid()) {
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                for (int s = 0; s < 2; s++) {
                    int idx = tagIndex(s, f.getFiducialId());
                    if (idx < 0) continue;

                    seen[s]++;
                    ids[s].append(f.getFiducialId()).append(" ");
                    errorSum[s] += f.getTargetXDegrees() - TAG_AIM_OFFSET_DEG[s][idx];

                    Pose3D p = f.getRobotPoseTargetSpace();
                    if (p != null && p.getPosition() != null) {
                        double r = Math.hypot(p.getPosition().x, p.getPosition().y) * METERS_TO_INCHES;
                        rangeSum[s] += r + TAG_RANGE_OFFSET_IN[s][idx];
                        rangeCount[s]++;
                    }
                }
            }
        }

        // Auto-select side: whichever pair has more tags in view. Tie or nothing seen -> keep current side.
        if (seen[0] > seen[1]) {
            switchSide(0);
        } else if (seen[1] > seen[0]) {
            switchSide(1);
        }

        boolean targetFound = seen[activeSide] > 0;
        double aimError = targetFound ? errorSum[activeSide] / seen[activeSide] : 0.0;
        String seenIds = ids[activeSide].toString();
        if (rangeCount[activeSide] > 0) {
            lastKnownRangeInches = rangeSum[activeSide] / rangeCount[activeSide];
        }

        if (targetFound && Math.abs(aimError) > TOLERANCE_DEG) {
            double rawTurn = aimError * KP;
            rawTurn = Math.signum(rawTurn) * Math.max(Math.abs(rawTurn), MIN_POWER);
            rawTurn = Range.clip(rawTurn, -MAX_POWER, MAX_POWER);
            autoTurnPower = rawTurn * TURN_DIRECTION;
        }

        // --- 2. Drivetrain Control (Hold Right Bumper to Auto-Aim Rotation) ---
        double rxInput = -gamepad1.right_stick_x;
        if (gamepad1.right_bumper) {
            rxInput = targetFound ? autoTurnPower : 0.0;
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                rxInput,
                follower.pose().heading()
        );
        follower.manual(powers);

        if (gamepad1.startWasPressed()) {
            Pose current = follower.pose();
            follower.setPose(new Pose(current.x(), current.y(), Math.toRadians(0)));
        }

        if (!macroRunning) {
            double targetVelocity = launcherOn ? computeRangeVelocity() : 0.0;
            launcher.setVelocity(targetVelocity);
        }

        // --- 3. Intake Control (Right Trigger = Forward, Left Trigger = Reverse) ---
        if (gamepad1.right_trigger < TRIGGER_RESET_THRESHOLD) {
            rightTriggerArmed = true;
        }
        if (gamepad1.left_trigger < TRIGGER_RESET_THRESHOLD) {
            leftTriggerArmed = true;
        }

        if (gamepad1.right_trigger > TRIGGER_PRESS_THRESHOLD && rightTriggerArmed) {
            intakeOn = !intakeOn;
            intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
            rightTriggerArmed = false;
        }

        if (gamepad1.left_trigger > TRIGGER_PRESS_THRESHOLD && leftTriggerArmed) {
            intakeOn = !intakeOn;
            intake.setPower(intakeOn ? -INTAKE_POWER : 0.0);
            leftTriggerArmed = false;
        }

        // --- 4. Button A Macro (Range-Scaled Velocity + 4s Gate Sequence) ---
        if (gamepad1.aWasPressed() && !macroRunning) {
            macroRunning = true;
            gateOpened = false;
            activeShotVelocity = computeRangeVelocity();

            launcher.setVelocity(activeShotVelocity);
            launcherOn = true;
        }

        // --- 4b. Arm Control (X button) ---
        if (gamepad1.xWasPressed()) {
            armUp = !armUp;
            setArms(armUp ? ARM_STOP_DEG : ARM_START_DEG);
        }

        if (macroRunning && !gateOpened) {
            activeShotVelocity = computeRangeVelocity();
            launcher.setVelocity(activeShotVelocity);
        }

        double currentVelocity = Math.abs(launcher.getVelocity());
        double readyThreshold = activeShotVelocity * READY_VELOCITY_RATIO;

        if (macroRunning && !gateOpened && currentVelocity >= readyThreshold) {
            servo.setPosition(SERVO_OPEN_POS);
            gateTimer.reset();
            gateOpened = true;
        }

        if (macroRunning && gateOpened && gateTimer.seconds() >= GATE_OPEN_DURATION) {
            servo.setPosition(SERVO_START_POS);
            launcher.setVelocity(0.0);
            launcherOn = false;
            macroRunning = false;
            gateOpened = false;
        }

        // --- 5. Update & Telemetry ---
        follower.update();

        Pose pose = follower.pose();
        String macroStatus = "IDLE";
        if (macroRunning) {
            macroStatus = gateOpened
                    ? String.format("FIRING (%.1fs / %.1fs)", gateTimer.seconds(), GATE_OPEN_DURATION)
                    : "SPINNING UP";
        }

        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Range (in)", lastKnownRangeInches > 0 ? "%.1f" : "NONE", lastKnownRangeInches);
        telemetry.addData("Target Side (auto)", SIDE_NAMES[activeSide]);
        telemetry.addData(
                "Tracked Tags",
                targetFound ? String.format("%s(err: %.2f deg)", seenIds, aimError) : "NONE IN VIEW"
        );
        telemetry.addData(
                "Auto-Aim (Hold RB)",
                gamepad1.right_bumper
                        ? (targetFound && Math.abs(aimError) <= TOLERANCE_DEG ? "ALIGNED" : "ACTIVE")
                        : "OFF"
        );
        telemetry.addData("Macro Status", macroStatus);
        telemetry.addData("Shot Target / Actual", "%.0f / %.1f", macroRunning ? activeShotVelocity : (launcherOn ? computeRangeVelocity() : 0.0), currentVelocity);
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Arm", armUp ? "DOWN" : "UP");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
