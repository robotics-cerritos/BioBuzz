package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Meet 2 TeleOp (Pedro 3)", group = "TeleOp")
public class Meet2Teleop extends OpMode {

    private Follower follower;

    private DcMotorEx launcher;
    private DcMotorEx intake;

    private boolean launcherOn = false;
    private boolean intakeOn = false;

    // Measured PIDF Constants and Target Velocity for Launcher
    private static final double LAUNCHER_TARGET_VELOCITY = 1400.0;
    private static final double TUNED_P = 12;
    private static final double TUNED_F = 9.0;

    private static final double INTAKE_POWER = 1.0;

    private Servo servo;

    private Servo leftArm;
    private Servo rightArm;

    private boolean armUp = false;

    // Angles are given for the LEFT arm; the right arm is mirrored automatically
    private static final double ARM_START_DEG = 90.0;   // left 6°, right 174°
    private static final double ARM_STOP_DEG  = 8.0;  // both 90°

    // Macro timing and state variables for Button A
    private ElapsedTime macroTimer = new ElapsedTime();
    private boolean macroRunning = false;
    private boolean gateOpened = false;

    // Timing thresholds (in seconds) — adjust these to tune your shot!
    private static final double SPINUP_TIME = 3.5; // Wait 2.0s for launcher to reach speed
    private static final double TOTAL_MACRO_TIME = 7; // Close gate & stop at 5.5s

    private static final double SERVO_START_POS = 0.505;   // closed / start position (must be 0.0 to 1.0)
    private static final double SERVO_OPEN_POS  = 0.530;   // open position

    // Converts degrees (0-180) to servo position (0.0-1.0)
    private double degToPos(double deg) {
        return Math.max(0.0, Math.min(1.0, deg / 180.0));
    }

    // Sets both arms; right servo is mirrored (180 - angle)
    private void setArms(double leftDeg) {
        leftArm.setPosition(degToPos(leftDeg));
        rightArm.setPosition(degToPos(180.0 - leftDeg));
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(0, 0, 0));

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // Configure launcher for encoder-based velocity control with PIDF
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

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {}

    @Override
    public void loop() {
        // --- 1. Drivetrain Control ---
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);

        if (gamepad1.startWasPressed()) {
            Pose current = follower.pose();
            follower.setPose(new Pose(current.x(), current.y(), Math.toRadians(0)));
        }

        if (!macroRunning) {
            double targetVelocity = launcherOn ? LAUNCHER_TARGET_VELOCITY : 0.0;
            launcher.setVelocity(targetVelocity);
        }

        // --- 3. Intake Control (Y button) ---
        if (gamepad1.rightBumperWasPressed()) {
            intakeOn = !intakeOn;
            intake.setPower(intakeOn ? INTAKE_POWER : 0);
        }

        // --- 3. Intake Control (Y button) ---
        if (gamepad1.leftBumperWasPressed()) {
            intakeOn = !intakeOn;
            intake.setPower(intakeOn ? -INTAKE_POWER : 0);
        }


        // --- 4. Button A Macro (Delayed Gate Sequence) ---
        // Stage 1: Press A -> Start launcher ONLY (keep gate closed)
        if (gamepad1.aWasPressed() && !macroRunning) {
            macroRunning = true;
            gateOpened = false;
            macroTimer.reset();

            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
            launcherOn = true;
        }

        // --- 4b. Arm Control (B button) ---
        if (gamepad1.xWasPressed()) {
            armUp = !armUp;
            setArms(armUp ? ARM_STOP_DEG : ARM_START_DEG);
        }

        // Stage 2: After SPINUP_TIME seconds -> Open servo gate
        if (macroRunning && !gateOpened && macroTimer.seconds() >= SPINUP_TIME) {
            servo.setPosition(SERVO_OPEN_POS);
            gateOpened = true;
        }

        // Stage 3: After TOTAL_MACRO_TIME seconds -> Close gate and stop launcher
        if (macroRunning && macroTimer.seconds() >= TOTAL_MACRO_TIME) {
            servo.setPosition(SERVO_START_POS);
            launcher.setVelocity(0.0);
            launcherOn = false;
            macroRunning = false;
            gateOpened = false;
        }

        // --- 5. Update & Telemetry ---
        follower.update();

        Pose pose = follower.pose();
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Macro Status", macroRunning ? (gateOpened ? "FIRING" : "SPINNING UP") + " (" + String.format("%.1f", macroTimer.seconds()) + "s)" : "IDLE");
        telemetry.addData("Launcher Status", launcherOn ? "ON" : "OFF");
        telemetry.addData("Actual Velocity", "%.2f", launcher.getVelocity());
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Arm", armUp ? "DOWN" : "UP");
        telemetry.update();
    }
}