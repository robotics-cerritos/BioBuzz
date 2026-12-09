package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Pedro3 Single Gamepad PIDF Tuner", group = "TeleOp")
public class Pedro3PIDTeleOp extends OpMode {

    // --- Flywheel Variables ---
    private DcMotorEx launcher;
    private double highVelocity = 1100.0;
    private double lowVelocity = 1050.0;
    private double curTargetVelocity = highVelocity;

    // Tuning Coefficients
    private double F = 0.0;
    private double P = 0.0;

    // Step sizes: 10.0, 1.0, 0.1, 0.01, 0.001
    private double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    private int stepIndex = 1; // Starts at 1.0

    private boolean launcherOn = false;

    // --- Servo Variables ---
    private Servo servo;
    private boolean servoOpen = false;
    private static final double SERVO_START_POS = 0.505;
    private static final double SERVO_OPEN_POS  = 0.530;

    @Override
    public void init() {

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        // Set launcher to RUN_USING_ENCODER for velocity PIDF control
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servo = hardwareMap.get(Servo.class, "servo");
        servo.setPosition(SERVO_START_POS);

        telemetry.addData("Status", "Single Gamepad Ready.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // --- 1. Drivetrain (Joysticks) ---

        // --- 2. Flywheel On/Off & Speed Toggle ---
        if (gamepad1.aWasPressed()) {
            launcherOn = !launcherOn;
        }

        if (gamepad1.yWasPressed()) {
            curTargetVelocity = (curTargetVelocity == highVelocity) ? lowVelocity : highVelocity;
        }

        // --- 3. Step Size Selection (Right Bumper replaces B button) ---
        if (gamepad1.rightBumperWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        double currentStep = stepSizes[stepIndex];

        // --- 4. Live PIDF Tuning (D-Pad) ---
        if (gamepad1.dpadLeftWasPressed())  { F -= currentStep; }
        if (gamepad1.dpadRightWasPressed()) { F += currentStep; }
        if (gamepad1.dpadUpWasPressed())    { P += currentStep; }
        if (gamepad1.dpadDownWasPressed())  { P -= currentStep; }

        // Send updated coefficients and velocity to the launcher
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0.0, 0.0, F);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        double target = launcherOn ? curTargetVelocity : 0.0;
        launcher.setVelocity(target);

        // --- 5. Servo Control ---
        if (gamepad1.xWasPressed()) {
            servoOpen = !servoOpen;
        }
        servo.setPosition(servoOpen ? SERVO_OPEN_POS : SERVO_START_POS);

        telemetry.addData("-------------------------", "-------------------------");
        telemetry.addData("Launcher Status", launcherOn ? "ON" : "OFF");
        telemetry.addData("Target Velocity", target);
        telemetry.addData("Actual Velocity", "%.2f", launcher.getVelocity());
        telemetry.addData("Error", "%.2f", target - launcher.getVelocity());
        telemetry.addData("-------------------------", "-------------------------");
        telemetry.addData("Tuned P", "%.4f", P);
        telemetry.addData("Tuned F", "%.4f", F);
        telemetry.addData("Step Size (RB)", "%.4f", currentStep);
        telemetry.addData("Servo", servoOpen ? "OPEN" : "CLOSED");
        telemetry.update();
    }
}