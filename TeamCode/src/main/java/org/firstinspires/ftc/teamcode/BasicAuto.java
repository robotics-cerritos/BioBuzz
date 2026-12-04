package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Basic Forward and Back with Launch", group = "Autonomous")
public class BasicAuto extends LinearOpMode {

    private DcMotor front_left_drive;
    private DcMotor back_left_drive;
    private DcMotor front_right_drive;
    private DcMotor back_right_drive;

    // Mechanism variables
    private DcMotorEx launcher;
    private Servo servo;

    // Measured PIDF Constants and Target Velocity
    private static final double LAUNCHER_TARGET_VELOCITY = 1390.0; // Matches your highVelocity from tuner
    private static final double TUNED_P = 81;
    private static final double TUNED_F = 5.0;

    private static final double SERVO_START_POS = .08;  // closed / start position
    private static final double SERVO_OPEN_POS  = 0.2;   // open position

    @Override
    public void runOpMode() {
        // Initialize drive motors from hardware map
        front_left_drive = hardwareMap.get(DcMotor.class, "front_left_drive");
        front_right_drive = hardwareMap.get(DcMotor.class, "front_right_drive");
        back_left_drive = hardwareMap.get(DcMotor.class, "back_left_drive");
        back_right_drive = hardwareMap.get(DcMotor.class, "back_right_drive");

        // Initialize launcher and servo from hardware map
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        servo = hardwareMap.get(Servo.class, "servo");

        // Configure motor directions
        front_left_drive.setDirection(DcMotor.Direction.REVERSE);
        front_right_drive.setDirection(DcMotor.Direction.FORWARD);
        back_left_drive.setDirection(DcMotor.Direction.REVERSE);
        back_right_drive.setDirection(DcMotor.Direction.FORWARD);

        // Configure launcher settings with encoder and PIDF coefficients
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(TUNED_P, 0.0, 0.0, TUNED_F);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Ensure servo starts in the closed position
        servo.setPosition(SERVO_START_POS);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        if (opModeIsActive()) {
            // Step 1: Start the launcher at target velocity and wait 3 seconds to spin up
            telemetry.addData("Status", "Spinning up launcher (PIDF)");
            telemetry.update();
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
            sleep(3000);

            // Step 2: Open the servo gate to launch the balls
            telemetry.addData("Status", "Opening gate");
            telemetry.update();
            servo.setPosition(SERVO_OPEN_POS);
            sleep(5000); // Keep open for 5 seconds

            // Step 3: Close the servo gate and stop the launcher
            telemetry.addData("Status", "Closing gate & stopping launcher");
            telemetry.update();
            servo.setPosition(SERVO_START_POS);
            launcher.setVelocity(0.0);

            // Step 4: Move backward for 1000 ms
            telemetry.addData("Status", "Moving Backward 1000 ms");
            telemetry.update();

            sleep(3000);
            front_left_drive.setPower(-0.5);
            back_left_drive.setPower(-0.5);
            front_right_drive.setPower(-0.5);
            back_right_drive.setPower(-0.5);
            sleep(1000);

            // Stop briefly
            front_left_drive.setPower(0);
            back_left_drive.setPower(0);
            front_right_drive.setPower(0);
            back_right_drive.setPower(0);
            sleep(500);

            telemetry.addData("Status", "Complete");
            telemetry.update();
        }
    }
}
