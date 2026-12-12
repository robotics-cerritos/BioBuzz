package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;


@Autonomous(name = "TripleTipAuto", group = "Autonomous")
public class TripleTipAuto extends LinearOpMode {


    private DcMotor front_left_drive;
    private DcMotor back_left_drive;
    private DcMotor front_right_drive;
    private DcMotor back_right_drive;


    // Mechanism variables
    private DcMotorEx launcher;
    private Servo servo;

    private Limelight3A limelight; // Add this here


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


//            telemetry.update();
//            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
//            sleep(3000);
//
//
//
//            // Step 2: Open the servo gate to launch the balls
//            telemetry.addData("Status", "Opening gate");
//            telemetry.update();
//            servo.setPosition(SERVO_OPEN_POS);
//            sleep(5000); // Keep open for 5 seconds
//
//
//            // Step 3: Close the servo gate and stop the launcher
//            telemetry.addData("Status", "Closing gate & stopping launcher");
//            telemetry.update();
//            servo.setPosition(SERVO_START_POS);
//            launcher.setVelocity(0.0);


            // Step 4: Move backward for 1000 ms
//            telemetry.addData("Status", "Moving Backward 1000 ms");
//            telemetry.update();
//
//            // Number 1
//            sleep(2000);
//            front_left_drive.setPower(-0.5);
//            back_left_drive.setPower(-0.5);
//            front_right_drive.setPower(-0.5);
//            back_right_drive.setPower(-0.5);
//            sleep(400);
//
//
//            // Stop briefly
//            front_left_drive.setPower(0);
//            back_left_drive.setPower(0);
//            front_right_drive.setPower(0);
//            back_right_drive.setPower(0);
//            sleep(500);



//            // Number 2
//// Step 5: Right Turn
            telemetry.addData("Status", "Right Turn 700 ms");
            telemetry.update();

            testMecanum(0.50);
            testMecanum(0.475);
            testMecanum(0.450);
            testMecanum(0.425);
            testMecanum(0.40);

//
//            // Number 3
//// Step 6: Move Back a little
//            telemetry.addData("Status", "Moving Backward A Little");
//            telemetry.update();
//
//            front_left_drive.setPower(-0.5);
//            back_left_drive.setPower(-0.5);
//            front_right_drive.setPower(-0.5);
//            back_right_drive.setPower(-0.5);
//            sleep(1100);
//
//
//            // Stop briefly
//            front_left_drive.setPower(0);
//            back_left_drive.setPower(0);
//            front_right_drive.setPower(0);
//            back_right_drive.setPower(0);
//            sleep(200);
//
//            // Number 4
//// Step 7: Right left Back
//            telemetry.addData("Status", "Right Left Back 700 ms");
//            telemetry.update();
//
//
//            front_left_drive.setPower(0.5);
//            back_left_drive.setPower(0.5);
//            front_right_drive.setPower(-0.5);
//            back_right_drive.setPower(-0.5);
//            sleep(340);
//
//
//            // Stop briefly
//            front_left_drive.setPower(0);
//            back_left_drive.setPower(0);
//            front_right_drive.setPower(0);
//            back_right_drive.setPower(0);
//            sleep(200);
//
//            // Number 5
//// Step 8: Turn Back Final
//            telemetry.addData("Status", "Turn Back Final");
//            telemetry.update();
//
//
//            front_left_drive.setPower(-0.5);
//            back_left_drive.setPower(-0.5);
//            front_right_drive.setPower(-0.5);
//            back_right_drive.setPower(-0.5);
//            sleep(1600);
//
//            // Number 6
//            // Step 5: Right Turn
//            telemetry.addData("Status", "Last Right");
//            telemetry.update();
//
//
//            front_left_drive.setPower(-0.5);
//            back_left_drive.setPower(-0.5);
//            front_right_drive.setPower(0.5);
//            back_right_drive.setPower(0.5);
//            sleep(340);
//
//
//            // Stop briefly
//            front_left_drive.setPower(0);
//            back_left_drive.setPower(0);
//            front_right_drive.setPower(0);
//            back_right_drive.setPower(0);
//            sleep(200);
//
//            // Number 7
//// Step 6: Move Back a little
//            telemetry.addData("Status", "Move Back More");
//            telemetry.update();
//
//
//            front_left_drive.setPower(-0.5);
//            back_left_drive.setPower(-0.5);
//            front_right_drive.setPower(-0.5);
//            back_right_drive.setPower(-0.5);
//            sleep(450);
//
//            // Stop briefly
//            front_left_drive.setPower(0);
//            back_left_drive.setPower(0);
//            front_right_drive.setPower(0);
//            back_right_drive.setPower(0);
//            sleep(1000);


            telemetry.addData("Status", "Complete");
            telemetry.update();
        }
    }
    private void testMecanum(double power){
        //Iteration 1: Right
        front_left_drive.setPower(power);
        back_left_drive.setPower(-0.5);
        front_right_drive.setPower(-1 * power);
        back_right_drive.setPower(0.5);
        sleep(3500);

        // Stop briefly
        front_left_drive.setPower(0);
        back_left_drive.setPower(0);
        front_right_drive.setPower(0);
        back_right_drive.setPower(0);
        sleep(1200);

        //Iteration 1: Left
        front_left_drive.setPower(-1 * power);
        back_left_drive.setPower(0.5);
        front_right_drive.setPower(power);
        back_right_drive.setPower(-0.5);
        sleep(3500);

        // Stop briefly
        front_left_drive.setPower(0);
        back_left_drive.setPower(0);
        front_right_drive.setPower(0);
        back_right_drive.setPower(0);
        sleep(1200);
    }
}

