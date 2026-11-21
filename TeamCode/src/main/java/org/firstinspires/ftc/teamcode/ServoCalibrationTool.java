package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Dual Servo Calibration Tool", group = "Calibration")
public class ServoCalibrationTool extends LinearOpMode {

    private Servo servoLeft;
    private Servo servoRight;

    @Override
    public void runOpMode() {
        // Initialize hardware mapping
        servoLeft = hardwareMap.get(Servo.class, "left_arm");
        servoRight = hardwareMap.get(Servo.class, "right_arm");

        // Calibration angle variables (starting at a neutral 90 degrees)
        double angleLeft = 90.0;
        double angleRight = 90.0;

        // Toggle state tracking
        boolean selectingLeft = true; // true = adjusting Left servo, false = adjusting Right servo
        boolean aWasPressed = false;  // prevents rapid toggling while holding down Button A

        telemetry.addData("Status", "Initialized. Press Start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // --- 1. HANDLE BUTTON A TOGGLE (WITH DEBOUNCING) ---
            if (gamepad1.a && !aWasPressed) {
                selectingLeft = !selectingLeft; // Flip the active selection
            }
            aWasPressed = gamepad1.a; // Save current state for next loop iteration

            // --- 2. ADJUST ACTIVE SERVO WITH D-PAD ---
            if (selectingLeft) {
                if (gamepad1.dpad_up) {
                    angleLeft = Math.min(180.0, angleLeft + 1.0);
                } else if (gamepad1.dpad_down) {
                    angleLeft = Math.max(0.0, angleLeft - 1.0);
                }
            } else {
                if (gamepad1.dpad_up) {
                    angleRight = Math.min(180.0, angleRight + 1.0);
                } else if (gamepad1.dpad_down) {
                    angleRight = Math.max(0.0, angleRight - 1.0);
                }
            }

            // --- 3. APPLY POSITIONS TO BOTH SERVOS ---
            // Parameters: (Servo, Direction, Angle, HardwareReverse, MathReverse)
            applyCalibration(servoLeft, Servo.Direction.FORWARD, angleLeft, false, false);
            applyCalibration(servoRight, Servo.Direction.FORWARD, angleRight, false, false);

            // --- 4. TELEMETRY DISPLAY ---
            telemetry.addData("--> ACTIVE CONTROL", selectingLeft ? "[ LEFT SERVO ]" : "[ RIGHT SERVO ]");
            telemetry.addData("Controls", "Press [A] to switch active servo | D-Pad Up/Down to adjust angle");
            telemetry.addLine("----------------------------------------");
            telemetry.addData("Left Servo Angle", "%.1f deg (Pos: %.2f)", angleLeft, angleLeft / 180.0);
            telemetry.addData("Right Servo Angle", "%.1f deg (Pos: %.2f)", angleRight, angleRight / 180.0);
            telemetry.update();

            sleep(50); // Prevent telemetry spamming and allow comfortable button response
        }
    }

    /**
     * Helper method to apply direction, clamping, reversal options, and set position.
     */
    public void applyCalibration(Servo servo, Servo.Direction direction,
                                 double angle, boolean useHardwareReverse,
                                 boolean useMathematicalReverse) {

        if (useHardwareReverse) {
            servo.setDirection(Servo.Direction.REVERSE);
        } else {
            servo.setDirection(direction);
        }

        double targetAngle = useMathematicalReverse ? (180.0 - angle) : angle;
        double clampedAngle = Math.max(0.0, Math.min(180.0, targetAngle));

        servo.setPosition(clampedAngle / 180.0);
    }
}