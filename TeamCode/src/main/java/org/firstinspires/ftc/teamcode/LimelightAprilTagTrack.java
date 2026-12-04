package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

@TeleOp(name = "Limelight Single AprilTag Track", group = "Limelight")
public class LimelightAprilTagTrack extends LinearOpMode {

    private DcMotor front_left_drive;
    private DcMotor back_left_drive;
    private DcMotor front_right_drive;
    private DcMotor back_right_drive;

    private Limelight3A limelight;

    private static final int TARGET_TAG_ID = 41;

    // ---- Tuning values (replace your old constants) ----
    private static final double KP = 0.02;
    private static final double MIN_POWER = 0.08;
    private static final double MAX_POWER = 0.4;
    private static final double TOLERANCE_DEG = 1.0;
    private static final double TURN_DIRECTION = 1.0;  // change to -1.0 if it turns away from the tag

    @Override
    public void runOpMode() throws InterruptedException {
        front_left_drive = hardwareMap.get(DcMotor.class, "front_left_drive");
        front_right_drive = hardwareMap.get(DcMotor.class, "front_right_drive");
        back_left_drive = hardwareMap.get(DcMotor.class, "back_left_drive");
        back_right_drive = hardwareMap.get(DcMotor.class, "back_right_drive");

        // Same directions as ParkingAuto
        front_left_drive.setDirection(DcMotor.Direction.REVERSE);
        front_right_drive.setDirection(DcMotor.Direction.FORWARD);
        back_left_drive.setDirection(DcMotor.Direction.REVERSE);
        back_right_drive.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{front_left_drive, back_left_drive, front_right_drive, back_right_drive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.setMsTransmissionInterval(11);
        telemetry.addData("Status", "Initialized. Hold A to auto-align to tag " + TARGET_TAG_ID);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();

            boolean targetFound = false;
            double tx = 0;
            double turnPower = 0;

            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fiducial : fiducials) {
                    if (fiducial.getFiducialId() == TARGET_TAG_ID) {
                        targetFound = true;
                        tx = fiducial.getTargetXDegrees();
                        break;
                    }
                }
            }

            if (targetFound) {
                telemetry.addData("Target Status", "FOUND Tag ID: " + TARGET_TAG_ID);
                telemetry.addData("TX", "%.2f degrees", tx);

                if (Math.abs(tx) > TOLERANCE_DEG) {
                    // tx > 0 means the tag is to the right, so rotate clockwise (positive power)
                    turnPower = tx * KP;
                    turnPower = Math.signum(turnPower) * Math.max(Math.abs(turnPower), MIN_POWER);
                    turnPower = Range.clip(turnPower, -MAX_POWER, MAX_POWER);
                    telemetry.addData("Aligned", "NO - turning");
                } else {
                    telemetry.addData("Aligned", "YES - centered on tag");
                }
            } else {
                telemetry.addData("Target Status", "Looking... Tag " + TARGET_TAG_ID + " not in view.");
            }

            // Replace the "Only turn while A is held..." block with:
            if (targetFound) {
                setTurnPower(turnPower * TURN_DIRECTION);
            } else {
                setTurnPower(0);   // tag not visible: don't move
            }
            telemetry.addData("Turn Power", "%.2f", turnPower);
            telemetry.update();
        }

        setTurnPower(0);
        limelight.stop();
    }

    // Positive power = rotate clockwise (viewed from above)
    private void setTurnPower(double p) {
        front_left_drive.setPower(p);
        back_left_drive.setPower(p);
        front_right_drive.setPower(-p);
        back_right_drive.setPower(-p);
    }
}