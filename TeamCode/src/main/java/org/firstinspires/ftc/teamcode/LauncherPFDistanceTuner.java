package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

@TeleOp(name = "Launcher P/F + Distance Tuner", group = "Tuning")
public class LauncherPFDistanceTuner extends OpMode {

    private static final int TARGET_TAG_ID = 40;
    private static final double METERS_TO_INCHES = 39.3701;

    private static final double DEFAULT_P = 127.6;
    private static final double DEFAULT_F = 18.1;
    private static final double DEFAULT_VELOCITY = 1100.0;

    private enum TunableParam {
        F(0.25, 1.0),
        P(0.5, 2.0),
        TARGET_VEL(5.0, 100.0);

        final double fineStep;
        final double coarseStep;

        TunableParam(double fineStep, double coarseStep) {
            this.fineStep = fineStep;
            this.coarseStep = coarseStep;
        }
    }

    private DcMotorEx launcher;
    private Limelight3A limelight;

    private TunableParam selectedParam = TunableParam.F;
    private double p = DEFAULT_P;
    private double f = DEFAULT_F;
    private double targetVelocity = DEFAULT_VELOCITY;

    private boolean launcherRunning = false;
    private boolean tagVisible = false;
    private double rangeInches = -1.0;

    private double lastAppliedP = Double.NaN;
    private double lastAppliedF = Double.NaN;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setVelocity(0.0);

        applyPfIfChanged();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.setMsTransmissionInterval(20);
        telemetry.addData("Status", "Ready - DPad select/adjust P & F, A toggles motor");
        telemetry.update();
    }

    @Override
    public void loop() {
        updateLimelightDistance();
        handleGamepadInput();
        applyPfIfChanged();

        launcher.setVelocity(launcherRunning ? targetVelocity : 0.0);

        double actualVel = Math.abs(launcher.getVelocity());
        double velError = launcherRunning ? (targetVelocity - actualVel) : 0.0;

        telemetry.addData("Selected", "%s (RB = coarse)", selectedParam.name());
        telemetry.addData("P / F", "P = %.2f | F = %.2f", p, f);
        telemetry.addData("Velocity", "%s | Target = %.0f | Actual = %.1f | Err = %.1f",
                launcherRunning ? "ON" : "OFF", targetVelocity, actualVel, velError);

        if (tagVisible && rangeInches >= 0) {
            telemetry.addData("Tag " + TARGET_TAG_ID + " Distance", "%.1f in", rangeInches);
        } else {
            telemetry.addData("Tag " + TARGET_TAG_ID + " Distance", "Not in view (Last: %.1f in)", rangeInches);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (launcher != null) {
            launcher.setVelocity(0.0);
        }
        if (limelight != null) {
            limelight.stop();
        }
    }

    private void updateLimelightDistance() {
        tagVisible = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            if (fiducial.getFiducialId() == TARGET_TAG_ID) {
                tagVisible = true;
                Pose3D robotPose = fiducial.getRobotPoseTargetSpace();
                if (robotPose != null && robotPose.getPosition() != null) {
                    double x = robotPose.getPosition().x;
                    double y = robotPose.getPosition().y;
                    rangeInches = Math.hypot(x, y) * METERS_TO_INCHES;
                }
                break;
            }
        }
    }

    private void handleGamepadInput() {
        if (gamepad1.dpadDownWasPressed()) {
            TunableParam[] vals = TunableParam.values();
            selectedParam = vals[(selectedParam.ordinal() + 1) % vals.length];
        } else if (gamepad1.dpadUpWasPressed()) {
            TunableParam[] vals = TunableParam.values();
            selectedParam = vals[(selectedParam.ordinal() - 1 + vals.length) % vals.length];
        }

        int dir = 0;
        if (gamepad1.dpadRightWasPressed()) {
            dir = 1;
        } else if (gamepad1.dpadLeftWasPressed()) {
            dir = -1;
        }

        if (dir != 0) {
            double step = gamepad1.right_bumper ? selectedParam.coarseStep : selectedParam.fineStep;
            double delta = dir * step;

            switch (selectedParam) {
                case F:
                    f = Math.max(0.0, f + delta);
                    break;
                case P:
                    p = Math.max(0.0, p + delta);
                    break;
                case TARGET_VEL:
                    targetVelocity = Math.max(0.0, targetVelocity + delta);
                    break;
            }
        }

        if (gamepad1.aWasPressed()) {
            launcherRunning = !launcherRunning;
        }

        if (gamepad1.xWasPressed()) {
            p = DEFAULT_P;
            f = DEFAULT_F;
            targetVelocity = DEFAULT_VELOCITY;
        }
    }

    private void applyPfIfChanged() {
        if (p != lastAppliedP || f != lastAppliedF) {
            launcher.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, 0.0, 0.0, f)
            );
            lastAppliedP = p;
            lastAppliedF = f;
        }
    }
}
