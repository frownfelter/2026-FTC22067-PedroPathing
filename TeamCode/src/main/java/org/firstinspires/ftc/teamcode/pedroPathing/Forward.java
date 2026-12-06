package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "FORWARD", group = "Robot")
public class FORWARD extends LinearOpMode {
    private static final double DRIVE_POWER = 0.25;
    private static final double DRIVE_SECONDS = 2;

    private DcMotor backRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor frontLeftDrive;

    @Override
    public void runOpMode() {
        backRightDrive = hardwareMap.get(DcMotor.class, "RB");
        backLeftDrive = hardwareMap.get(DcMotor.class, "LB");
        frontRightDrive = hardwareMap.get(DcMotor.class, "RF");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "LF");

        // Match the motor directions used in UseThisOne2627.java.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready: timed forward movement.");
        telemetry.addLine("Test in a clear area at low power.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        setDrivePower(DRIVE_POWER);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS) {
            idle();
        }

        setDrivePower(0.0);
    }

    private void setDrivePower(double power) {
        backRightDrive.setPower(power);
        backLeftDrive.setPower(power);
        frontRightDrive.setPower(power);
        frontLeftDrive.setPower(power);
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        backRightDrive.setMode(mode);
        backLeftDrive.setMode(mode);
        frontRightDrive.setMode(mode);
        frontLeftDrive.setMode(mode);
    }

    private void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        backRightDrive.setZeroPowerBehavior(behavior);
        backLeftDrive.setZeroPowerBehavior(behavior);
        frontRightDrive.setZeroPowerBehavior(behavior);
        frontLeftDrive.setZeroPowerBehavior(behavior);
    }
}