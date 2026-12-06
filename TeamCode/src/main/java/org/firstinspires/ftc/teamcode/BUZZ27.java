package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


@TeleOp(name = "BUZZ27", group = "Robot")


public class BUZZ27 extends OpMode {
    // This declares the four motors needed
    //DECLARE WHEELS
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;


    //DECLARE Large Shooter
    private DcMotor SHOOT = null;
    private DcMotor IN = null;
    private DcMotor TRAN = null;



    //DELARE IMU
    IMU imu;


    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "LF");
        frontRightDrive = hardwareMap.get(DcMotor.class, "RF");
        backLeftDrive = hardwareMap.get(DcMotor.class, "LB");
        backRightDrive = hardwareMap.get(DcMotor.class, "RB");


        SHOOT = hardwareMap.get(DcMotor.class, "SHOOT");
        IN = hardwareMap.get(DcMotor.class, "IN");
        TRAN = hardwareMap.get(DcMotor.class, "TRAN");

        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);


        SHOOT.setDirection(DcMotor.Direction.REVERSE);
        IN.setDirection(DcMotor.Direction.REVERSE);
        TRAN.setDirection(DcMotor.Direction.REVERSE);
        // This uses RUN_USING_ENCODER to be more accurate.   If you don't have the encoder
        // wires, you should remove these
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);








        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;


        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));


    }


    @Override
    public void loop() {
        telemetry.addLine("Press A to reset Yaw");
        telemetry.addLine("Hold left bumper to drive in robot relative");
        telemetry.addLine("The left joystick sets the robot direction");
        telemetry.addLine("Moving the right joystick left and right turns the robot");


        // If you press the A button, then you reset the Yaw to be zero from the way
        // the robot is currently pointing
        if (gamepad1.a) {
            imu.resetYaw();
        }
        // If you press the left bumper, you get a drive from the point of view of the robot
        // (much like driving an RC vehicle)
        if (gamepad1.left_bumper) {
            //    drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x); //origional
            //    drive(-gamepad1.right_stick_x, gamepad1.left_stick_x, gamepad1.left_stick_y); // updated
            driveFieldRelative(-gamepad1.right_stick_x, gamepad1.left_stick_x, gamepad1.left_stick_y); //modified new
        } else {
            //    driveFieldRelative(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x); //origional
            //    driveFieldRelative(-gamepad1.right_stick_x, gamepad1.left_stick_x, gamepad1.left_stick_y); //updated
            drive(-gamepad1.right_stick_y, gamepad1.right_stick_x,
                    gamepad1.left_stick_x); //modified new
        }
    }


    // This routine drives the robot field relative


    private void driveFieldRelative(double forward, double right, double rotate) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);


        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));


        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);


        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate);
    }

    public void drive(double forward, double right, double rotate) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        // Adjust turning speed independently
        double turnSpeed = 0.7; // 40% turning speed

        rotate = rotate * turnSpeed;


        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;


        double maxPower = 1.0;
        double maxSpeed = .75;  // make this slower for outreaches



        // This is needed to make sure we don't pass > 1.0 to any wheel
        // It allows us to keep all of the motors in proportion to what they should
        // be and not get clipped
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));


        if (gamepad2.left_bumper) { // or any other button
            SHOOT.setPower(1.0);
        } else {
            SHOOT.setPower(0.0);
        }

        if (gamepad2.right_bumper) { // or any other button
            IN.setPower(1.0);
        } else {
            IN.setPower(0.0);
        }

        if (gamepad2.y) { // or any other button
            IN.setPower(-1.0);
        } else {
            IN.setPower(0.0);
        }

        if (gamepad2.a) { // or any other button
            TRAN.setPower(1.0);
        } else {
            TRAN.setPower(0.0);
        }



/*
        if (gamepad1.right_bumper) { // or any other button
            SS.setPower(0.9);
        } else {
            SS.setPower(0.0);
        }
*/



        // We multiply by maxSpeed so that it can be set lower for outreaches
        // When a young child is driving the robot, we may not want to allow full
        // speed.
        frontLeftDrive.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setPower(maxSpeed * (backLeftPower / maxPower));
        backRightDrive.setPower(maxSpeed * (backRightPower / maxPower));


    }
}
