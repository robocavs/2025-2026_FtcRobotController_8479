package org.firstinspires.ftc.teamcode.decodeQual2;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class DecodeQual2Robot {

    /*
        Step 1 : define constants of the robot
     */
    public static class CONSTANTS {
        public static String limelight = "limelight";
        public static String pinpoint = "chi2c1";

        public static String bl = "chm2";
        public static String br = "chm0";
        public static String fl = "chm3";
        public static String fr = "chm1";

        public static DcMotorEx.Direction blDirection = DcMotorEx.Direction.FORWARD;
        public static DcMotorEx.Direction brDirection = DcMotorEx.Direction.REVERSE;
        public static DcMotorEx.Direction flDirection = DcMotorEx.Direction.FORWARD;
        public static DcMotorEx.Direction frDirection = DcMotorEx.Direction.REVERSE;

        public static String intake = "ehm1";
        public static String turntable = "ehm0";
        public static String leftFlywheel = "ehm2";
        public static String rightFlywheel = "ehm3";

        public static String servoGate = "ehs2";
        public static String servoHood = "ehs1";

        public static String rgbLight = "chs3";

        public static double gateOpened = 0.42;
        public static double gateClosed = 0;

        public static double rgbLightOn = 0.2;
        public static double rgbLightOff = -0.5;

        public static double highFlywheel = 1200;
        public static double lowFlywheel = 0;

        public static double intakeOn = -0.6;
        public static double intakeOff = 0;

        public static double hoodUp = 0;
        public static double hoodDown = 0.52;
    }

    public Limelight3A limelight;
    public DcMotorEx bl, br, fl, fr;
    public DcMotorEx intake, turntable, leftFlywheel, rightFlywheel;
    public Servo servoGate, servoHood;
    public CRServo rgbLight;

    /*
        Step 2 : Tune the robot
     */
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(9)
            .forwardZeroPowerAcceleration(-32.35)
            .lateralZeroPowerAcceleration(-68.33)
            .useSecondaryTranslationalPIDF(true)
            .useSecondaryHeadingPIDF(true)
            .translationalPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(0.1, 0, 0.015, 0.03))
            .secondaryTranslationalPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(0.1, 0, 0.015, 0.03))
            .headingPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(1, 0, 0, 0.01))
            .secondaryHeadingPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(5, 0, 0.08, 0.01));

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-4)
            .strafePodX(-3)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName(DecodeQual2Robot.CONSTANTS.pinpoint)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName(DecodeQual2Robot.CONSTANTS.fr)
            .rightRearMotorName(DecodeQual2Robot.CONSTANTS.br)
            .leftRearMotorName(DecodeQual2Robot.CONSTANTS.bl)
            .leftFrontMotorName(DecodeQual2Robot.CONSTANTS.fl)
            .leftFrontMotorDirection(DecodeQual2Robot.CONSTANTS.flDirection)
            .leftRearMotorDirection(DecodeQual2Robot.CONSTANTS.blDirection)
            .rightFrontMotorDirection(DecodeQual2Robot.CONSTANTS.frDirection)
            .rightRearMotorDirection(DecodeQual2Robot.CONSTANTS.brDirection)
            .xVelocity(86.61)
            .yVelocity(69.65);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }

    private PIDFCoefficients flywheelPIDF = new PIDFCoefficients(1, 0, 0, 0);

    public void init(HardwareMap hardwareMap) {
        initDrive(hardwareMap);
        initFlywheel(hardwareMap);
        initIntake(hardwareMap);
        initGate(hardwareMap);
        initTurntable(hardwareMap);
        initHood(hardwareMap);
        initLimelight(hardwareMap);
        initRGBLight(hardwareMap);
    }

    private void initLimelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, CONSTANTS.limelight);
        limelight.pipelineSwitch(1);
        limelight.start();
    }

    public void initDrive(HardwareMap hardwareMap) {
        bl = hardwareMap.get(DcMotorEx.class, CONSTANTS.bl);
        br = hardwareMap.get(DcMotorEx.class, CONSTANTS.br);
        fl = hardwareMap.get(DcMotorEx.class, CONSTANTS.fl);
        fr = hardwareMap.get(DcMotorEx.class, CONSTANTS.fr);

        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        bl.setDirection(CONSTANTS.blDirection);
        br.setDirection(CONSTANTS.brDirection);
        fl.setDirection(CONSTANTS.flDirection);
        fr.setDirection(CONSTANTS.frDirection);
    }

    private void initIntake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, CONSTANTS.intake);
    }
    private void initTurntable(HardwareMap hardwareMap) {
        turntable = hardwareMap.get(DcMotorEx.class, CONSTANTS.turntable);
        turntable.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turntable.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turntable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    private void initFlywheel(HardwareMap hardwareMap) {
        leftFlywheel = hardwareMap.get(DcMotorEx.class, CONSTANTS.leftFlywheel);
        rightFlywheel = hardwareMap.get(DcMotorEx.class, CONSTANTS.rightFlywheel);

        leftFlywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        rightFlywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
    }

    private void initHood(HardwareMap hardwareMap) {
        servoHood = hardwareMap.get(Servo.class, CONSTANTS.servoHood);
    }
    private void initGate(HardwareMap hardwareMap) {
        servoGate = hardwareMap.get(Servo.class, CONSTANTS.servoGate);
    }

    private void initRGBLight(HardwareMap hardwareMap) {
        rgbLight = hardwareMap.get(CRServo.class, CONSTANTS.rgbLight);
    }

    /*
        Drivetrain related methods
     */
    public void updateDrive(Gamepad gamepad1) {
        double max;

        // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
        double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
        double lateral =  gamepad1.left_stick_x;
        double yaw     =  gamepad1.right_stick_x;

        // Combine the joystick requests for each axis-motion to determine each wheel's power.
        // Set up a variable for each drive wheel to save the power level for telemetry.
        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        // Normalize the values so no wheel power exceeds 100%
        // This ensures that the robot maintains the desired motion.
        max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        if (gamepad1.right_bumper) {
            frontLeftPower = frontLeftPower/3;
            frontRightPower = frontRightPower/3;
            backLeftPower = backLeftPower/3;
            backRightPower = backRightPower/3;
        }

        // Send calculated power to wheels
        fl.setPower(frontLeftPower);
        fr.setPower(frontRightPower);
        bl.setPower(backLeftPower);
        br.setPower(backRightPower);
    }

}
