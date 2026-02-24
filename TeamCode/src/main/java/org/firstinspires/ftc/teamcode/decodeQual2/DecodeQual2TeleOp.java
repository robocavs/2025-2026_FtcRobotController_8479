package org.firstinspires.ftc.teamcode.decodeQual2;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Configurable
@TeleOp(name = "DecodeTeleOp")
public class DecodeQual2TeleOp extends OpMode {
    private DecodeQual2Robot robot = new DecodeQual2Robot();
    private Follower follower;
    private TelemetryManager telemetryManager;

    /*
        define desired states of the robot
     */
    private enum IntakeState { ON, OFF }
    private enum IntakeDirectionState { FORWARD, REVERSE }

    private enum FlywheeState { HIGH, LOW  }
    private enum FlywheelDirectionState { FORWARD, REVERSE }

    private enum GateState { OPEN, CLOSE }
    private enum HoodState { UP, DOWN }

    private enum RgbState { ON, OFF }

    private IntakeState intakeState = IntakeState.OFF;
    private IntakeDirectionState intakeDirectionState = IntakeDirectionState.FORWARD;

    private FlywheeState flywheelState = FlywheeState.HIGH;
    private FlywheelDirectionState flywheelDirectionState = FlywheelDirectionState.FORWARD;

    private GateState gateState = GateState.CLOSE;
    private HoodState hoodState = HoodState.UP;

    private RgbState rgbState = RgbState.OFF;

    /*
        Robot operations:
            Drivetrain : standard mecanum power settings

            Note about following controls, one of two ways
              - define 2 buttons that are used to toggle between 2 states
              - define 4 buttons that define each individual state

            Intake : Toggle on/off and forward/reverse
            Flywheel : Toggle on/off and forward/reverse
            Gate : Toggle open/close
            Hood : Toggle up/down

        Gameplay description:
             Driver uses gamepad1 (left/right stick) to move
             Gate is closed to prevent artifacts from reaching the flywheel
             Flywheel is always going to save energy & time from spin up/down
             Hood defaults to up (45%) position.  Would like to make dynamic
             Turntable tracks target
             Odometry is used to determine params for turntable, hood, flywheel speed
             Limelight will be used to correct errors in odometry
     */
    @Override
    public void init() {
        robot.init(hardwareMap);
        follower = DecodeQual2Robot.createFollower(hardwareMap);
        telemetryManager = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void loop() {
        // update information from odometry
        follower.update();

        // read gamepads to update desired state
        updateState();

        // work to achieve desired state
        actOnState();

        // read gamepad to set drive motors
        robot.updateDrive(gamepad1);

        // log information
        log();
    }

    private void actOnState() {
        updateHood();
        updateGate();
        updateFlywheel();
        updateIntake();
        updateRGBLight();
    }

    private void updateRGBLight() {
        if (rgbState == RgbState.ON) {
            robot.rgbLight.setPower(DecodeQual2Robot.CONSTANTS.rgbLightOn);
        } else {
            robot.rgbLight.setPower(DecodeQual2Robot.CONSTANTS.rgbLightOff);
        }
    }

    private void updateIntake() {
        double intakePower = 0;
        if (intakeState == IntakeState.ON) {
            if (intakeDirectionState == IntakeDirectionState.FORWARD) {
                intakePower = DecodeQual2Robot.CONSTANTS.intakeOn;
            } else {
                intakePower = -DecodeQual2Robot.CONSTANTS.intakeOn;
            }
        } else {
            intakePower = DecodeQual2Robot.CONSTANTS.intakeOff;
        }
        robot.intake.setPower(intakePower);
    }

    private void updateFlywheel() {
        double flywheelTargetVelocity = 0;
        if (flywheelState == FlywheeState.HIGH) {
            if (flywheelDirectionState == FlywheelDirectionState.FORWARD) {
                flywheelTargetVelocity = DecodeQual2Robot.CONSTANTS.highFlywheel;
            } else {
                flywheelTargetVelocity = -DecodeQual2Robot.CONSTANTS.highFlywheel;
            }
        } else {
            flywheelTargetVelocity = DecodeQual2Robot.CONSTANTS.lowFlywheel;
        }

        robot.leftFlywheel.setVelocity(flywheelTargetVelocity);
        robot.rightFlywheel.setVelocity(flywheelTargetVelocity);
    }

    private void updateGate() {
        double gatePosition = 0;
        if (gateState == GateState.OPEN) {
            gatePosition = DecodeQual2Robot.CONSTANTS.gateOpened;
        } else {
            gatePosition = DecodeQual2Robot.CONSTANTS.gateClosed;
        }
        robot.servoGate.setPosition(gatePosition);
    }

    private void updateHood() {
        double hoodPosition = 0;
        if (hoodState == HoodState.UP) {
            hoodPosition = DecodeQual2Robot.CONSTANTS.hoodUp;
        } else {
            hoodPosition = DecodeQual2Robot.CONSTANTS.hoodDown;
        }
        robot.servoHood.setPosition(hoodPosition);
    }

    private void updateState() {
        updateTurntableState();
        updateIntakeState();
        updateFlywheelState();
        updateGateState();
        updateHoodState();
    }

    private void updateTurntableState() {
        /*
            The question here is what kind of situations/states can we define for the turntable
            active : aiming at the target
                assume this is the default state
            passive : holding position
                potentially ignore seeking if outside shooting zones
            homed : set to home position
                emergency disable
         */
    }

    private void updateHoodState() {
        if (gamepad2.dpad_left && hoodState == HoodState.UP) {
            hoodState = HoodState.DOWN;
        } else if (gamepad2.dpad_right && hoodState == HoodState.DOWN) {
            hoodState = HoodState.UP;
        }
    }

    private void updateGateState() {
        if (gamepad2.dpad_up && gateState == GateState.CLOSE) {
            gateState = GateState.OPEN;
        } else if (gamepad2.dpad_down && gateState == GateState.OPEN) {
            gateState = GateState.CLOSE;
        }
    }

    private void updateFlywheelState() {
        if (gamepad2.cross && flywheelState == FlywheeState.LOW) {
            flywheelState = FlywheeState.HIGH;
        } else if (gamepad2.cross && flywheelState == FlywheeState.HIGH) {
            flywheelState = FlywheeState.LOW;
        }

        if (gamepad2.dpad_up && flywheelDirectionState == FlywheelDirectionState.FORWARD) {
            flywheelDirectionState = FlywheelDirectionState.REVERSE;
        } else if (gamepad2.dpad_down && flywheelDirectionState == FlywheelDirectionState.REVERSE) {
            flywheelDirectionState = FlywheelDirectionState.FORWARD;
        }
    }

    private void updateIntakeState() {
        if (gamepad2.cross && intakeState == IntakeState.OFF) {
            intakeState = IntakeState.ON;
        } else if (gamepad2.cross && intakeState == IntakeState.ON) {
            intakeState = IntakeState.OFF;
        }

        if (gamepad2.dpad_up && intakeDirectionState == IntakeDirectionState.FORWARD) {
            intakeDirectionState = IntakeDirectionState.REVERSE;
        } else if (gamepad2.dpad_down && intakeDirectionState == IntakeDirectionState.REVERSE) {
            intakeDirectionState = IntakeDirectionState.FORWARD;
        }
    }

    private void log() {
        double turntablePosition = robot.turntable.getCurrentPosition();

        telemetryManager.update();
        telemetryManager.debug("(x,y,theta)", follower.getPose());
        telemetryManager.debug("turntablePosition", turntablePosition);

    }

}
