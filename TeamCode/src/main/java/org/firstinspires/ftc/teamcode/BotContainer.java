package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.commands.Logger;

import org.firstinspires.ftc.teamcode.miscellaneous.HybridDriveControls;
import org.firstinspires.ftc.teamcode.miscellaneous.Gyroscope;
import org.firstinspires.ftc.teamcode.miscellaneous.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.commands.*;

public class BotContainer {
    private static final ElapsedTime stopwatch = new ElapsedTime();

    /**
     * Returns the current timestamp in seconds relative
     * to when the bot was first started.
     */
    public static double timestamp() { return stopwatch.seconds(); }

    // controllers
    private final GamepadEx pilot = Constants.pilot;
    private final GamepadEx copilot = Constants.copilot;
    private final Logger logger = Constants.logger;


    // subsystems
    private final Drivetrain drivetrain = Drivetrain.getInstance();
    private final Shooter shooter = Shooter.getInstance();
    private final Intake intake = Intake.getInstance();
    private final Verity verity = Verity.getInstance();
    private final Indexer indexer = Indexer.getInstance();
    private final Gyroscope gyroscope = Gyroscope.getInstance();

    // others
    private final Bot.Config config;
    private final Odometry odometry = Odometry.getInstance();

    public BotContainer(Bot.Config config) {
        this.config = config;
        logger.schedule();
        bindCommands();
    }

    boolean shooterOn = false;

    /**
     * Binds commands to keys
     */
    private void bindCommands() {
        logger.addEntry("elapsed time", BotContainer::timestamp);
        drivetrain.resetZeroPowerBehavior();

        switch (config) {
            case AUTO: {
                logger.addEntry("x", () -> odometry.getPose().getX(DistanceUnit.INCH));
                logger.addEntry("y", () -> odometry.getPose().getY(DistanceUnit.INCH));
                logger.addEntry("h", () -> odometry.getPose().getHeading(AngleUnit.RADIANS));
            } break;
            case LOCALIZED_TELE: {
                new RunOdometry().schedule(); // actually yk localize
                logger.addEntry("x", () -> odometry.getPose().getX(DistanceUnit.INCH));
                logger.addEntry("y", () -> odometry.getPose().getY(DistanceUnit.INCH));
                logger.addEntry("h", () -> odometry.getPose().getHeading(AngleUnit.RADIANS));

                pilot.getGamepadButton(GamepadKeys.Button.A).whenPressed(odometry::reset);
            } // overflow!
            case TELE: {
                // set drivetrain stuff for teleop
                gyroscope.setCurrentHeading(
                        - Constants.Drive.teleStartHeading
                        + gyroscope.getHeading()
                );

                // drivetrain
                HybridDrive driveCommand = new HybridDrive(new HybridDriveControls(pilot, copilot));
                drivetrain.setDefaultCommand(driveCommand);

                // intake
                intake.setDefaultCommand(new RunIntake(
                        () -> Constants.intakePower * (
                                copilot.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)
                                - copilot.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)
                        )
                ));

                // indexer
                indexer.setDefaultCommand(new Index(
                        () -> Constants.indexPower * (
                                (copilot.getButton(GamepadKeys.Button.Y) ? 1 : 0)
                                - (copilot.getButton(GamepadKeys.Button.X) ? 1 : 0)
                        )
                ));

                // shooter
                copilot.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(
                        new InstantCommand(() -> shooterOn = true));
                copilot.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).whenPressed(
                        new InstantCommand(() -> shooterOn = false)); // shooter toggle
                shooter.setDefaultCommand(new ShootPID(
                        () -> copilot.getGamepadButton(GamepadKeys.Button.A).get()
                                ? -Constants.shooterRPM / 4
                                : shooterOn ? Constants.shooterRPM : 0
                ));

                // verity
                pilot.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                        .whenPressed(new InstantCommand(verity::up));
                pilot.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                        .whenPressed(new InstantCommand(verity::down));

                // logger
                logger.addEntry("shooter rpm", shooter::getRPM);
            } break;
            case WHEEL_TEST: {
                drivetrain.setDefaultCommand(new TestDrive(
                        () -> (pilot.getGamepadButton(GamepadKeys.Button.Y).get() ? 1 : 0)
                                - (pilot.getGamepadButton(GamepadKeys.Button.DPAD_UP).get() ? 1 : 0),
                        () -> (pilot.getGamepadButton(GamepadKeys.Button.B).get() ? 1 : 0)
                                - (pilot.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).get() ? 1 : 0),
                        () -> (pilot.getGamepadButton(GamepadKeys.Button.X).get() ? 1 : 0)
                                - (pilot.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).get() ? 1 : 0),
                        () -> (pilot.getGamepadButton(GamepadKeys.Button.A).get() ? 1 : 0)
                                - (pilot.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).get() ? 1 : 0)
                ));
                // If you hold your controller rotated 45 degrees counterclockwise it's easy
                // X Y A B will correspond to positive rotation of the FL FR BL BR motors
                // UP RIGHT LEFT DOWN will correspond to the negative rotation of the FL FR BL BR motors
            } break;
            case ENCODER_TEST: {
                logger.addEntry("fl", () -> drivetrain.getDriveState().flEncoding);
                logger.addEntry("fr", () -> drivetrain.getDriveState().frEncoding);
                logger.addEntry("bl", () -> drivetrain.getDriveState().blEncoding);
                logger.addEntry("br", () -> drivetrain.getDriveState().brEncoding);
            } break;
            case SPIN: {
                drivetrain.setDefaultCommand(new Drive(false, () -> 0, () -> 0, () -> 1));
            } break;
            case CUSTOM: {

            } break;
        }
    }

    /**
     * Returns the auto command.
     */
    public Command getAutonomousCommand() {
//        switch (config) { // for different autons
//            case AUTO:
//                return new MainAuto();
//            case AUTO_TEST:
//                return new AutoTest();
//            default:
//                return new InstantCommand();
//        }
        return new InstantCommand();
    }
}
