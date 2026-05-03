package frc.robot.commands;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swerve.Drive;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class SnapToPose extends Command {

  private final Drive drive;
  private final Supplier<Pose2d> goal;

  private final ProfiledPIDController xController;
  private final ProfiledPIDController yController;
  private final ProfiledPIDController turnController;

  private static final double DRIVE_MAX_VELOCITY = 5.0;
  private static final double DRIVE_MAX_ACCELERATION = 3.0;
  private static final double TURN_MAX_VELOCITY = 2 * Math.PI;
  private static final double TURN_MAX_ACCELERATION = 2 * Math.PI;

  private final double DRIVE_KP = 2;
  private final double TURN_KP = 4.0;

  private double xError = 0.0;
  private double yError = 0.0;
  private double turnError = 0.0;

  private Translation2d lastSetpointTranslation = Translation2d.kZero;
  private Rotation2d lastGoalRotation = Rotation2d.kZero;

  public SnapToPose(Drive drive, Supplier<Pose2d> goalPoseSupplier) {
    this.drive = drive;
    this.goal = goalPoseSupplier;

    xController =
        new ProfiledPIDController(
            DRIVE_KP,
            0,
            0,
            new TrapezoidProfile.Constraints(DRIVE_MAX_VELOCITY, DRIVE_MAX_ACCELERATION));
    yController =
        new ProfiledPIDController(
            DRIVE_KP,
            0,
            0,
            new TrapezoidProfile.Constraints(DRIVE_MAX_VELOCITY, DRIVE_MAX_ACCELERATION));
    turnController =
        new ProfiledPIDController(
            TURN_KP,
            0,
            0,
            new TrapezoidProfile.Constraints(TURN_MAX_VELOCITY, TURN_MAX_ACCELERATION));

    turnController.enableContinuousInput(-Math.PI, Math.PI);

    addRequirements(drive);
  }

  private void resetProfile() {
    Pose2d robotPose = drive.getPose();
    xController.reset(robotPose.getX());
    yController.reset(robotPose.getY());
    turnController.reset(robotPose.getRotation().getRadians());
  }

  @Override
  public void initialize() {
    resetProfile();
  }

  @Override
  public void execute() {
    Pose2d currentPose = drive.getPose();
    Pose2d goalPose = goal.get();

    Pose2d errorPose = goalPose.relativeTo(currentPose);

    double xVelocity = xController.calculate(currentPose.getX(), goalPose.getX());
    double yVelocity = yController.calculate(currentPose.getY(), goalPose.getY());
    double turnVelocity =
        turnController.calculate(
            currentPose.getRotation().getRadians(), goalPose.getRotation().getRadians());

    ChassisSpeeds speeds =
        ChassisSpeeds.fromFieldRelativeSpeeds(
            xVelocity, yVelocity, turnVelocity, currentPose.getRotation());

    drive.runVelocity(speeds);

    lastSetpointTranslation =
        new Translation2d(xController.getSetpoint().position, yController.getSetpoint().position);

    xError = Math.abs(errorPose.getX());
    yError = Math.abs(errorPose.getY());
    turnError = Math.abs(errorPose.getRotation().getRadians());

    Logger.recordOutput(
        "SnapToPose/Setpoint", new Pose2d(lastSetpointTranslation, lastGoalRotation));
    Logger.recordOutput("SnapToPose/Goal", goalPose);
    Logger.recordOutput("SnapToPose/X Error", xError);
    Logger.recordOutput("SnapToPose/X Error", yError);
    Logger.recordOutput("SnapToPose/TurnError", turnError);
  }

  @Override
  public boolean isFinished() {
    return xController.atGoal() && yController.atGoal() && turnController.atGoal();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    Logger.recordOutput("SnapToPose/Setpoint", new Pose2d());
    Logger.recordOutput("SnapToPose/Goal", new Pose2d());
  }
}
