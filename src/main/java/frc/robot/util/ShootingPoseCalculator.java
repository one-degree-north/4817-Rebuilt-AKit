package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.subsystems.swerve.Drive;

public class ShootingPoseCalculator {
  private static final Pose2d BLUE_HUB_POSE = new Pose2d(4.624, 4.135, Rotation2d.fromDegrees(0.0));

  private static final Pose2d RED_HUB_POSE =
      new Pose2d(11.915, 4.135, Rotation2d.fromDegrees(180.0));

  public static Pose2d calculateShootingPose(Drive drive, double offsetMeters) {
    Pose2d drivePose = drive.getPose();

    Pose2d hubPose =
        DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
            ? RED_HUB_POSE
            : BLUE_HUB_POSE;

    Translation2d hubToRobot = drivePose.getTranslation().minus(hubPose.getTranslation());

    double distance = hubToRobot.getNorm();

    if (distance < 1e-3) {
      Translation2d fallback =
          hubPose
              .getTranslation()
              .plus(new Translation2d(offsetMeters, 0.0).rotateBy(drivePose.getRotation()));

      Rotation2d rotation = hubPose.getTranslation().minus(fallback).getAngle();

      return new Pose2d(fallback, rotation);
    }

    Translation2d direction = hubToRobot.div(distance);

    Translation2d targetTranslation = hubPose.getTranslation().plus(direction.times(offsetMeters));

    Rotation2d targetRotation = hubPose.getTranslation().minus(targetTranslation).getAngle();

    return new Pose2d(targetTranslation, targetRotation);
  }
}
