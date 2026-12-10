// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.constants.SwerveConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import frc.java_is_undercontrol.swerve.Drive;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIO;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIOPigeon2;
import frc.java_is_undercontrol.swerve.io.module.ModuleIO;
import frc.java_is_undercontrol.swerve.io.module.ModuleIOSim;
import frc.java_is_undercontrol.swerve.io.module.ModuleIOTalonFXSparkMax;

public class RobotContainer {
  private static final int DRIVER_PORT = 0;
  private static final double JOYSTICK_DEADBAND = 0.1;
  private static final int POV_LEFT_DEGREES = 270;
  private static final int POV_RIGHT_DEGREES = 90;
  private final PS4Controller controller = new PS4Controller(DRIVER_PORT);
  private final XboxController xboxController = new XboxController(DRIVER_PORT);
  private final Drive drive;
  private Rotation2d fieldForwardHeading = Rotation2d.kZero;

  public RobotContainer() {
    this(
        new Drive(
            RobotBase.isReal() ? new GyroIOPigeon2() : new GyroIO() {},
            createIO(FRONT_LEFT),
            createIO(FRONT_RIGHT),
            createIO(BACK_LEFT),
            createIO(BACK_RIGHT)));
  }

  RobotContainer(Drive drive) {
    this.drive = drive;
    drive.setDefaultCommand(drive.runEnd(this::driveWithJoysticks, drive::stop));
  }

  private static ModuleIO createIO(ModuleConfig config) {
    return RobotBase.isReal() ? new ModuleIOTalonFXSparkMax(config) : new ModuleIOSim();
  }

  private void driveWithJoysticks() {
    if (!DriverStation.isTeleopEnabled() || !controller.isConnected()) {
      drive.stop();
      return;
    }

    boolean xboxLayout = DriverStation.getJoystickIsXbox(DRIVER_PORT);
    Translation2d joystick = new Translation2d(-controller.getLeftY(), -controller.getLeftX());
    double translation =
        MathUtil.applyDeadband(Math.min(joystick.getNorm(), 1.0), JOYSTICK_DEADBAND);
    double rightX = xboxLayout ? xboxController.getRightX() : controller.getRightX();
    double rotation =
        switch (controller.getPOV()) {
          case POV_LEFT_DEGREES -> MAX_ROTATION_RADIANS_PER_SECOND;
          case POV_RIGHT_DEGREES -> -MAX_ROTATION_RADIANS_PER_SECOND;
          default -> -MathUtil.applyDeadband(rightX, JOYSTICK_DEADBAND)
              * MAX_ROTATION_RADIANS_PER_SECOND;
        };

    Rotation2d robotHeading = drive.getPose().getRotation();
    if (xboxLayout
        ? xboxController.getStartButtonPressed()
        : controller.getOptionsButtonPressed()) {
      fieldForwardHeading = robotHeading;
    }
    if (translation == 0.0 && rotation == 0.0) {
      drive.stop();
      return;
    }

    Translation2d velocity =
        new Translation2d(translation * KRAKEN_MAX_SPEED_METERS_PER_SECOND, joystick.getAngle());
    drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), rotation, robotHeading.minus(fieldForwardHeading)),
        KRAKEN_MAX_SPEED_METERS_PER_SECOND);
  }
}
