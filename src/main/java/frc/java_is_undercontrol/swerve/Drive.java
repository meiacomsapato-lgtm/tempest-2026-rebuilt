// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.java_is_undercontrol.swerve;

import static frc.robot.constants.SwerveConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIO;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIOInputsAutoLogged;
import frc.java_is_undercontrol.swerve.io.module.ModuleIO;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  private final GyroIO gyro;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules;
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          FRONT_LEFT.location(),
          FRONT_RIGHT.location(),
          BACK_LEFT.location(),
          BACK_RIGHT.location());
  private final Alert gyroAlert =
      new Alert("Pigeon 2 indisponível. O rumo é estimado pelas rodas.", AlertType.kWarning);
  private final SwerveDriveOdometry odometry;
  private Rotation2d heading = Rotation2d.kZero;
  private Rotation2d previousYaw;
  private SwerveModulePosition[] previousPositions;
  private boolean modulesReady;

  public Drive(
      GyroIO gyro, ModuleIO frontLeft, ModuleIO frontRight, ModuleIO backLeft, ModuleIO backRight) {
    this.gyro = gyro;
    modules =
        new Module[] {
          new Module(frontLeft, FRONT_LEFT.name()),
          new Module(frontRight, FRONT_RIGHT.name()),
          new Module(backLeft, BACK_LEFT.name()),
          new Module(backRight, BACK_RIGHT.name())
        };
    odometry = new SwerveDriveOdometry(kinematics, heading, getModulePositions());
    SmartDashboard.putString("DB/String 0", "C=CANcoder N=NEO (rev)");
    SmartDashboard.putString("DB/String 5", "Kraken rotor (RPM)");
  }

  @Override
  public void periodic() {
    gyro.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    gyroAlert.set(RobotBase.isReal() && !gyroInputs.connected);

    modulesReady = true;
    SwerveModuleState[] measured = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      modules[i].periodic();
      modules[i].publishEncoderReadings(i + 1);
      modulesReady &= modules[i].isReady();
      measured[i] = modules[i].getState();
    }

    if (DriverStation.isDisabled() || !modulesReady) {
      stop();
    }
    if (modulesReady) {
      updateOdometry();
    } else {
      previousPositions = null;
      previousYaw = null;
    }
    Logger.recordOutput("Drive/Ready", modulesReady);
    Logger.recordOutput("SwerveStates/Measured", measured);
    Logger.recordOutput("SwerveChassisSpeeds/Measured", kinematics.toChassisSpeeds(measured));
    Logger.recordOutput("Odometry/Robot", getPose());
  }

  private void updateOdometry() {
    SwerveModulePosition[] positions = getModulePositions();
    Rotation2d yaw = gyroInputs.connected ? gyroInputs.yawPosition : null;
    if (previousPositions == null) {
      odometry.resetPosition(heading, positions, getPose());
    } else if (yaw != null && previousYaw != null) {
      heading = heading.plus(yaw.minus(previousYaw));
    } else {
      heading =
          heading.plus(
              Rotation2d.fromRadians(kinematics.toTwist2d(previousPositions, positions).dtheta));
    }
    odometry.update(heading, positions);
    previousPositions = positions;
    previousYaw = yaw;
  }

  public void runVelocity(ChassisSpeeds speeds) {
    runVelocity(speeds, MAX_SPEED_METERS_PER_SECOND);
  }

  public void runVelocity(ChassisSpeeds speeds, double maxWheelSpeedMetersPerSecond) {
    if (!modulesReady || DriverStation.isDisabled()) {
      return;
    }
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, LOOP_PERIOD_SECONDS);
    SwerveModuleState[] setpoints = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpoints, maxWheelSpeedMetersPerSecond);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);
    applySetpoints(setpoints, true);
  }

  public void orientModules(Rotation2d direction) {
    if (!modulesReady || DriverStation.isDisabled()) {
      return;
    }
    SwerveModuleState[] setpoints = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      setpoints[i] = new SwerveModuleState(0.0, direction);
    }
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", new ChassisSpeeds());
    applySetpoints(setpoints, false);
  }

  private void applySetpoints(SwerveModuleState[] setpoints, boolean tractionEnabled) {
    Logger.recordOutput("SwerveStates/Setpoints", setpoints);
    for (int i = 0; i < modules.length; i++) {
      modules[i].runSetpoint(setpoints[i], tractionEnabled);
    }
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpoints);
  }

  public void stop() {
    for (Module module : modules) {
      module.stop();
    }
    Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[0]);
    Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[0]);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", new ChassisSpeeds());
  }

  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  public void setPose(Pose2d pose) {
    odometry.resetPosition(heading, getModulePositions(), pose);
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }
}
