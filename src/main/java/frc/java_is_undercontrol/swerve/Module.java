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

import static frc.robot.constants.SwerveConstants.WHEEL_RADIUS_METERS;

import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.java_is_undercontrol.swerve.io.module.ModuleIO;
import frc.java_is_undercontrol.swerve.io.module.ModuleIOInputsAutoLogged;
import java.util.Locale;
import org.littletonrobotics.junction.Logger;

public class Module {
  private final ModuleIO io;
  private final String name;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final Alert disconnectedAlert;
  private final Alert calibrationAlert;

  public Module(ModuleIO io, String name) {
    this.io = io;
    this.name = name;
    disconnectedAlert = new Alert(name + " com dispositivo CAN indisponível.", AlertType.kError);
    calibrationAlert = new Alert(name + " sem zero do CANcoder.", AlertType.kError);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/" + name, inputs);
    disconnectedAlert.set(!devicesConnected());
    calibrationAlert.set(!inputs.turnCalibrated);
  }

  void publishEncoderReadings(int moduleNumber) {
    String cancoder =
        inputs.turnEncoderConnected ? formatReading(inputs.turnAbsolutePositionRotations) : "--";
    String neo = formatReading(inputs.neoPositionRotations);
    SmartDashboard.putString(
        "DB/String " + moduleNumber, "M" + moduleNumber + " C " + cancoder + " N " + neo);
    SmartDashboard.putString(
        "DB/String " + (moduleNumber + 5),
        "M" + moduleNumber + " " + formatReading(inputs.krakenRotorVelocityRpm));
  }

  private static String formatReading(double reading) {
    return Double.isFinite(reading) ? String.format(Locale.ROOT, "%+.3f", reading) : "--";
  }

  public boolean isReady() {
    return devicesConnected() && inputs.turnCalibrated;
  }

  private boolean devicesConnected() {
    return inputs.driveConnected && inputs.turnConnected && inputs.turnEncoderConnected;
  }

  void runSetpoint(SwerveModuleState state, boolean tractionEnabled) {
    state.optimize(inputs.turnPosition);
    state.cosineScale(inputs.turnPosition);
    if (tractionEnabled) {
      io.setDriveVelocity(state.speedMetersPerSecond / WHEEL_RADIUS_METERS);
    } else {
      io.stopDrive();
    }
    io.setTurnPosition(state.angle);
  }

  public void stop() {
    io.stop();
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        inputs.drivePositionRad * WHEEL_RADIUS_METERS, inputs.turnPosition);
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        inputs.driveVelocityRadPerSec * WHEEL_RADIUS_METERS, inputs.turnPosition);
  }
}
