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

package frc.java_is_undercontrol.swerve.io.module;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface ModuleIO {
  @AutoLog
  class ModuleIOInputs {
    public boolean driveConnected;
    public double drivePositionRad;
    public double driveVelocityRadPerSec;
    public double krakenRotorVelocityRpm = Double.NaN;
    public double driveAppliedVolts;
    public double driveCurrentAmps;

    public boolean turnConnected;
    public boolean turnEncoderConnected;
    public boolean turnCalibrated;
    public double turnAbsolutePositionRotations;
    public double neoPositionRotations = Double.NaN;
    public Rotation2d turnPosition = Rotation2d.kZero;
    public double turnVelocityRadPerSec;
    public double turnAppliedVolts;
    public double turnCurrentAmps;
  }

  default void updateInputs(ModuleIOInputs inputs) {}

  default void stop() {}

  default void stopDrive() {}

  default void setDriveVelocity(double velocityRadPerSec) {}

  default void setTurnPosition(Rotation2d rotation) {}
}
