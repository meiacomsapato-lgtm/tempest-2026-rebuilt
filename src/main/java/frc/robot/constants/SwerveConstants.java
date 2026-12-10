package frc.robot.constants;

import edu.wpi.first.math.geometry.Translation2d;

public final class SwerveConstants {
  // Distância entre os eixos de giro dos módulos, nos dois sentidos do chassi.
  public static final double MODULE_SPACING_METERS = 0.575;
  public static final double WHEEL_RADIUS_METERS = 0.100 / 2.0;
  public static final double DRIVE_REDUCTION = 6.75;
  public static final double STEER_REDUCTION = 150.0 / 7.0;
  public static final double STEER_FULL_OUTPUT_VOLTS = 5.0;
  public static final double STEER_OUTPUT_LIMIT_FRACTION = 0.50;
  public static final double STEER_MAX_VOLTS =
      STEER_FULL_OUTPUT_VOLTS * STEER_OUTPUT_LIMIT_FRACTION;
  public static final double LOOP_PERIOD_SECONDS = 0.02;
  public static final double MAX_SPEED_METERS_PER_SECOND = 2.0;
  public static final double KRAKEN_FREE_SPEED_RPM = 6000.0;
  public static final double KRAKEN_MAX_SPEED_METERS_PER_SECOND =
      KRAKEN_FREE_SPEED_RPM / 60.0 / DRIVE_REDUCTION * 2.0 * Math.PI * WHEEL_RADIUS_METERS;
  public static final double MAX_ROTATION_RADIANS_PER_SECOND = 3.0;

  public static final String CTRE_CAN_BUS = "rio";
  public static final int PIGEON_ID = 13;

  public record ModuleConfig(
      String name,
      Translation2d location,
      int steerId,
      int driveId,
      int encoderId,
      double forwardReadingRotations,
      boolean steerInverted,
      boolean driveInverted,
      boolean encoderInverted) {}

  // Leituras absolutas em voltas dos CANcoders com as rodas apontadas para a frente.
  public static final ModuleConfig FRONT_LEFT =
      new ModuleConfig(
          "Module1",
          new Translation2d(MODULE_SPACING_METERS / 2, MODULE_SPACING_METERS / 2),
          1,
          2,
          3,
          0.162,
          true,
          false,
          false);
  public static final ModuleConfig FRONT_RIGHT =
      new ModuleConfig(
          "Module2",
          new Translation2d(MODULE_SPACING_METERS / 2, -MODULE_SPACING_METERS / 2),
          4,
          5,
          6,
          0.210,
          true,
          true,
          false);
  public static final ModuleConfig BACK_LEFT =
      new ModuleConfig(
          "Module3",
          new Translation2d(-MODULE_SPACING_METERS / 2, MODULE_SPACING_METERS / 2),
          7,
          8,
          9,
          0.034,
          true,
          false,
          false);
  public static final ModuleConfig BACK_RIGHT =
      new ModuleConfig(
          "Module4",
          new Translation2d(-MODULE_SPACING_METERS / 2, -MODULE_SPACING_METERS / 2),
          10,
          11,
          12,
          -0.364,
          true,
          true,
          false);

  private SwerveConstants() {}
}
