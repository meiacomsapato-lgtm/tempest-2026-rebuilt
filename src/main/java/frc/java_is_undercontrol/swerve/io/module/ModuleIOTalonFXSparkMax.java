package frc.java_is_undercontrol.swerve.io.module;

import static edu.wpi.first.units.Units.RPM;
import static frc.robot.constants.SwerveConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

public class ModuleIOTalonFXSparkMax implements ModuleIO {
  private static final double STEER_KP_VOLTS_PER_RADIAN = 5.0;

  private final ModuleConfig config;
  private final TalonFX drive;
  private final SparkMax steer;
  private final CANcoder encoder;
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0);
  private final StatusSignal<Angle> drivePosition;
  private final StatusSignal<AngularVelocity> driveVelocity;
  private final StatusSignal<AngularVelocity> krakenRotorVelocity;
  private final StatusSignal<Voltage> driveVoltage;
  private final StatusSignal<Current> driveCurrent;
  private final StatusSignal<Angle> steerAbsolutePosition;
  private final boolean driveConfigured;
  private final boolean steerConfigured;
  private final boolean encoderConfigured;
  private Rotation2d steerAngle = Rotation2d.kZero;

  public ModuleIOTalonFXSparkMax(ModuleConfig config) {
    this.config = config;
    CANBus bus = new CANBus(CTRE_CAN_BUS);
    drive = new TalonFX(config.driveId(), bus);
    steer = new SparkMax(config.steerId(), MotorType.kBrushless);
    encoder = new CANcoder(config.encoderId(), bus);

    var driveConfig = new TalonFXConfiguration();
    driveConfig.Feedback.SensorToMechanismRatio = DRIVE_REDUCTION;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.MotorOutput.Inverted =
        config.driveInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    driveConfig.CurrentLimits.SupplyCurrentLimit = 40;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.StatorCurrentLimit = 70;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.Slot0.kP = 0.5;
    driveConfig.Slot0.kV = 12.0 * DRIVE_REDUCTION / (KRAKEN_FREE_SPEED_RPM / 60.0);
    driveConfigured = drive.getConfigurator().apply(driveConfig).isOK();

    var steerConfig = new SparkMaxConfig();
    steerConfig.inverted(config.steerInverted()).idleMode(IdleMode.kBrake).smartCurrentLimit(30);
    steerConfigured =
        steer.configure(
                steerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters)
            == REVLibError.kOk;

    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.SensorDirection =
        config.encoderInverted()
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    encoderConfig.MagnetSensor.MagnetOffset = 0.0;
    encoderConfigured = encoder.getConfigurator().apply(encoderConfig).isOK();

    drivePosition = drive.getPosition();
    driveVelocity = drive.getVelocity();
    krakenRotorVelocity = drive.getRotorVelocity();
    driveVoltage = drive.getMotorVoltage();
    driveCurrent = drive.getStatorCurrent();
    steerAbsolutePosition = encoder.getAbsolutePosition();
    BaseStatusSignal.setUpdateFrequencyForAll(
        50, drivePosition, driveVelocity, steerAbsolutePosition);
    BaseStatusSignal.setUpdateFrequencyForAll(20, driveVoltage, driveCurrent, krakenRotorVelocity);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    inputs.driveConnected =
        BaseStatusSignal.refreshAll(drivePosition, driveVelocity).isOK() && driveConfigured;
    BaseStatusSignal.refreshAll(driveVoltage, driveCurrent);
    inputs.drivePositionRad = Units.rotationsToRadians(drivePosition.getValueAsDouble());
    inputs.driveVelocityRadPerSec = Units.rotationsToRadians(driveVelocity.getValueAsDouble());
    inputs.krakenRotorVelocityRpm =
        krakenRotorVelocity.refresh().getStatus().isOK()
            ? krakenRotorVelocity.getValue().in(RPM)
            : Double.NaN;
    inputs.driveAppliedVolts = driveVoltage.getValueAsDouble();
    inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

    inputs.turnEncoderConnected =
        steerAbsolutePosition.refresh().getStatus().isOK() && encoderConfigured;
    double absoluteRotations = steerAbsolutePosition.getValueAsDouble();
    inputs.turnAbsolutePositionRotations = absoluteRotations;
    inputs.turnCalibrated = Double.isFinite(config.forwardReadingRotations());
    if (inputs.turnEncoderConnected && inputs.turnCalibrated) {
      steerAngle = Rotation2d.fromRotations(absoluteRotations - config.forwardReadingRotations());
    }
    inputs.turnPosition = steerAngle;
    inputs.turnVelocityRadPerSec =
        Units.rotationsPerMinuteToRadiansPerSecond(steer.getEncoder().getVelocity())
            / STEER_REDUCTION;
    boolean velocityOk = steer.getLastError() == REVLibError.kOk;
    double appliedOutput = steer.getAppliedOutput();
    boolean appliedOutputOk = steer.getLastError() == REVLibError.kOk;
    inputs.turnAppliedVolts = appliedOutput * steer.getBusVoltage();
    boolean voltageOk = steer.getLastError() == REVLibError.kOk;
    inputs.turnCurrentAmps = steer.getOutputCurrent();
    inputs.turnConnected =
        steerConfigured
            && velocityOk
            && appliedOutputOk
            && voltageOk
            && steer.getLastError() == REVLibError.kOk;

    double neoRotations = steer.getEncoder().getPosition();
    inputs.neoPositionRotations =
        steer.getLastError() == REVLibError.kOk ? neoRotations : Double.NaN;
  }

  @Override
  public void stop() {
    stopDrive();
    steer.stopMotor();
  }

  @Override
  public void stopDrive() {
    drive.stopMotor();
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    drive.setControl(velocityRequest.withVelocity(Units.radiansToRotations(velocityRadPerSec)));
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    double errorRad = rotation.minus(steerAngle).getRadians();
    steer.setVoltage(
        MathUtil.clamp(STEER_KP_VOLTS_PER_RADIAN * errorRad, -STEER_MAX_VOLTS, STEER_MAX_VOLTS));
  }
}
