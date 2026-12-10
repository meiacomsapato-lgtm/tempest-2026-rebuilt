package frc.robot;

import static frc.robot.constants.SwerveConstants.BACK_LEFT;
import static frc.robot.constants.SwerveConstants.BACK_RIGHT;
import static frc.robot.constants.SwerveConstants.FRONT_LEFT;
import static frc.robot.constants.SwerveConstants.FRONT_RIGHT;
import static frc.robot.constants.SwerveConstants.KRAKEN_MAX_SPEED_METERS_PER_SECOND;
import static frc.robot.constants.SwerveConstants.LOOP_PERIOD_SECONDS;
import static frc.robot.constants.SwerveConstants.MAX_ROTATION_RADIANS_PER_SECOND;
import static frc.robot.constants.SwerveConstants.MODULE_SPACING_METERS;
import static frc.robot.constants.SwerveConstants.WHEEL_RADIUS_METERS;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.java_is_undercontrol.swerve.Drive;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIO;
import frc.java_is_undercontrol.swerve.io.module.ModuleIO;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class RobotContainerDriveTest {
  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void translatesRelativeToTheFieldAndUsesTheRightStickAndDpadToSpin(boolean xbox) {
    assertTrue(HAL.initialize(500, 0));
    int rightXAxis = xbox ? XboxController.Axis.kRightX.value : PS4Controller.Axis.kRightX.value;
    int leftTriggerAxis =
        xbox ? XboxController.Axis.kLeftTrigger.value : PS4Controller.Axis.kL2.value;
    int resetButton =
        xbox ? XboxController.Button.kStart.value : PS4Controller.Button.kOptions.value;
    CommandScheduler scheduler = CommandScheduler.getInstance();
    var frontLeft = new RecordingModule();
    var frontRight = new RecordingModule();
    var backLeft = new RecordingModule();
    var backRight = new RecordingModule();
    var modules = new RecordingModule[] {frontLeft, frontRight, backLeft, backRight};
    var drive = new Drive(new GyroIO() {}, frontLeft, frontRight, backLeft, backRight);
    new RobotContainer(drive);
    try {
      DriverStationSim.setJoystickAxisCount(0, 6);
      DriverStationSim.setJoystickIsXbox(0, xbox);
      DriverStationSim.setJoystickButtonCount(0, 14);
      DriverStationSim.setJoystickPOVCount(0, 1);
      DriverStationSim.setJoystickPOV(0, 0, -1);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setJoystickAxis(0, leftTriggerAxis, 1.0);
      runTeleop(scheduler);
      assertEquals(0, backRight.steerCommands);

      DriverStationSim.setEnabled(true);
      runTeleop(scheduler);
      for (var module : modules) {
        assertEquals(0, module.steerCommands);
        assertFalse(module.tractionEnabled);
      }

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, -1.0);
      runTeleop(scheduler);
      for (var module : modules) {
        assertEquals(0.0, module.direction.getDegrees(), 1e-9);
        assertTrue(module.tractionEnabled);
        assertEquals(KRAKEN_MAX_SPEED_METERS_PER_SECOND, module.speedMetersPerSecond, 1e-9);
      }

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, -0.55);
      runTeleop(scheduler);
      for (var module : modules) {
        assertEquals(KRAKEN_MAX_SPEED_METERS_PER_SECOND / 2.0, module.speedMetersPerSecond, 1e-6);
      }

      DriverStationSim.setJoystickAxis(0, leftTriggerAxis, 0.0);
      runTeleop(scheduler);
      for (var module : modules) {
        assertEquals(KRAKEN_MAX_SPEED_METERS_PER_SECOND / 2.0, module.speedMetersPerSecond, 1e-6);
      }

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, 0.0);
      runTeleop(scheduler);
      for (var module : modules) {
        assertFalse(module.tractionEnabled);
      }

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, 1.0);
      runTeleop(scheduler);
      for (var module : modules) {
        assertTrue(module.tractionEnabled);
        assertEquals(-KRAKEN_MAX_SPEED_METERS_PER_SECOND, module.speedMetersPerSecond, 1e-9);
      }

      drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0)));
      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, -1.0);
      for (var module : modules) {
        module.measuredDirection = Rotation2d.fromDegrees(-90.0);
      }
      runTeleop(scheduler);
      for (var module : modules) {
        assertEquals(-90.0, module.direction.getDegrees(), 1e-9);
        assertEquals(KRAKEN_MAX_SPEED_METERS_PER_SECOND, module.speedMetersPerSecond, 1e-9);
      }

      frontLeft.measuredDirection = Rotation2d.fromDegrees(135.0);
      frontRight.measuredDirection = Rotation2d.fromDegrees(45.0);
      backLeft.measuredDirection = Rotation2d.fromDegrees(-135.0);
      backRight.measuredDirection = Rotation2d.fromDegrees(-45.0);
      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, 0.0);
      DriverStationSim.setJoystickAxis(0, rightXAxis, -1.0);
      runTeleop(scheduler);
      double spinWheelSpeed =
          MAX_ROTATION_RADIANS_PER_SECOND * MODULE_SPACING_METERS / Math.sqrt(2.0);
      assertSpin(modules, spinWheelSpeed);

      DriverStationSim.setJoystickAxis(0, rightXAxis, 0.55);
      runTeleop(scheduler);
      assertSpin(modules, -spinWheelSpeed / 2.0);

      DriverStationSim.setJoystickAxis(0, rightXAxis, 0.0);
      DriverStationSim.setJoystickPOV(0, 0, 270);
      runTeleop(scheduler);
      assertSpin(modules, spinWheelSpeed);

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, -0.55);
      DriverStationSim.setJoystickAxis(0, rightXAxis, 1.0);
      double lateralSpeed = -KRAKEN_MAX_SPEED_METERS_PER_SECOND / 2.0;
      assertChassisSpeeds(scheduler, modules, lateralSpeed, MAX_ROTATION_RADIANS_PER_SECOND);

      DriverStationSim.setJoystickPOV(0, 0, 90);
      assertChassisSpeeds(scheduler, modules, lateralSpeed, -MAX_ROTATION_RADIANS_PER_SECOND);

      DriverStationSim.setJoystickPOV(0, 0, -1);
      assertChassisSpeeds(scheduler, modules, lateralSpeed, -MAX_ROTATION_RADIANS_PER_SECOND);
      DriverStationSim.setJoystickAxis(0, rightXAxis, 0.0);
      assertChassisSpeeds(scheduler, modules, lateralSpeed, 0.0);

      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, 0.0);
      DriverStationSim.setJoystickButton(0, resetButton, true);
      runTeleop(scheduler);
      assertEquals(90.0, drive.getPose().getRotation().getDegrees(), 1e-9);
      for (var module : modules) {
        assertFalse(module.tractionEnabled);
      }

      DriverStationSim.setJoystickButton(0, resetButton, false);
      drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(180.0)));
      DriverStationSim.setJoystickAxis(0, PS4Controller.Axis.kLeftY.value, -0.55);
      assertChassisSpeeds(scheduler, modules, lateralSpeed, 0.0);

      DriverStationSim.setJoystickAxis(0, rightXAxis, 1.0);
      DriverStationSim.setEnabled(false);
      runTeleop(scheduler);
      for (var module : modules) {
        assertFalse(module.tractionEnabled);
      }
    } finally {
      scheduler.cancelAll();
      scheduler.unregisterSubsystem(drive);
      DriverStationSim.resetData();
      DriverStationSim.notifyNewData();
    }
  }

  private static void assertChassisSpeeds(
      CommandScheduler scheduler, RecordingModule[] modules, double lateralSpeed, double rotation) {
    runTeleop(scheduler);
    for (var module : modules) {
      module.measuredDirection = module.direction;
    }
    runTeleop(scheduler);

    var kinematics =
        new SwerveDriveKinematics(
            FRONT_LEFT.location(),
            FRONT_RIGHT.location(),
            BACK_LEFT.location(),
            BACK_RIGHT.location());
    var states = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = new SwerveModuleState(modules[i].speedMetersPerSecond, modules[i].direction);
    }
    ChassisSpeeds actual = kinematics.toChassisSpeeds(states);
    ChassisSpeeds expected =
        ChassisSpeeds.discretize(
            new ChassisSpeeds(0.0, lateralSpeed, rotation), LOOP_PERIOD_SECONDS);
    assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, 1e-6);
    assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, 1e-6);
    assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, 1e-6);
  }

  private static void assertSpin(RecordingModule[] modules, double wheelSpeed) {
    for (var module : modules) {
      assertTrue(module.tractionEnabled);
      assertEquals(0.0, module.direction.minus(module.measuredDirection).getDegrees(), 1e-9);
      assertEquals(wheelSpeed, module.speedMetersPerSecond, 1e-6);
    }
  }

  private static void runTeleop(CommandScheduler scheduler) {
    DriverStationSim.notifyNewData();
    scheduler.run();
    scheduler.run();
  }

  private static class RecordingModule implements ModuleIO {
    boolean tractionEnabled;
    double speedMetersPerSecond;
    Rotation2d direction = Rotation2d.kZero;
    Rotation2d measuredDirection = Rotation2d.kZero;
    int steerCommands;

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      inputs.driveConnected = true;
      inputs.turnConnected = true;
      inputs.turnEncoderConnected = true;
      inputs.turnCalibrated = true;
      inputs.turnPosition = measuredDirection;
    }

    @Override
    public void setTurnPosition(Rotation2d direction) {
      this.direction = direction;
      steerCommands++;
    }

    @Override
    public void setDriveVelocity(double radiansPerSecond) {
      tractionEnabled = true;
      speedMetersPerSecond = radiansPerSecond * WHEEL_RADIUS_METERS;
    }

    @Override
    public void stopDrive() {
      tractionEnabled = false;
      speedMetersPerSecond = 0.0;
    }

    @Override
    public void stop() {
      stopDrive();
    }
  }
}
