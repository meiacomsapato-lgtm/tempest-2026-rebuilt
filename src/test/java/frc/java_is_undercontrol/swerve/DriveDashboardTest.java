package frc.java_is_undercontrol.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.java_is_undercontrol.swerve.io.gyro.GyroIO;
import frc.java_is_undercontrol.swerve.io.module.ModuleIO;
import org.junit.jupiter.api.Test;

class DriveDashboardTest {
  @Test
  void publishesSteeringEncoderPositionsAndKrakenRpmInBasicColumns() {
    assertTrue(HAL.initialize(500, 0));
    Drive drive =
        new Drive(
            new GyroIO() {},
            moduleWithReadings(0.125, 2.5, 675.0, true),
            moduleWithReadings(-0.25, -5.0, -1350.0, true),
            moduleWithReadings(0.375, Double.NaN, Double.NaN, true),
            moduleWithReadings(-0.5, 10.0, 0.0, false));

    drive.periodic();

    assertEquals("C=CANcoder N=NEO (rev)", SmartDashboard.getString("DB/String 0", ""));
    assertEquals("M1 C +0.125 N +2.500", SmartDashboard.getString("DB/String 1", ""));
    assertEquals("M2 C -0.250 N -5.000", SmartDashboard.getString("DB/String 2", ""));
    assertEquals("M3 C +0.375 N --", SmartDashboard.getString("DB/String 3", ""));
    assertEquals("M4 C -- N +10.000", SmartDashboard.getString("DB/String 4", ""));
    assertEquals("Kraken rotor (RPM)", SmartDashboard.getString("DB/String 5", ""));
    assertEquals("M1 +675.000", SmartDashboard.getString("DB/String 6", ""));
    assertEquals("M2 -1350.000", SmartDashboard.getString("DB/String 7", ""));
    assertEquals("M3 --", SmartDashboard.getString("DB/String 8", ""));
    assertEquals("M4 +0.000", SmartDashboard.getString("DB/String 9", ""));
  }

  private static ModuleIO moduleWithReadings(
      double cancoderRotations, double neoRotations, double krakenRpm, boolean cancoderConnected) {
    return new ModuleIO() {
      @Override
      public void updateInputs(ModuleIOInputs inputs) {
        inputs.turnEncoderConnected = cancoderConnected;
        inputs.turnAbsolutePositionRotations = cancoderRotations;
        inputs.neoPositionRotations = neoRotations;
        inputs.krakenRotorVelocityRpm = krakenRpm;
      }
    };
  }
}
