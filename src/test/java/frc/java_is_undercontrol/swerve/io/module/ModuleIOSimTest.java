package frc.java_is_undercontrol.swerve.io.module;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class ModuleIOSimTest {
  @Test
  void capsSteeringVoltageInBothDirections() {
    assertTrue(HAL.initialize(500, 0));
    var module = new ModuleIOSim();
    var inputs = new ModuleIO.ModuleIOInputs();

    module.setTurnPosition(Rotation2d.fromDegrees(90.0));
    module.updateInputs(inputs);
    assertEquals(2.5, inputs.turnAppliedVolts, 1e-9);

    module.setTurnPosition(Rotation2d.fromDegrees(-90.0));
    module.updateInputs(inputs);
    assertEquals(-2.5, inputs.turnAppliedVolts, 1e-9);
  }
}
