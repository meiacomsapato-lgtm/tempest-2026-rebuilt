package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {
  public Robot() {
    Logger.recordMetadata("ProjectName", "DolphinBot");
    Logger.recordMetadata("Team", "11932");
    Logger.addDataReceiver(new NT4Publisher());
    if (RobotBase.isReal()) {
      Logger.addDataReceiver(new WPILOGWriter("/u/logs"));
    }
    Logger.start();
    new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
