package frc.robot;

// Forked from FRC Team 2832 "The Livonia Warriors"

import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/** The DataLogging class contains all the logic for using telemetry. */
@java.lang.SuppressWarnings("java:S6548")
public class DataLogging {

  private final DoubleLogEntry loopTime;
  private double startTime;
  private boolean everBrownout = false;

  private DataLogging() {
    // Starts recording to data log
    DataLogManager.start();
    final DataLog log = DataLogManager.getLog();

    // Record both DS control and joystick data. To
    DriverStation.startDataLog(DataLogManager.getLog(), Constants.LOG_JOYSTICK_DATA);

    loopTime = new DoubleLogEntry(log, "/robot/LoopTime");
  }

  private static class InstanceHolder {
    private static final DataLogging instance = new DataLogging();
  }

  /**
   * Gets the data logging Singleton object.
   *
   * @return DataLogging
   */
  public static DataLogging getInstance() {
    return InstanceHolder.instance;
  }

  /**
   * Runs at each loop slice.. This method should be called in the robotPeriodic method in
   * Robot.java. the code must be the last thing in the method.
   *
   * <pre>{@code
   * //must be at end
   * datalog.periodic();
   * }</pre>
   */
  public void periodic() {

    if (RobotController.isBrownedOut()) {
      everBrownout = true;
    }

    Telemetry.log("Power/Batt Volt", RobotController.getBatteryVoltage());
    Telemetry.log("Power/Brown Out", RobotController.isBrownedOut());
    Telemetry.log("Power/Ever Browned Out", getEverBrownOut());

    if (Constants.LOOP_TIMING_LOG) {
      loopTime.append(Timer.getTimestamp() - startTime);
    }
  }

  public void startLoopTime() {
    startTime = Timer.getTimestamp();
  }

  public final boolean getEverBrownOut() {
    return this.everBrownout;
  }
}
