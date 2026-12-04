package frc.robot.util;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.Constants;

/**
 * Class for a tunable number. Gets value from dashboard in tuning mode, returns default if not or
 * value not in dashboard. Wrapper for Tunables that adds a global tuning enable.
 */
public class TunableNumber {
  private final TunableDouble tunable;
  private final double defaultValue;

  /**
   * Create a new TunableNumber with the default value
   *
   * @param dashboardKey Key on dashboard
   * @param defaultValue Default value
   */
  public TunableNumber(String dashboardKey, double defaultValue) {
    tunable = Tunables.addDouble(dashboardKey, defaultValue);
    this.defaultValue = defaultValue;
  }

  /**
   * Get the default value for the number that has been set
   *
   * @return The default value
   */
  public double getDefault() {
    return defaultValue;
  }

  /**
   * Publishes a new value. Note that the value will not be returned by {@link #get()} until the
   * next cycle.
   */
  public void set(double value) {
    if (Constants.TUNING_MODE) {
      tunable.set(value);
    }
  }

  /**
   * Get the current value, from dashboard if available and in tuning mode.
   *
   * @return The current value
   */
  public double get() {
    return tunable.get();
  }
}
