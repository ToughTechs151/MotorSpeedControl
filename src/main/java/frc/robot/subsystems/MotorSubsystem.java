// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.MotorConstants;
import frc.robot.util.TunableNumber;

/** Motor with PID plus feedforward speed control. */
public class MotorSubsystem extends SubsystemBase implements AutoCloseable {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final SparkMaxConfig motorConfig;
  private SparkClosedLoopController controller;

  private boolean motorEnabled;
  private double maxSpeed = 0.0;

  // Setup tunable numbers and controllers for the motor.
  private TunableNumber proportionalGain =
      new TunableNumber("Motor Kp", MotorConstants.MOTOR_KP_VOLTS_PER_RPM);
  private TunableNumber staticGain = new TunableNumber("Motor Ks", MotorConstants.MOTOR_KS_VOLTS);
  private TunableNumber velocityGain =
      new TunableNumber("Motor Kv", MotorConstants.MOTOR_KV_VOLTS_PER_RPM);
  private TunableNumber accelerationGain =
      new TunableNumber("Motor Ka", MotorConstants.MOTOR_KA_VOLTS_PER_RPM2);
  private TunableNumber fixedRpm =
      new TunableNumber("Motor Fixed Speed", MotorConstants.MOTOR_FIXED_SPEED_RPM);
  private TunableNumber joystickRpm =
      new TunableNumber("Motor Joystick Speed", MotorConstants.MOTOR_MAX_JOYSTICK_SPEED_RPM);

  /** Create a new motorSubsystem controlled by a Profiled PID COntroller . */
  public MotorSubsystem() {
    motor = new SparkMax(MotorConstants.MOTOR_PORT, MotorType.kBrushless);
    encoder = motor.getEncoder();
    motorConfig = new SparkMaxConfig();

    motorConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(MotorConstants.CURRENT_LIMIT);

    // Setup the encoder scale factors
    motorConfig
        .encoder
        .velocityConversionFactor(MotorConstants.MOTOR_ROTATIONS_PER_ENCODER_ROTATION)
        .positionConversionFactor(MotorConstants.MOTOR_ROTATIONS_PER_ENCODER_ROTATION)
        .quadratureMeasurementPeriod(32)
        .quadratureAverageDepth(8);

    // Closed loop controller on SparkMax
    controller = motor.getClosedLoopController();
    motorConfig.closedLoop.p(proportionalGain.get()).i(0).d(0).outputRange(-1.0, 1.0);
    motorConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(0.0001)
        .i(0)
        .d(0)
        .outputRange(-1.0, 1.0)
        .feedForward
        .kV(velocityGain.get());

    motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    motor.clearFaults();

    DataLogManager.log("Motor firmware version:" + motor.getFirmwareString());

    // Set tolerances that will be used to determine when the motor is at the goal velocity.
    // controller.???(MotorConstants.MOTOR_TOLERANCE_RPM);

    disableMotor();

    // Add buttons for the dashboard
    SmartDashboard.putData(
        "Brake Mode",
        new InstantCommand(() -> setBrakeMode(true)).ignoringDisable(true).withName("Brake Mode"));

    SmartDashboard.putData(
        "Coast Mode",
        new InstantCommand(() -> setBrakeMode(false)).ignoringDisable(true).withName("Coast Mode"));
  }

  @Override
  public void periodic() {

    SmartDashboard.putNumber("motor Voltage", getVoltageCommand());
    SmartDashboard.putNumber("motor Speed", getSpeed());
    SmartDashboard.putNumber("motor Position", encoder.getPosition());
    SmartDashboard.putNumber("motor Current", getCurrent());
    SmartDashboard.putBoolean("motor Enabled", motorEnabled);
    // SmartDashboard.putNumber("motor Setpoint", controller.getSetpoint());
  }

  /** Returns a Command that runs the motor forward at a tunable set speed. */
  public Command runForward() {
    return startEnd(() -> setFixedSetPoint(1.0), this::disableMotor);
  }

  /** Returns a Command that runs the motor in reverse at a tunable set speed. */
  public Command runReverse() {
    return startEnd(() -> setFixedSetPoint(-1.0), this::disableMotor);
  }

  /** Setup the command to control via joystick using a tunable max speed. */
  public Command getJoystickCommand(CommandXboxController driverController) {

    return new FunctionalCommand(
        this::setMaxAndEnable,
        () -> {
          controller.setSetpoint(
              -maxSpeed
                  * MathUtil.applyDeadband(
                      driverController.getLeftY(), MotorConstants.JOYSTICK_DEADBAND),
              ControlType.kVelocity);
        },
        interrupted -> disableMotor(),
        () -> false,
        this);
  }

  /** Set the max speed using the tunable number and enable the motor. */
  private void setMaxAndEnable() {
    maxSpeed = joystickRpm.get();

    // Call enable() to configure and start the controller in case it is not already enabled.
    enableMotor();
  }

  /**
   * Set the setpoint for the motor based on the tunable number. The PIDController drives the motor
   * to this speed and holds it there.
   */
  private void setFixedSetPoint(double scale) {
    controller.setSetpoint(scale * fixedRpm.get(), ControlType.kVelocity);

    // Call enable() to configure and start the controller in case it is not already enabled.
    enableMotor();
  }

  /** Returns whether the motor has reached the set point speed within limits. */
  public boolean motorAtSetpoint() {
    return controller.isAtSetpoint();
  }

  /**
   * Sets up the PID controller to run the motor at the defined setpoint speed. Preferences for
   * tuning the controller are applied.
   */
  private void enableMotor() {

    // Don't enable if already enabled since this may cause control transients
    if (!motorEnabled) {
      loadPidfTunableNumbers();

      // Reset the PID controller to clear any previous state
      motorEnabled = true;

      DataLogManager.log("Motor Enabled");
    }
  }

  /**
   * Disables the PID control of the motor. Sets motor output to zero. NOTE: In this state the motor
   * will slow down until it stops. Motor EMF braking will cause it to slow down faster if that mode
   * is used.
   */
  public void disableMotor() {

    // Clear the enabled flag and update the controller to zero the motor command
    motorEnabled = false;
    // controller.setSetpoint(0.0, ControlType.kVoltage);

    // Cancel any command that is active
    Command currentCommand = CommandScheduler.getInstance().requiring(this);
    if (currentCommand != null) {
      CommandScheduler.getInstance().cancel(currentCommand);
    }
    DataLogManager.log("motor Disabled CurSpeed=" + getSpeed());
  }

  /**
   * Set the motor idle mode to brake or coast.
   *
   * @param enableBrake Enable motor braking when idle
   */
  public void setBrakeMode(boolean enableBrake) {
    SparkMaxConfig brakeConfig = new SparkMaxConfig();
    if (enableBrake) {
      DataLogManager.log("Motor set to brake mode");
      brakeConfig.idleMode(IdleMode.kBrake);
    } else {
      DataLogManager.log("Motor set to coast mode");
      brakeConfig.idleMode(IdleMode.kCoast);
    }
    motor.configure(
        brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /** Returns the motor speed for PID control and logging (Units are RPM). */
  public double getSpeed() {
    return encoder.getVelocity();
  }

  /** Returns the motor commanded voltage. */
  public double getVoltageCommand() {
    return motor.getAppliedOutput() * motor.getBusVoltage();
  }

  /** Returns the motor current. */
  public double getCurrent() {
    return motor.getOutputCurrent();
  }

  /** Returns the motor for simulation. */
  public SparkMax getMotor() {
    return motor;
  }

  /**
   * Load PIDF values that can be tuned at runtime. This should only be called when the controller
   * is disabled - for example from enable().
   */
  private void loadPidfTunableNumbers() {

    // Read and set tunable values for PID controller and Feedforward
    SparkMaxConfig motorConfig = new SparkMaxConfig();
    motorConfig.closedLoop.p(proportionalGain.get()).feedForward.kV(velocityGain.get());
    motor.configure(
        motorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /** Close any objects that support it. */
  @Override
  public void close() {
    motor.close();
  }
}
