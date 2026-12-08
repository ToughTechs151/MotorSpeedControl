// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.sim;

import com.revrobotics.sim.SparkMaxSim;
import frc.robot.Constants.MotorConstants;
import frc.robot.subsystems.MotorSubsystem;
import frc.sim.Constants.MotorSimConstants;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;

/** A robot motor simulation based on a linear system model with Mech2d display. */
public class MotorModel implements AutoCloseable {

  private final MotorSubsystem motorSubsystem;
  private double simMotorCurrent = 0.0;
  private final SparkMaxSim sparkSim;

  // The motor gearbox represents a gearbox containing one motor.
  private final DCMotor motorGearbox = DCMotor.getNEO(1);

  private final LinearSystem<N1, N1, N1> plant =
      Models.flywheelFromPhysicalConstants(
          motorGearbox, MotorSimConstants.MOTOR_MOI_KG_METERS2, MotorConstants.MOTOR_GEAR_RATIO);

  private final FlywheelSim motorSim = new FlywheelSim(plant, motorGearbox);

  /** Create a new MotorModel. */
  public MotorModel(MotorSubsystem motorSubsystemToSimulate) {

    motorSubsystem = motorSubsystemToSimulate;
    // Setup a simulation of the SparkMax and methods to set values
    sparkSim = new SparkMaxSim(motorSubsystem.getMotor(), motorGearbox);

    // There is nothing to add to the dashboard for this sim since output is motor
    // speed.
  }

  /** Update the simulation model. */
  public void updateSim() {

    motorSim.setInput(motorSubsystem.getVoltageCommand());

    // Next, we update it. The standard loop time is 20ms.
    motorSim.update(0.020);

    double angularVelocityRadPerSec = motorSim.getAngularVelocity();
    // Finally, we set our simulated encoder's readings and simulated battery
    // voltage and save the current so it can be retrieved later.
    sparkSim.iterate(angularVelocityRadPerSec * 60.0 / (2.0 * Math.PI), 12.0, 0.02);
    simMotorCurrent =
        Math.abs(
            motorGearbox.getCurrent(angularVelocityRadPerSec, motorSubsystem.getVoltageCommand()));
    // SimBattery estimates loaded battery voltages
    RoboRioSim.setVInVoltage(BatterySim.calculateDefaultBatteryLoadedVoltage(simMotorCurrent));
  }

  /** Return the simulated current. */
  public double getSimCurrent() {
    return simMotorCurrent;
  }

  @Override
  public void close() {
    // Add closeable objects here
  }
}
