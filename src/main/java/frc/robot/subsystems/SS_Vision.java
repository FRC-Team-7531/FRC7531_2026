// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Telemetry;
import frc.robot.LimelightHelpers.RawDetection;

public class SS_Vision extends SubsystemBase {
  /** Creates a new SS_Vision. */


  //MY NEW VISION THINGY WHATEVER IT DOES:
  //detector (same camera as everything else: limelight-antigua, pipeline 5 = neural detector)
  private final NetworkTable det =
      NetworkTableInstance.getDefault().getTable("limelight-antigua");
    //   NetworkTableInstance.getDefault()
    // .getTable("limelight-antigua")
    // .getEntry("pipeline")
    // .setNumber(5);
  //number get
  private double get(String key) {
    return det.getEntry(key).getDouble(0);
  }

  //getXYAreaEtcLotMoreVariablesThanIwasHoping
  // standard Limelight keys (tv/tx/ty/ta). Old custom keys kept below in case you publish them yourself:
  // public boolean hasObject() { return get("DoesSeeObject") == 1; }
  // public double getXDegree()       { return get("ObjectX"); }
  // public double getYDegree()       { return get("ObjectY"); }
  // public double getArea()    { return get("ObjectArea"); }

  // only counts as an object when the camera is actually on the neural detector pipeline (5),
  // otherwise tv would be reporting AprilTags from pipeline 0
  public boolean hasObject() { return get("getpipe") == 5 && get("tv") == 1; }
  public double getXDegree()       { return get("tx"); }   // degrees, left/right
  public double getYDegree()       { return get("ty"); }   // degrees, up/down
  public double getArea()    { return get("ta"); }   // % of image

  //apparently it needs to divide by 12 because of how the detector thingy works
  public int getCount() {
    return det.getEntry("rawdetections").getDoubleArray(new double[0]).length / 12;
  }


  // --- measure these on your robot ---
private static final double CAMERA_HEIGHT_M = 0.254;   // lens height above floor, is ~ 10 inches
private static final double CAMERA_PITCH_DEG = 20.0; // negative = tilted down, we guessed 20 degrees up becasue why not
private static final double OBJECT_HEIGHT_M = 0.0762;   // center of object above floor, in meters, so this is 3 inches rn

/** Forward distance from camera to object along the floor, meters. NaN if no valid result. */
public double getForwardDistance() {
  if (!hasObject()) return Double.NaN;
  double angleRad = Math.toRadians(CAMERA_PITCH_DEG + getYDegree());
  if (angleRad >= 0) return Double.NaN; // looking at/above horizon, can't hit the floor
  return (CAMERA_HEIGHT_M - OBJECT_HEIGHT_M) / Math.tan(-angleRad);
}

/** Sideways offset, meters. Positive = object is to the right of the camera. */
public double getSidewaysDistance() {
  double forward = getForwardDistance();
  if (Double.isNaN(forward)) return Double.NaN;
  return forward * Math.tan(Math.toRadians(getXDegree()));
}

/** Straight-line distance camera to object on the floor plane, meters. */
public double getGroundDistance() {
  double f = getForwardDistance();
  double s = getSidewaysDistance();
  return Double.isNaN(f) ? Double.NaN : Math.hypot(f, s);
}

  //end of my new vision stuff

  NetworkTable limelightTableAntigua = NetworkTableInstance.getDefault().getTable("limelight-antigua");
  NetworkTable limelightTableBarbuda = NetworkTableInstance.getDefault().getTable("limelight-barbuda");

  public NetworkTableInstance intObjects = NetworkTableInstance.getDefault();
  public NetworkTableEntry getObjectsNumber = intObjects.getTable("# Of Fuel").getEntry("Fuel");
  // note for now that antigua is the only one available

  double[] poseEstimateAntigua;
  double[] poseEstimateBarbuda;

  public SS_Vision() {
    poseEstimateAntigua = limelightTableAntigua.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[6]);
    poseEstimateBarbuda = limelightTableBarbuda.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[6]);
  }

  public void setVariables() {
    limelightTableAntigua = NetworkTableInstance.getDefault().getTable("limelight-antigua");
    limelightTableBarbuda = NetworkTableInstance.getDefault().getTable("limelight-barbuda");

    if (limelightTableAntigua != null) {
      poseEstimateAntigua = limelightTableAntigua.getEntry("botpose_orb_wpiblue").getDoubleArray(poseEstimateAntigua);
    }
    if (limelightTableBarbuda != null) {
      poseEstimateBarbuda = limelightTableBarbuda.getEntry("botpose_orb_wpiblue").getDoubleArray(poseEstimateBarbuda);
    }
  }

  public double[] getPoseEstimateAntigua() {
    return poseEstimateAntigua;
  }

  public double[] getPoseEstimateBarbuda() {
    return poseEstimateBarbuda;
  }
// I like void methods
  @Override
  public void periodic() {
    setVariables(); // keep the pose estimates updating

    // debug output, remove once calibrated
    SmartDashboard.putBoolean("Det/HasObject", hasObject());
    SmartDashboard.putNumber("Det/TX", getXDegree());
    SmartDashboard.putNumber("Det/TY", getYDegree());
    SmartDashboard.putNumber("Det/Forward m", getForwardDistance());
    SmartDashboard.putNumber("Det/Sideways m", getSidewaysDistance());
  }
}