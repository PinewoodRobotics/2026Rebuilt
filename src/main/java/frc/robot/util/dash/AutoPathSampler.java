package frc.robot.util.dash;

import java.util.ArrayList;
import java.util.List;

import com.pathplanner.lib.trajectory.PathPlannerTrajectory;

import org.wpilib.math.geometry.Translation2d;

import frc.robot.constant.DashConstants;

public class AutoPathSampler {
  private PathPlannerTrajectory trajectory;
  private double startS;

  public void start(PathPlannerTrajectory trajectory, double nowS) {
    this.trajectory = trajectory;
    this.startS = nowS;
  }

  public void stop() {
    trajectory = null;
  }

  public boolean isActive() {
    return trajectory != null;
  }

  public DashPathPoint[] sample(double nowS) {
    if (trajectory == null) {
      return new DashPathPoint[0];
    }

    double totalS = trajectory.getTotalTimeSeconds();
    List<DashPathPoint> points = new ArrayList<>(DashConstants.kPathMaxPoints);
    for (int k = 0; k < DashConstants.kPathMaxPoints; k++) {
      double t = Math.max(0, nowS - startS) + k * DashConstants.kPathStepS;
      Translation2d p = trajectory.sample(Math.min(t, totalS)).pose.getTranslation();
      points.add(new DashPathPoint((float) p.getX(), (float) p.getY()));
      if (t >= totalS) {
        break;
      }
    }
    return points.toArray(new DashPathPoint[0]);
  }
}
