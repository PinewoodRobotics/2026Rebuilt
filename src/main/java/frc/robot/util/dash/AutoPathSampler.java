package frc.robot.util.dash;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import com.pathplanner.lib.trajectory.PathPlannerTrajectory;

import org.wpilib.math.geometry.Translation2d;

import frc.robot.constant.DashConstants;
import frc.robot.util.dash.DashState.Drive;

public class AutoPathSampler {
  private PathPlannerTrajectory trajectory;
  private double startS;
  private boolean publishNextPoll;
  private long polls;

  public void start(PathPlannerTrajectory trajectory, double nowS) {
    this.trajectory = trajectory;
    this.startS = nowS;
    publishNextPoll = true;
    polls = 0;
  }

  public void stop() {
    if (trajectory == null) {
      return;
    }
    trajectory = null;
    publishNextPoll = true;
  }

  public boolean isActive() {
    return trajectory != null;
  }

  public Optional<DashPathPoint[]> poll(double nowS, Drive drive) {
    if (trajectory != null && drive != Drive.AUTO) {
      stop();
    }
    polls++;
    if (!publishNextPoll && (trajectory == null || polls % DashConstants.kPathLoops != 0)) {
      return Optional.empty();
    }
    publishNextPoll = false;
    return Optional.of(sample(nowS));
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
