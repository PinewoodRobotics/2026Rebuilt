package frc.robot.util.dash;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public record DashPathPoint(float x, float y) {
  public static final Struct<DashPathPoint> struct = new Struct<>() {
    @Override
    public Class<DashPathPoint> getTypeClass() {
      return DashPathPoint.class;
    }

    @Override
    public String getTypeName() {
      return "DashPathPoint";
    }

    @Override
    public int getSize() {
      return 2 * FLOAT_SIZE;
    }

    @Override
    public String getSchema() {
      return "float x;float y";
    }

    @Override
    public DashPathPoint unpack(ByteBuffer bb) {
      return new DashPathPoint(bb.getFloat(), bb.getFloat());
    }

    @Override
    public void pack(ByteBuffer bb, DashPathPoint value) {
      bb.putFloat(value.x);
      bb.putFloat(value.y);
    }

    @Override
    public boolean isImmutable() {
      return true;
    }
  };
}
