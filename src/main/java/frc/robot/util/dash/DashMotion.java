package frc.robot.util.dash;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public record DashMotion(float x, float y, float heading, float vx, float vy, float omega, boolean localized) {
  public static final Struct<DashMotion> struct = new Struct<>() {
    @Override
    public Class<DashMotion> getTypeClass() {
      return DashMotion.class;
    }

    @Override
    public String getTypeName() {
      return "DashMotion";
    }

    @Override
    public int getSize() {
      return 6 * FLOAT_SIZE + BOOL_SIZE;
    }

    @Override
    public String getSchema() {
      return "float x;float y;float heading;float vx;float vy;float omega;bool localized";
    }

    @Override
    public DashMotion unpack(ByteBuffer bb) {
      return new DashMotion(bb.getFloat(), bb.getFloat(), bb.getFloat(), bb.getFloat(), bb.getFloat(),
          bb.getFloat(), bb.get() != 0);
    }

    @Override
    public void pack(ByteBuffer bb, DashMotion value) {
      bb.putFloat(value.x);
      bb.putFloat(value.y);
      bb.putFloat(value.heading);
      bb.putFloat(value.vx);
      bb.putFloat(value.vy);
      bb.putFloat(value.omega);
      bb.put((byte) (value.localized ? 1 : 0));
    }

    @Override
    public boolean isImmutable() {
      return true;
    }
  };
}
