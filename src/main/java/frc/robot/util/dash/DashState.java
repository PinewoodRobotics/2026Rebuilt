package frc.robot.util.dash;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public record DashState(Drive drive, AllianceColor alliance) {
  public enum Drive {
    PARKED(1),
    HOLD(2),
    HUMAN(3),
    AUTO(4),
    FSD(5),
    TEST(6),
    FAULT(7),
    ESTOP(8);

    public final int value;

    Drive(int value) {
      this.value = value;
    }

    static Drive fromValue(int value) {
      for (Drive drive : values()) {
        if (drive.value == value) {
          return drive;
        }
      }
      throw new IllegalArgumentException("Unknown drive state " + value);
    }
  }

  public enum AllianceColor {
    UNKNOWN(0),
    RED(1),
    BLUE(2);

    public final int value;

    AllianceColor(int value) {
      this.value = value;
    }

    static AllianceColor fromValue(int value) {
      for (AllianceColor color : values()) {
        if (color.value == value) {
          return color;
        }
      }
      return UNKNOWN;
    }
  }

  public static final Struct<DashState> struct = new Struct<>() {
    @Override
    public Class<DashState> getTypeClass() {
      return DashState.class;
    }

    @Override
    public String getTypeName() {
      return "DashState";
    }

    @Override
    public int getSize() {
      return 2;
    }

    @Override
    public String getSchema() {
      return "enum {PARKED=1,HOLD=2,HUMAN=3,AUTO=4,FSD=5,TEST=6,FAULT=7,ESTOP=8} uint8 drive;"
          + "enum {UNKNOWN=0,RED=1,BLUE=2} uint8 alliance";
    }

    @Override
    public DashState unpack(ByteBuffer bb) {
      return new DashState(Drive.fromValue(Byte.toUnsignedInt(bb.get())),
          AllianceColor.fromValue(Byte.toUnsignedInt(bb.get())));
    }

    @Override
    public void pack(ByteBuffer bb, DashState value) {
      bb.put((byte) value.drive.value);
      bb.put((byte) value.alliance.value);
    }

    @Override
    public boolean isImmutable() {
      return true;
    }
  };
}
