package frc.robot.util.dash;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public record DashClock(Period period, boolean running, int remainingS) {
  public static final int kNoClock = 65535;
  public static final DashClock kNone = new DashClock(Period.NONE, false, kNoClock);

  public enum Period {
    NONE(0),
    AUTO(1),
    TELEOP(2);

    public final int value;

    Period(int value) {
      this.value = value;
    }

    static Period fromValue(int value) {
      for (Period period : values()) {
        if (period.value == value) {
          return period;
        }
      }
      return NONE;
    }
  }

  public static final Struct<DashClock> struct = new Struct<>() {
    @Override
    public Class<DashClock> getTypeClass() {
      return DashClock.class;
    }

    @Override
    public String getTypeName() {
      return "DashClock";
    }

    @Override
    public int getSize() {
      return 4;
    }

    @Override
    public String getSchema() {
      return "enum {NONE=0,AUTO=1,TELEOP=2} uint8 period;bool running;uint16 remaining_s";
    }

    @Override
    public DashClock unpack(ByteBuffer bb) {
      Period period = Period.fromValue(Byte.toUnsignedInt(bb.get()));
      boolean running = bb.get() != 0;
      return new DashClock(period, running, Short.toUnsignedInt(bb.getShort()));
    }

    @Override
    public void pack(ByteBuffer bb, DashClock value) {
      bb.put((byte) value.period.value);
      bb.put((byte) (value.running ? 1 : 0));
      bb.putShort((short) value.remainingS);
    }

    @Override
    public boolean isImmutable() {
      return true;
    }
  };
}
