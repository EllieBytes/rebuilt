package frc.robot.util;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class LimitSwitch {
    private DigitalInput input;
    private boolean invert = false;

    public LimitSwitch(int ch) {
        input = new DigitalInput(ch);
    }

    public LimitSwitch(int ch, boolean invert) {
        input = new DigitalInput(ch);
        this.invert = invert;
    }

    /**
     * Reads the limit switch. accounts for invert.
     * @return The value of the switch.
     */
    public boolean read() {
        // Cases:
        // not inverted.
        // switch(true) -> true == !false -> true    (OK)
        // switch(false) -> false == !false -> false (OK)
        // Inverted
        // switch(true) -> true == !true -> false  (OK)
        // switch(false) -> false == !true -> true (OK)
        // It looks strange, but it does function. oddly enough
        return input.get() == !invert;
    }

    /**
     * Reads the raw digital input attached
     * @return the raw digital input value.
     */
    public boolean readRaw() {
        return input.get();
    }

    /**
     * Gets a trigger bound to this switch's read() function.
     * @return
     */
    public Trigger getTrigger() {
        return new Trigger(this::read);
    }
}
