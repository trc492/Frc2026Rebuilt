/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode.indicators;

import trclib.driverio.TrcGamepad;
import trclib.driverio.TrcGamepadRumble;
import trclib.driverio.TrcGamepadRumble.RumblePattern;

/**
 * This class tells the driver what is going on by rumbling the gamepad.
 */
public class RumbleIndicator
{
    // Our shift is about to start.
    public static final String SHIFT_STARTING = "ShiftStarting";

    private static final RumblePattern[] patternPriorities =
    {
        // Highest priority.
        new RumblePattern(SHIFT_STARTING, 1.0, 1.0, 0.5)
        // Lowest priority.
    };

    private final TrcGamepadRumble rumble;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param gamepad specifies the gamepad to rumble.
     */
    public RumbleIndicator(String instanceName, TrcGamepad gamepad)
    {
        rumble = new TrcGamepadRumble(instanceName, gamepad);
        rumble.setPatternPriorities(patternPriorities);
    }   //RumbleIndicator

    /**
     * This method plays a rumble pattern once.
     *
     * @param patternName specifies the name of the pattern.
     */
    public void play(String patternName)
    {
        rumble.setPatternState(patternName, true);
    }   //play

    /**
     * This method stops rumbling.
     */
    public void reset()
    {
        rumble.resetAllPatternStates();
    }   //reset

}   //class RumbleIndicator
