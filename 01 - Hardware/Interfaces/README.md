# MINI P5 local CAD interfaces

| Interface | CAD and evidence | Result |
|---|---|---|
| Motor, hub and wheel | [STEP](motor-hub-wheel.step) · [CAD views](motor-hub-wheel.png) · [handoff drawing](09_motor_wheel_mate.png) · [as-built photo](../Images/assembled_motor_wheel.jpeg) | Coaxial with a 13.00 mm gap from the raised motor boss to the raised hub collar. The R14 motor projects 22 mm from the boss, giving 9.00 mm of engagement into the nominal 9.34 mm bore. The four hub holes align with the wheel’s outer holes, and the motor, hub and wheel solids pass the local overlap check. |
| Purple carrier and red MP6500 | [STEP](carrier-and-driver.step) · [CAD views](carrier-and-driver.png) | The two installed pin rows clear the modeled sockets. The assembly is 14.45 mm above the underside of the purple PCB and 15.95 mm high with the solder envelope. The photo-based socket and terminal positions still require a dry fit. |
| Battery and leads | [STEP](battery-with-leads.step) · [CAD views](battery-with-leads.png) · [as-built photo](../Images/battery_leads_and_nano.jpeg) | The nominal paired cable exit is on the short end, 8 mm from the side and halfway through the 28.01 mm thickness. The ±12° splay illustrates one possible cable departure. |

## Outstanding fit checks

- **Motor.** Measure boss height and effective shaft projection before relying on the 9.00 mm CAD engagement.
- **Chassis.** The local studies establish the component layout for these mates. The released P5 chassis needs a separate installed clearance check with the 90 mm wheel sweep, battery removal path, connectors and routed wires.
