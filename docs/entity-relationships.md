# Entity Relationships: Sensors, Actuators, VFD and Kinematics

This diagram shows how the TBM's sensors, the hexapod actuators, the cutterhead drive (VFD) and the kinematics code connect to each other.

- **Boards and links:** board names (NAV, HEX, GRP), the ground controller and the VFD link are from `CUH_TBC_PDB 2026.pdf` (software architecture and power slides).
- **Hardware specs:** part numbers and specs are from the datasheets in the project root.
- **Boards:** every board (NAV, HEX, rear gripper, front gripper, power distribution) is a custom breakout PCB carrying a Teensy 4.1 with Ethernet, and all of them are on the machine. Each one advertises a JSON command schema to the ground controller (PDB slides 21 and 25–26).
- **Ground computer:** the above-ground computer runs the application that operates every board: the controller (message broker), the GUI and GNC/kinematics.
- **Kinematics library:** the IK/FK code. In this repo that is `src/hexapod.js`, which does the job of the team's GNC/inverse-kinematics block.

```mermaid
erDiagram
    GROUND_COMPUTER ||--|| GROUND_CONTROLLER : "runs"
    GROUND_COMPUTER ||--|| GNC_MODULE : "runs"
    GROUND_CONTROLLER ||--|| GNC_MODULE : "routes commands and telemetry"
    GNC_MODULE ||--|| KINEMATICS_LIB : "calls"
    KINEMATICS_LIB }o--|| HEXAPOD_GEOMETRY : "parameterized by"
    KINEMATICS_LIB ||--o{ LEG_SETPOINT : "IK produces 6 per pose"
    HEX_BOARD ||--o{ LEG_SETPOINT : "executes"
    HEX_BOARD ||--o{ LEG_MEASUREMENT : "reports"
    KINEMATICS_LIB ||--o{ LEG_MEASUREMENT : "FK consumes"
    KINEMATICS_LIB }o--|| NAV_BOARD : "FK guess seeded by attitude"

    GROUND_CONTROLLER ||--|| NAV_BOARD : "TCP over Ethernet"
    GROUND_CONTROLLER ||--|| HEX_BOARD : "TCP over Ethernet"
    GROUND_CONTROLLER ||--|| GRP_BOARD : "TCP over Ethernet"
    GROUND_CONTROLLER ||--|| FRONT_GRP_BOARD : "TCP over Ethernet"
    GROUND_CONTROLLER ||--|| POWER_DIST_BOARD : "TCP over Ethernet"

    HEX_BOARD ||--|{ ACTUATOR : "drives via H-bridge PWM"
    ACTUATOR ||--|| HALL_ENCODER : "built in"
    ACTUATOR ||--|| STRING_POT : "length measured by"
    ACTUATOR ||--|| THERMISTOR : "monitored by"
    ACTUATOR }|--|| BALL_JOINT : "pinned to, x2 per leg"
    HEX_BOARD ||--|{ HALL_ENCODER : "counts A/B quadrature"
    HEX_BOARD ||--|{ STRING_POT : "reads 0-10 V analog"

    NAV_BOARD ||--|{ IMU : "UART"
    NAV_BOARD ||--|{ INCLINOMETER : "reads 4-20 mA"
    NAV_BOARD ||--|{ THERMISTOR : "reads all 9"

    GRP_BOARD ||--|{ REAR_GRIPPER_ACTUATOR : "relay on/off"
    FRONT_GRP_BOARD ||--|{ FRONT_GRIPPER_VALVE : "switches solenoids"
    FRONT_GRIPPER_VALVE ||--|| FRONT_GRIPPER_TUBE : "inflates, one per tube"

    POWER_DIST_BOARD ||--|| VFD : "Modbus RS-485"
    VFD ||--|| GEARMOTOR : "480 VAC 3-phase"
    GEARMOTOR ||--|| CUTTERHEAD : "drives at 30 RPM"
    GEARMOTOR ||--|{ THERMISTOR : "monitored by 2"

    GROUND_COMPUTER {
        string location "above ground"
        string runs "controller, GUI, GNC"
    }
    HEXAPOD_GEOMETRY {
        float rear_joint_radius_in "10.37 est"
        float front_joint_radius_in "10.15 est"
        string rear_angles "10,50,130,170,250,290"
        string front_angles "350,70,110,190,230,310"
    }
    KINEMATICS_LIB {
        function legLengths "IK l = R p + D - b"
        function forwardKinematics "Newton-Raphson"
        function legForces "static wrench J f = w"
        function jointAngles "ball cone check"
    }
    ACTUATOR {
        string model "PA-HD3A ACME"
        int rated_dynamic_lb "2698"
        float stroke_in "8"
        float duty "0.20"
    }
    HALL_ENCODER {
        string type "incremental quadrature"
        float counts_per_in "248.92 datasheet"
    }
    STRING_POT {
        string model "SICK BCG08-L1KM03PP"
        string signal "0-10 V absolute"
        float linearity_mm "2.0"
    }
    IMU {
        string model "VectorNav VN-100 Rugged"
        int count "4"
        float pitch_roll_rms_deg "0.5"
    }
    INCLINOMETER {
        string model "SICK TMS88B-AKC360"
        string axes "pitch, roll"
        string location "front section"
    }
    VFD {
        string model "ABB ACS580-01-033A-4"
        string rating "20 HP 480 V 32 A"
    }
    GEARMOTOR {
        string model "SEW RF97DRN132L4"
        string rating "12.5 HP 2183 ft-lb"
    }
    BALL_JOINT {
        float cone_limit_deg "18 est"
        float free_play_in "0.03 est"
    }
```

## Inferred links (to confirm with the team)

| Link | Basis |
|---|---|
| String pots and Hall encoders → HEX board | Inferred: the HEX board drives the actuators. |
| All thermistors (6 actuator, 2 gearmotor, 1 H-bridge) → NAV board | Confirmed by the team. |
| IMUs and inclinometers → NAV board | Inferred: the PDB puts the IMUs and inclinometers in the gearmotor section, and the NAV board is up front. |
| Front grippers → their own board (FRONT_GRP_BOARD) | Confirmed by the team; the board is on the machine. |
| All boards on the machine; ground computer runs the application | Confirmed by the team. |
| Kinematics runs on the ground computer | Documented: GNC/inverse kinematics is in the ground-station software stack, not on a Teensy (PDB software architecture slide). |

The string-pot and Hall-encoder links matter most, because they decide where the two leg-length signals can be fused.
