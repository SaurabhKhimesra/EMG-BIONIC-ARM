# EMG controlled bionic hand

[![CI](https://github.com/SaurabhKhimesra/EMG-BIONIC-ARM/actions/workflows/ci.yml/badge.svg)](https://github.com/SaurabhKhimesra/EMG-BIONIC-ARM/actions/workflows/ci.yml)

A 3D printed Youbionic hand driven by surface EMG. A MyoWare sensor sits on the
forearm, a Nucleo-F446ZE reads the envelope on its ADC, and five servos on a
PCA9685 pull the fingers into one of three poses. A ROS 2 node reads the board's
serial telemetry and puts it on the graph.

<p align="center">
  <img src="media/hand-servo-bank.jpg" width="330" alt="The printed hand, its five servos and the tendon linkages">
  <img src="media/arm-standing.jpg" width="330" alt="The complete arm standing on its shoulder base">
</p>

## How it works

```mermaid
flowchart LR
  EMG["MyoWare sensor<br/>envelope output"]

  subgraph MCU["Nucleo-F446ZE"]
    ADC["ADC3 IN15<br/>PF5, 12 bit"]
    FILT["digital filter<br/>call commented out"]
    TH["threshold + grip latch"]
    I2C["I2C1<br/>PB8 / PB9"]
    UART["USART3<br/>115200 baud"]
    ADC --> TH
    ADC -.-> FILT
    FILT -.-> TH
    TH --> I2C
    ADC --> UART
  end

  PCA["PCA9685<br/>0x80 at 50 Hz"]
  SERVO["5 servos,<br/>one per finger"]
  NODE["emg_hand_bridge<br/>ROS 2 node"]
  TOPICS["/emg_raw<br/>/gesture<br/>/joint_states"]

  EMG --> ADC
  I2C --> PCA
  PCA --> SERVO
  UART --> NODE
  NODE --> TOPICS
```

The Nucleo samples the EMG envelope on ADC3 channel 15 (pin PF5, 12 bit),
compares that count against three bands, and writes servo angles over I2C to a
PCA9685 at address 0x80 running at 50 Hz. It also prints every sample to USART3,
which on a Nucleo-144 is the ST-Link virtual COM port, so the telemetry comes
back over the same USB cable that powers the board.

| EMG count | Pose | What the hand does |
| --- | --- | --- |
| above 1000 | `grip` | all five fingers close |
| 300 to 700 | `thumb` | fingers close, thumb stays extended |
| below 200 | `open` | all five fingers extend |

The two gaps (200 to 300 and 700 to 1000) match no branch, so the pose holds
while the signal passes through them. A grip also latches: once the hand closes
it stays closed until the signal falls under 200. Without that, relaxing out of
a grip drags the signal back down through the thumb band and the hand flicks
into a thumbs up on its way open.

### On the filter

`main.c` carries a digital filter with a moving average, a high and a low pass
stage, and a flex pattern detector that looks for the small rise and larger dip
I could see in the raw trace. **It is not in the active path.** The call to
`process_emg` is commented out at line 567, so the shipped build feeds the
MyoWare's own envelope output straight into the thresholds. To run on the
filtered signal instead, uncomment that call and the threshold block below it,
which is already written against `filtered_value` and its own set of levels.

There is also an older filter kept in a large comment block further up. That was
my port of an Arduino EMG filter to bare metal C, and I left it in while the
newer one was still settling down.

## Layout

```
firmware/                     STM32CubeIDE project, open this folder in the IDE
  Core/Src/main.c             filtering, gesture thresholds, PCA9685 driver
ros2/
  src/emg_hand_bridge/        telemetry bridge node and its tests
media/                        build photos and a clip from the assembly
```

## Hardware

- Nucleo-F446ZE (STM32F446ZET6)
- MyoWare muscle sensor, envelope output
- PCA9685 16 channel PWM driver
- 5 hobby servos, one per finger
- Separate 5 to 6 V supply for the servos, 3 A or more
- Youbionic printed hand and forearm ([STLs here](https://github.com/Youbionic-com/Youbionic))

| Nucleo pin | Connects to |
| --- | --- |
| PF5 (ADC3_IN15) | MyoWare signal out |
| PB8 (I2C1_SCL) | PCA9685 SCL |
| PB9 (I2C1_SDA) | PCA9685 SDA |
| 3V3, GND | MyoWare power |

Give the PCA9685 its own V+ supply. Five servos stalling at once will pull far
more than the Nucleo's regulator can give, and the board browns out mid grip.

| PCA9685 channel | Finger |
| --- | --- |
| 0 | index |
| 1 | middle |
| 2 | thumb |
| 3 | pinky |
| 4 | ring |

Channel 4 is the one channel `main.c` never labels in a comment, so ring is by
elimination.

The forearm and shoulder base in the photos are printed and assembled, but this
firmware only drives the five finger servos.

## Firmware

Open `firmware/` in STM32CubeIDE with File > Open Projects from File System,
build, and flash over the ST-Link. The project is named `arm bionic` inside the
IDE.

The gesture thresholds are the three comparisons in the main loop, around line
605. The filter constants (`BUFFER_SIZE`, `LOW_PASS_ALPHA`, `HIGH_PASS_ALPHA`
and the rest) sit around line 216, and only take effect if you put the filter
back in the path as described above.

Start with the tendons detached and confirm the fingers sweep to sane angles
before you thread them. The open pose runs the servos to 155 and 160 degrees,
which is near the end of their travel, and a tendon that is a little short will
stall the servo there.

## ROS 2 bridge

```bash
cd ros2
colcon build
source install/setup.bash
ros2 launch emg_hand_bridge bridge.launch.py port:=/dev/ttyACM0
```

| Topic | Type | Contents |
| --- | --- | --- |
| `emg_raw` | `std_msgs/UInt16` | raw ADC counts, as the board sends them |
| `gesture` | `std_msgs/String` | `open`, `thumb` or `grip` |
| `joint_states` | `sensor_msgs/JointState` | commanded finger angles in radians |

You can run the node with no board attached by pointing it at a file of captured
lines:

```bash
printf 'adc_res=120\nadc_res=450\nadc_res=1400\nadc_res=500\nadc_res=150\n' > /tmp/emg.log
ros2 launch emg_hand_bridge bridge.launch.py replay_file:=/tmp/emg.log
```

The parsing and the gesture logic live in `protocol.py` and `gestures.py`, which
import neither rclpy nor pyserial, so the tests run anywhere:

```bash
cd ros2
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

35 tests, no hardware required.

## Limitations

- **The bridge is read only.** The firmware transmits and never listens, so
  nothing in ROS can move the servos. Driving the hand from ROS needs a receive
  path in `main.c` first.
- **`joint_states` is the commanded pose, not a measurement.** These are hobby
  servos with no encoders. The node reruns the firmware's own thresholds on the
  same ADC count to work out where the fingers were told to go.
- **The thresholds are written down twice**, in `main.c` and in `gestures.py`.
  Retune one and you have to retune the other or the two will disagree.
- The thresholds are tuned to one person and one electrode placement. Expect to
  redo them for anyone else.
- Three poses only. The hand has the range for more, but a single EMG channel
  with fixed thresholds does not have the information to pick between them.

## Build photos

<p align="center">
  <img src="media/build-clip.gif" width="300" alt="Assembling the forearm and wrist">
</p>

<p align="center">
  <img src="media/arm-assembled.jpg" width="400" alt="The hand attached to the printed forearm">
  <img src="media/forearm-and-base.jpg" width="230" alt="Forearm and shoulder base with the servo horns fitted">
</p>

The photos are from 2021, when the hand was printed and assembled. The
repository itself went up in 2025.

## Credits

The hand and arm STLs are [Youbionic's](https://github.com/Youbionic-com/Youbionic),
MIT licensed. The first filter in `main.c` was a port of
[YeezB/EMG_Filter](https://github.com/YeezB/EMG_Filter) from Arduino C++ to bare
metal C. Everything else, the STM32 integration, the gesture logic and the ROS 2
bridge, is mine.

## License

MIT, see [LICENSE](LICENSE).
