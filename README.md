# BUBBLEGUM

Two small combat robots that fight as one team. We came second in the Open Division of the Cambodian Combat Robotics League in May 2026. (sorry for low quality footage)

<img src="photos/match-dragon-bot.webp" alt="The BUBBLEGUM robot with the red wheels pushes Dragon Bot into the pit" width="800">

*Bubblegum 2 pushing Dragon Bot into the pit, May 2026. Footage: league livestream*

## How it changed

![CAD of the three versions side by side](photos/cad-three-versions.png)

All three have two wheels at the back and a lifting arm in the middle. The front changed each time. Version 1 is shown open and without its wheels.

### Version 1 (Bubblegum 1)

<img src="photos/cad-version-1-top.png" alt="CAD of version 1 from above" width="560">

Our captain designed version 1 in early 2026: a box with a narrow front, two metal strips on the arm and one barbed fork on each side.

### Version 2 (Bubblegum 2)

Our captain and I designed version 2 together, and it fought in the league in May as two robots. The front got wider, the sides became curved, and rows of printed fingers replaced the side forks. In the weeks before the event I lowered the walls and made the soft skirt around the body a separate part.

<p>
  <img src="photos/both-robots-on-scale.jpg" alt="Both robots on a scale that reads 2.960 kg. The one with the red wheels lies on top of the blue one" width="400">
  <img src="photos/lifter-arm.jpg" alt="Close-up of the blue robot's lifting arm, its metal strips and the fingers on both sides" width="412">
</p>

*Left: both robots, 2,960 g, the night before the event. Right: blue robot, front.*

![CAD of the two robots. On the left the one with the red wheels, lid on, on the right the blue one with the lid off](photos/cad-both-robots.png)

The blue one has a block of fingers on each side of the arm and the two metal strips on the arm itself. The fingers run along the floor to get under the other robot, and the arm lifts it. I drove this one.

The one with the red wheels has a wide printed wedge on the arm instead of the metal strips, and one narrow fork on each side. The underside is orange, with black foam tape around the body.

<img src="photos/cad-orange-underneath.png" alt="CAD of the same robot from below" width="430">

Both bodies are 3D printed in hard white plastic. With the wheels, each robot is about 36 cm wide. Three days before the event one of them weighed 1,435 g, with the battery, wheels and front fingers.

### Version 3 (Bubblegum 3)

I designed version 3 for Robot Rumble Season 5 in December. The fingers on version 2 only cover the front. On version 3 they go all the way round: 24 on each side, from the arm around the corner and back to the wheel, and a low comb along the back.

<p>
  <img src="photos/version-3.jpg" alt="Version 3 from above with the lid off. Blue fingers run around the front corners and back to both wheels" width="450">
  <img src="photos/version-3-fingers.jpg" alt="Close-up of the fingers held in their carrier" width="368">
</p>

*Left: version 3, lid off. Right: fingers in the carrier.*

![CAD of version 3 with blue fingers around the front and both sides](photos/cad-version-3.png)

<img src="photos/cad-version-3-top.png" alt="CAD of version 3 from above" width="560">

Every finger is a separate piece in flexible TPU. It slots into a PLA carrier that is screwed to the wall of the robot, and a cap screws down on top to hold the whole row.

It fought on 9 December 2026, with a weight limit of 1,640 g. The fingers, carriers, caps and rear combs are in [cad/version-3](cad/version-3) as STL and STEP files.

## Inside version 2

![The inside of the blue robot from above, with the main parts named](photos/cad-inside.png)

| Part | What it does |
| --- | --- |
| ESP32-S3 | Runs my code |
| MPU6050 | Gyro for driving straight, and to know which way up it is |
| FlySky FS-iA6B receiver | Gets the sticks from the transmitter over iBUS |
| 2 x BTS7960 (IBT-2) | One motor driver for each wheel. Before that, one L298N drove both motors, held to 70% power to stay cool |
| 2 geared DC motors | Drive |
| 60 kg servo | Moves the arm |
| 3S battery | Powers everything |
| Rocker switch | In the battery's minus wire, turns everything off |
| Surpass Hobby ESC | Its 8.4 V output feeds the receiver and the servo |
| 5 V buck converter | Feeds the ESP32 and the logic side of the motor drivers |

![The electronics of BUBBLEGUM in Fritzing, breadboard view](photos/wiring-breadboard.webp)

*The electronics in Fritzing, with the pins of `bot1` in the firmware. Here is the [same circuit as a schematic](photos/wiring-schematic.webp)*

<img src="photos/inside.jpg" alt="The real inside of one robot: receiver, two motor drivers between the motors, battery at the front and a lot of red and purple wire. The servo is out, on the left" width="720">

*Version 2, lid off*

## The lifting arm

The fingers get under the other robot, and the arm lifts it. One servo labelled 60 kg turns the arm, which means 60 kg·cm of torque.

<img src="photos/arm-lift.png" alt="The version 3 arm from above, and below it a graph of the load the servo can hold: 7.2 kg at the end of the printed arm, 8.3 cm out, and 4.7 kg at the tips, 12.7 cm out" width="640">

*Version 3 arm from above and the load it can hold, by calculation. Dashed: one side of a 3 kg robot*

The longer the arm, the less it lifts: 60 kg at 1 cm from the axis is only 4.7 kg at the tips, 12.7 cm out. Lifting one side of a 3 kg robot takes about 1.5 kg, so there was force to spare, and I traded some of it for reach. On version 3 the arm is 7 mm longer. That costs about 0.3 kg of lift, and the tips now end 98.9 mm in front of the body, just inside the league's 100 mm limit.

| Problem | Fix |
| --- | --- |
| Our first plan had two servos on one arm, which push against each other and overheat | One strong servo |
| On our 2025 robot the servo got its power through the receiver, and the small supply couldn't give it enough current | A separate 8.4 V supply for the servo |
| A receiver channel only turns the servo about 90 degrees | The ESP32 reads the stick and sends wider pulses, for the full 180 |
| Getting back up after a flip | In CAD the arm turns 162 degrees, and by calculation the robot tips back onto its wheels at 158 |

## How it drives

| Stick | What it does |
| --- | --- |
| Right stick, up and down | Forward and reverse |
| Right stick, left and right | Steering |
| Left stick, up and down | The arm |
| Left stick, sideways trim | Self-righting on or off |

Two motors are never exactly equal, so the robot curves when you push the stick straight forward. While the steering stick is centred, the code uses the gyro to hold the heading and gives a bit more power to the slower side. Moving the stick switches this off.

If the robot gets flipped, forward becomes backward. The code sees gravity pointing the wrong way and swaps the throttle, so I can keep driving upside down. If it stays upside down for 3 seconds and I haven't touched the arm, the arm pushes by itself, pulls back, and tries again up to 5 times.

If the signal from the receiver stops for a moment, the robot keeps the last command for up to half a second. After that the motors turn off, and they come back on when the signal returns. At power-on they stay off until the sticks are centred.

## Making it drive straight

I logged the robot ten times a second while it drove forward, in reverse and in turns, and fixed what the logs showed.

| Problem | Cause | Fix |
| --- | --- | --- |
| 29 degrees off course after 5 seconds of reverse | The code took a jolt, and after that most likely motor vibration, for a hit and let go of the heading | The gyro chip's own filter, a higher limit for a hit (150 deg/s, before 95), and a jolt no longer cancels the heading |
| Fast right turns all read 176 deg/s | Gyro range too small | Range raised from ±250 to ±1000 deg/s |
| The gyro's help was cancelled out in reverse | A fixed steering correction pushed the opposite way | Fixed correction set to zero in reverse |

## Results

Cambodian Combat Robotics League, Open Division, 23 May 2026. We won 4 of our 5 qualifying matches, beat Bob The Builder in the semi-final by pushing it into the pit, and finished second. The arm servo broke between two rounds, and I soldered in a new one in under ten minutes while they were already calling our team.

<p>
  <img src="photos/trophy.jpg" alt="The 2nd place trophy for the Open Division" width="250">
  <img src="photos/standings.jpg" alt="Official results table with Bubblegum in second place" width="560">
</p>

[Watch our match against Gambit on the league's stream](https://www.youtube.com/watch?v=sLai5AtuzNw&t=9198s)

## Files

- [firmware](firmware): the code, a PlatformIO project. `pio run -e bot1 -t upload` for the first robot, `bot2` for the second. Only the pins are different.
- [cad/version-3](cad/version-3): the fingers, carriers, caps and rear combs of version 3, as STL files and one STEP file
- [photos](photos): photos and CAD pictures

This is the December 2026 version of the code. The robots fought in May with an earlier one.

## Further improvements

- Four driven wheels, for more grip
- A brushless motor for the arm instead of a servo
- Tidier wiring

## Credits

We were a team of three, and I was the lead programmer and builder. I did the ESP32 code, the wiring, the 3D printing and the repairs between matches, and put both robots together with a teammate. Our captain designed version 1 in Fusion 360, starting from the CAD of the [SSP robot kit](https://justcuzrobotics.com/) by Just 'Cuz Robotics. The lifting arm comes from that kit. The captain and I designed version 2 together, and version 3 is my design. In the CAD pictures of versions 2 and 3 the wheels, motors and boards are added.

The match clip is from the league's livestream. Part graphics in the wiring drawings: [Fritzing](https://fritzing.org), [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/), with parts by SparkFun and vanepp.

Libraries: [MPU6050](https://github.com/electroniccats/mpu6050) by Electronic Cats and [ESP32Servo](https://github.com/madhephaestus/ESP32Servo).
