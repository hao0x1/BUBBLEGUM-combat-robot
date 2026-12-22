# BUBBLEGUM

Two small combat robots that fight as one team. We came second in the Open Division of the Cambodian Combat Robotics League in May 2026.

<img src="photos/self-right.gif" alt="BUBBLEGUM drives in upside down, rolls itself over with its arm and drives off" width="620">

*Self-righting test*

## How it changed

![CAD of the three versions side by side](photos/cad-three-versions.png)

All three have two wheels at the back and a lifting arm in the middle. The front changed each time.

### Version 1

<img src="photos/cad-version-1-top.png" alt="CAD of version 1 from above" width="560">

Our captain designed version 1 in March 2026: a box with a narrow front, two metal strips on the arm and one barbed fork on each side.

### Version 2

Our captain and I designed version 2 together, and it fought in the league in May as two robots. The front got wider, the sides became curved, and rows of printed fingers replaced the side forks. In the three weeks before the event I lowered the walls and made the soft skirt around the body a separate part.

<p>
  <img src="photos/both-robots-on-scale.jpg" alt="Both robots on a scale that reads 2.960 kg. The orange one lies on top of the blue one" width="400">
  <img src="photos/lifter-arm.jpg" alt="Close-up of the blue robot's lifting arm, its metal strips and the fingers on both sides" width="412">
</p>

*Left: both robots, 2,960 g, the night before the event. Right: blue robot, front.*

![CAD of the two robots. On the left the orange one with its lid on, on the right the blue one with the lid off](photos/cad-both-robots.png)

The blue one has a block of fingers on each side of the arm and the two metal strips on the arm itself. The fingers run along the floor to get under the other robot, and the arm lifts it. I drove this one.

The orange one has a wide printed wedge on the arm instead of the metal strips, and one narrow fork on each side. The underside is orange, with black foam tape around the body.

<img src="photos/cad-orange-underneath.png" alt="CAD of the orange robot from below" width="430">

Both bodies are 3D printed in hard white plastic. With the wheels, each robot is about 36 cm wide.

### Version 3

I designed version 3 for Robot Rumble Season 5 in December. The fingers on version 2 only cover the front. On version 3 they go all the way round: 24 on each side, from the arm around the corner and back to the wheel, and a low comb along the back.

<p>
  <img src="photos/version-3.jpg" alt="Version 3 from above with the lid off. Blue fingers run around the front corners and back to both wheels" width="440">
  <img src="photos/version-3-fingers.jpg" alt="Close-up of the fingers held in their carrier" width="385">
</p>

*Left: version 3, lid off. Right: fingers in the carrier.*

![CAD of version 3 with blue fingers around the front and both sides](photos/cad-version-3.png)

<img src="photos/cad-version-3-top.png" alt="CAD of version 3 from above" width="560">

Every finger is a separate piece in flexible TPU. It slots into a PLA carrier that is screwed to the wall of the robot, and a cap screws down on top to hold the whole row.

It fought on 9 December 2026. The parts are in [cad/version-3](cad/version-3) as STL and STEP files.

## Inside version 2

![The inside of the blue robot from above, with every part named](photos/cad-inside.png)

| Part | What it does |
| --- | --- |
| ESP32-S3 | Runs my code |
| MPU6050 | Gyro for driving straight, and to know which way up it is |
| FlySky FS-iA6B receiver | Gets the sticks from the transmitter over iBUS |
| 2 x BTS7960 (IBT-2) | One motor driver for each wheel |
| 2 geared DC motors | Drive |
| Servo | Moves the arm |
| 3S battery | Powers everything |
| Surpass Hobby ESC | Only used for its 8.4 V output, which feeds the receiver and the servo |
| 5 V buck converter | Feeds the ESP32 |

<img src="photos/inside.jpg" alt="The real inside of one robot: receiver, two motor drivers between the motors, battery at the front and a lot of red and purple wire. The servo is out, on the left" width="720">

*Version 2, lid off*

## How it drives

| Stick | What it does |
| --- | --- |
| Right stick, up and down | Forward and reverse |
| Right stick, left and right | Steering |
| Left stick, up and down | The arm |
| Left stick, sideways trim | Self-righting on or off |

Two motors are never exactly equal, so the robot curves when you push the stick straight forward. While the steering stick is centred, the code uses the gyro to hold the heading and gives a bit more power to the slower side. As soon as I steer, the gyro lets go.

If the robot gets flipped, forward becomes backward. The code sees gravity pointing the wrong way and swaps the throttle, so I can keep driving upside down. If it stays upside down for 3 seconds and I haven't touched the arm, the arm pushes by itself, pulls back, and tries again up to 5 times.

If the radio drops out for a moment, it keeps the last command for 350 ms. After that the motors turn off, and they stay off until the signal is back and the sticks are centred.

## Making it drive straight

I logged the robot ten times a second in four short runs: forward, reverse, and a turn each way. The logs showed three problems.

### The gyro ran out of range

Left turns read normally. Right turns went flat at 176 deg/s.

![Turn rate against time. The right turn goes flat at 176 degrees per second, the left turn does not](photos/gyro-clipping.png)

The sensor was set to ±250 deg/s and reads 74 deg/s standing still, which leaves only 176 deg/s in one direction. I changed the range to ±1000 deg/s.

### Vibration cancelled the heading

Over five seconds the robot stayed within 10 degrees going forward, but ended up 28 degrees off in reverse.

![How far the robot turned while driving straight. Reverse swings away twice, both times while the gyro help was off](photos/straight-line.png)

Both big swings happened while the gyro help was off. The code read a shake or a jerk as a hit and dropped the heading. A filter in the gyro chip now takes the vibration out, and one bump no longer cancels the heading.

### Two corrections cancelled out in reverse

The steering also has a small fixed correction, because one side always pulls a little. In reverse it was -0.024, the mirror image of the forward value.

![The gyro correction in reverse averages +0.022, almost the opposite of the fixed correction of -0.024](photos/reverse-correction.png)

The gyro was adding +0.022 on average, so the two cancelled out. I set the fixed correction in reverse to zero.

Two more changes made it quicker. Each motor now has its own BTS7960 instead of sharing one L298N, and going from stopped to full power takes about 100 ms instead of 250.

## Results

Cambodian Combat Robotics League, Open Division, 23 May 2026. We won 4 of our 5 matches and finished second. In the semi-final we beat Bob The Builder by pushing it into the pit.

<p>
  <img src="photos/trophy.jpg" alt="The 2nd place trophy for the Open Division" width="250">
  <img src="photos/standings.jpg" alt="Official results table with Bubblegum in second place" width="560">
</p>

[Watch our match against Gambit on the league's stream](https://www.youtube.com/watch?v=sLai5AtuzNw&t=9198s)

## Files

- [firmware](firmware): the code, a PlatformIO project. `pio run -e bot1 -t upload` for the first robot, `bot2` for the second. Only the pins are different.
- [cad/version-3](cad/version-3): the fingers, carriers, caps and rear combs of version 3, as STL files and one STEP file
- [data](data): the recorded runs and the two scripts that draw the graphs
- [photos](photos): photos and CAD pictures

The code started in April 2026 with small test programs for the radio, gyro and motors. The robots fought in May with an earlier version, and this is the one from December 2026.

## Further improvements

- Four driven wheels, for more grip
- A stronger servo for the arm
- Tidier wiring

## Credits

We were a team of three, and I was the lead programmer and builder. I did the ESP32 code, the wiring, the 3D printing and the repairs between matches, and put both robots together with a teammate. Our captain designed version 1 in Fusion 360, starting from the CAD of the [SSP robot kit](https://justcuzrobotics.com/) by Just 'Cuz Robotics. The lifting arm comes from that kit. The captain and I designed version 2 together, and version 3 is my design. The CAD pictures show those models with the wheels, motors and boards added.

Libraries: [MPU6050](https://github.com/electroniccats/mpu6050) by Electronic Cats and [ESP32Servo](https://github.com/madhephaestus/ESP32Servo).
