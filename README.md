# BUBBLEGUM

Two small combat robots that fight as one team. We came second in the Open Division of the Cambodian Combat Robotics League in May 2026.

<img src="photos/self-right.gif" alt="BUBBLEGUM drives in upside down, rolls itself over with its arm and drives off" width="620">

*It drives in upside down, rolls itself over with its arm and drives off.*

## The robots

![CAD of the two robots, one with its lid on and one with the lid off](photos/cad-both-robots.png)

Each robot has two driven wheels at the back, curved fingers along the front and a lifting arm in the middle. The fingers run along the floor to get under the other robot, and the arm lifts it. The finger blocks are separate pieces, so they can go on one side of the arm or on both.

The body is 3D printed in hard white plastic, with a softer blue skirt around it. With the wheels it's about 36 cm wide. One robot weighed 1,435 g on the scale three days before the event.

<p>
  <img src="photos/robot.jpg" alt="One of the robots on the floor, white lid and blue skirt" width="440">
  <img src="photos/lifter-arm.jpg" alt="Close-up of the lifting arm and its metal strips" width="395">
</p>

## Inside

![The inside of one robot from above, with every part named](photos/cad-inside.png)

| Part | What it does |
| --- | --- |
| ESP32-S3 | Runs my code |
| FlySky FS-iA6B receiver | Gets the sticks from the transmitter over iBUS |
| 2 x BTS7960 (IBT-2) | One motor driver for each wheel |
| 2 geared DC motors | Drive |
| MPU6050 | Gyro for driving straight, and to know which way up it is |
| Servo | Moves the arm |
| 3S battery | Powers everything |

The real one has a lot more wire in it:

<img src="photos/inside.jpg" alt="The real inside of one robot on a scale: ESP32, two motor drivers, receiver, servo and wiring" width="400">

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

I made the robot record itself ten times a second in four short runs: forward, reverse, and a turn each way. The recordings showed three problems.

### The gyro ran out of range

Turning left looked normal. Turning right, the reading went flat at 176 deg/s and stayed there.

![Turn rate against time. The right turn goes flat at 176 degrees per second, the left turn does not](photos/gyro-clipping.png)

The sensor was set to ±250 deg/s, but this one reads 74 deg/s while it's standing still. Take that away and there's only 176 left in one direction. I changed the range to ±1000.

### It let go of its line after a shake

Going forward it stayed within 10 degrees for the whole five seconds. In reverse it ended up 28 degrees off.

![How far the robot turned while driving straight. Reverse swings away twice, both times while the gyro help was off](photos/straight-line.png)

The grey bands are the moments when the gyro help was off, and the two big swings are right there. A shake or a jerk made the code think the robot had been hit, so it let go of the heading. Now a filter in the gyro chip takes the vibration out, and one bump no longer cancels the heading.

### In reverse it was fighting itself

I also add a small fixed correction to the steering, because one side always pulls a little. For reverse I had used the mirror image of the forward one, -0.024.

![The gyro correction in reverse averages +0.022, almost the opposite of the fixed correction of -0.024](photos/reverse-correction.png)

The gyro was adding +0.022 on average, so it spent the whole run cancelling my own number. I set the fixed correction in reverse to zero.

Two more changes made it quicker. The first version had one L298N driving both motors, and now each motor has its own BTS7960. Going from stopped to full power takes about 100 ms instead of 250.

## Results

Cambodian Combat Robotics League, Open Division, 23 May 2026. We won 4 of our 5 matches and finished second. In the semi-final we beat Bob The Builder by pushing it into the pit.

<p>
  <img src="photos/trophy.jpg" alt="The 2nd place trophy for the Open Division" width="250">
  <img src="photos/standings.jpg" alt="Official results table with Bubblegum in second place" width="560">
</p>

[Watch our match against Gambit on the league's stream](https://www.youtube.com/watch?v=sLai5AtuzNw&t=9198s)

## Files

- [firmware](firmware): the code, a PlatformIO project. `pio run -e bot1 -t upload` for the first robot, `bot2` for the second. Only the pins are different.
- [data](data): the recorded runs and the two scripts that draw the graphs
- [photos](photos): photos and CAD pictures

The code started in April 2026 with small test programs for the radio, gyro and motors. The robots fought in May with an earlier version, and this is the one from December 2026.

## Further improvements

- Four driven wheels, for more grip
- A stronger servo for the arm
- Tidier wiring

## Credits

We were a team of three, and I was the lead programmer and builder. I did the ESP32 code, the wiring, the 3D printing and the repairs between matches, and put both robots together with a teammate. Our captain designed the original chassis in Fusion 360. The CAD pictures show that model with the wheels, motors and boards added.

Libraries: [MPU6050](https://github.com/electroniccats/mpu6050) by Electronic Cats and [ESP32Servo](https://github.com/madhephaestus/ESP32Servo).
