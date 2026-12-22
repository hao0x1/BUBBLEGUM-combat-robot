# BUBBLEGUM

Two small combat robots that fight as one team. We came second in the Open Division of the Cambodian Combat Robotics League in May 2026.

<img src="photos/self-right.gif" alt="BUBBLEGUM drives in upside down, rolls itself over with its arm and drives off" width="620">

The arm in the middle lifts other robots. It also gets BUBBLEGUM back on its wheels, which is what it's doing here.

## The robot

<img src="photos/robot.jpg" alt="One of the two BUBBLEGUM robots, white lid and blue base, with the comb and the lifting arm at the front" width="620">

The body is 3D printed, with a wheel at each back corner and curved printed fingers along the front. Between the fingers is the arm, moved by one big servo, with two metal strips on the end.

There are two of them, almost the same. One weighed 1,435 g on the scale three days before the event.

<p>
  <img src="photos/inside.jpg" alt="Inside one robot: ESP32, two motor drivers, receiver, servo and wiring" width="300">
  <img src="photos/lifter-arm.jpg" alt="Close-up of the lifting arm and its metal strips" width="395">
</p>

| Part | What it does |
| --- | --- |
| ESP32-S3 board | Runs the code |
| FlySky FS-iA6B receiver | Gets the sticks from the transmitter over iBUS |
| 2 x BTS7960 (IBT-2) | One motor driver for each wheel |
| 2 geared DC motors | Drive |
| MPU6050 | Gyro for driving straight, and to know which way up it is |
| Servo | The arm |

## How it drives

Two motors are never exactly equal, so the robot curves when you push the stick straight forward. While the steering stick is centred, the code uses the gyro to hold the heading and gives a bit more power to the slower side. As soon as I steer, the gyro lets go.

If the robot gets flipped, forward becomes backward. The code sees gravity pointing the wrong way and swaps the throttle, so I can keep driving upside down. If it stays upside down for 3 seconds and I haven't touched the arm, the arm pushes by itself, pulls back, and tries again up to 5 times.

If the radio drops out for a moment, it keeps the last command for 350 ms. After that the motors turn off, and they stay off until the signal is back and the sticks are centred.

## Problems and fixes

The gyro was hitting its limit. I recorded the robot turning on the spot. Turning left looked normal. Turning right, the reading went flat at 176 deg/s and stayed there.

![Turn rate against time. The right turn goes flat at 176 degrees per second, the left turn does not](photos/gyro-clipping.png)

The sensor was set to ±250 deg/s, but this one reads 74 deg/s while it's standing still. Take that away and there's only 176 left in one direction. I changed the range to ±1000.

The other things I fixed:

| Problem | Cause | Fix |
| --- | --- | --- |
| Pulled to one side in reverse | I used the mirror image of the forward correction. In the recording the gyro was pushing back by almost the same amount the whole time | No fixed correction in reverse |
| Lost its line after every bump | A hit shakes the accelerometer, and the code threw the heading away each time | Keep the heading, because the gyro is fine. Only the upside-down check waits |
| Felt slow | Power was ramped up over 250 ms, and full forward to full reverse took about 370 ms | About 100 ms and 150 ms |
| Needed more motor power | One L298N was driving both motors | One BTS7960 for each motor |

## Results

Cambodian Combat Robotics League, Open Division, 23 May 2026. We won 4 of our 5 matches and finished second. In the semi-final we beat Bob The Builder by pushing it into the pit.

<img src="photos/trophy.jpg" alt="The 2nd place trophy for the Open Division" width="300">

<img src="photos/standings.jpg" alt="Official results table with Bubblegum in second place" width="620">

[Watch our match against Gambit on the league's stream](https://www.youtube.com/watch?v=sLai5AtuzNw&t=9198s)

## Files

- [firmware](firmware): the code, a PlatformIO project. `pio run -e bot1 -t upload` for the first robot, `bot2` for the second. Only the pins are different.
- [data](data): the recorded runs (forward, reverse, left, right) and the script that draws the graph.
- [photos](photos)

The code started in April 2026 with small test programs for the radio, gyro and motors. The robots fought in May with an earlier version, and this is the one from December 2026.

## Further improvements

- Four driven wheels, for more grip
- A stronger servo for the arm
- Tidier wiring

## Credits

We were a team of three, and I was the lead programmer and builder. I did the ESP32 code, the wiring, the 3D printing and the repairs between matches, and put both robots together with a teammate. Our captain designed the original chassis in Fusion 360. Libraries: [MPU6050](https://github.com/electroniccats/mpu6050) by Electronic Cats and [ESP32Servo](https://github.com/madhephaestus/ESP32Servo).
