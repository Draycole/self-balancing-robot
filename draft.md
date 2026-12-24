# What On Earth is PID?

<br>

<p align="center">
  <img src="assets/pid.gif" width="350">
</p>

hi guys.

PID is a control algorithm that focuses on minimizing error and maintaining stability. When you have an ideal (equilibrium) position that you want your robot to be in, PID is one way to get there.

## Terms

**Equilibrium** - This is the ideal position (or path) you want your robot to be in (or the path you want it to follow). For a drone it could be a point in space, for a car it could be a path, and for a robotic arm it could be a position.

**Error** - The difference between the current state of the robot and the desired state.

**Process Variable** - This is the actual, real-time measurememnt of the current state of the robot. It could be the robot's angle, or the wheel speed.

**Control Variable** - This is the final output command that the controller sends to the robot actuators, like a desired voltage or speed, that corrects the measured error.   

**Integral Windup** - A bug where the Integral term accumulates a massive number while the robot is physically blocked or stuck, causing a wild, uncontrollable surge once the robot is freed.

**Deadband** - A tiny, acceptable range around the equilibrium point where the error is considered "close enough" to zero, preventing the motors from twitching or overheating.


## Math Stuff

The formula for PID is usually written as:


$U = K_p e + K_d\frac{de}{dt} + K_i\int e\,dt$


Where:
- $U$ is the control output.
- $e$ is the error.
- $K_p$ is the proportional gain.
- $K_d$ is the derivative gain.
- $K_i$ is the integral gain.

The three terms each handle a different aspect of the error. Let's break em down.

## Constant Tuning

### $K_p$

$K_p$ is the fundamental term in a PID controller. The simplest form of a PID controller is a P controller. This would only have proportional control.

$
\tau = K_p \cdot \theta
$

If we have only proportional correction in our controller, then the input changes depend only on how much the error is. So if the robot is far from the equilibrium position, then the correction force would be large, and if the error is small then the corrective force would be small.

This sounds alright but there's a hidden issue. If the robot leans too much to the right, the controller applies a leftward force. This force would make the robot pass equilibrium and now be at the left. The controller notices this and applies a rightward force. This control force pushes the robot to the right and now we're right back where we started.

<p align="center">
  <img src="assets/PController.gif" width="350">
</p>

The main issue with proportional control is that it can produce oscillation about the equilibrium point. The controller keeps correcting the error, but because it doesn't account for how fast the robot is moving, it can overcorrect and pass the equilibrium point.

<p align="center">
  <img src="assets/pcontrol-plot.png" width="350">
</p>

As you can see from the plot (pitch refers to the tilt of the robot), the pitch oscillates about the equilibrium position. The control input at the bottom also oscillates and grows with increasing pitch since they are directly proportional. (The straight line is the return to zero after the simulation is finished).

### $K_d$

The D in $K_d$ stands for derivative. It handles derivative control.

$
\tau = K_d \cdot \frac{d\theta}{dt}
$

In derivative control, the torque $\tau$ applies a force according to how fast the error is changing. So in theory, your robot can be far from equilibrium, but as long as the error isn't changing, then the derivative control won't have any effect on the robot.

Let's break it down.

For $K_p$, the torque is applied as a direct response to how much the error, $\theta$, is. So if the robot is tilted $4^\circ$, then the torque would be greater than if it was tilted just $0.5^\circ$. It's a simple direct relationship.

But for $K_d$, the torque is applied based on how fast the robot is falling. If the robot is falling very slowly, $\tau$ would be small. If the robot is falling down very fast, the corrective torque would be very high.

<p align="center">
  <img src="assets/dcontrol-plot.png" width="350">
</p>

The bottom plot is the torque and the top graph is the pitch.

It's a bit difficult to see (you won't even notice it in the simulation) but I hope you're able to get the idea.

The point is that the highest values of the control torque, $\tau$, happen when the pitch changes the fastest. So during extreme spikes and dips, that's when the correction is the strongest.

So this is nice because it helps us correct the oscillation that happens with a solo P controller. By adjusting the input based on how fast the robot is falling (not just how far), we're able to slow down its movement as it approaches equilibrium.

But there's a fat disadvantage.

Imagine for some reason I'm able to get my robot to balance in an awkward position.

<p align="center">
  <img src="assets/dcontrol-akwbalance.png" width="350">
</p>

If the robot is able to stay still in this position, the rate of change of $\theta$ is zero because it's stable. But it's still very far from equilibrium. The derivative controller doesn't know this. That's not its job :(

That's the major drawback of a solo D controller, but as we'll see, when it's paired with a P controller (making a PD), then we have on our hands a much better controller.

### $K_i$

The I in $K_i$ stands for integral.

$
\tau = K_i \int \theta\,dt
$

While P control looks at how much error we currently have, and D control looks at how fast that error is changing, integral control looks at how much error has accumulated over time.

Let's say our robot is supposed to be perfectly upright, but for some reason, there's a small constant disturbance pushing it to one side.

The P controller might eventually settle with a small error. This happens because it needs some error to generate the corrective torque.

The integral controller handles this differently.

It keeps adding up the error over time. So even if the error is very small, as long as it persists, the accumulated error continues to grow. This means the controller gradually increases its corrective output until the error is eliminated (assuming the system has enough control authority).

<!--<p align="center">
  <img src="assets/icontrol-plot.png" width="350">
</p>
-->

Think of it as the controller remembering that it has been making corrections for a while and deciding that perhaps it needs to do something more substantial.

But there's a problem here too.

If the accumulated error becomes too large, the controller might continue applying a large correction even after the robot has passed the equilibrium point. This can cause overshoot and instability.

This is called integral windup, and it's one of the reasons why we don't just keep increasing $K_i$ indefinitely.

### So why PID?

Now we have three different terms:

- **P** responds to how far we are from equilibrium.
- **I** responds to how long we've been away from equilibrium.
- **D** responds to how quickly we're moving away from or towards equilibrium.

Each of the terms deals with a flaw that the other doesn't cover.

When properly tuned, they work together to give us a controller that can respond to errors, reduce oscillations and eliminate persistent steady-state error.

And that's the basic idea behind PID!

---

# Okay, But Why Do We Need Two Controllers?

So far, we've been talking about controlling one variable. We have a desired position, we measure the current position, calculate the error and use PID to correct it.

But our robot has a slightly more complicated problem.

We're building a two-wheeled self-balancing robot.

And there are actually two things we want it to do:

1. Stay upright.
2. Move to a desired position.

These sound like they should be the same problem, but they're not.

Let's look at what happens when we try to control them independently.

## 1. Angle Control

First, let's forget about moving anywhere.

All we want is for the robot to remain upright.

Our equilibrium position is now simply:

$
\theta_{desired} = 0
$

We measure the robot's pitch, calculate the error and use a PID controller to determine the motor torque needed to keep it upright.

<p align="center">
  <img src="assets/angle-control.gif" width="450">
</p>

And it works!

The robot can maintain its upright position, correcting itself whenever it starts leaning in either direction.

But there's a problem.

Notice that the robot doesn't really care about its position along the ground. Its only responsibility is to keep its pitch at zero.

So if it starts moving forward, like in the gif, the controller will happily keep it upright while it continues moving forward.

It can balance perfectly and still drive itself straight into a wall.

Not exactly what we want.

This is why we need another controller.

## 2. Position Control

Now let's consider the opposite problem.

What if we only cared about the robot's position?

We want it to remain at a particular position along the X-axis.

$
x_{desired} = 0
$

We can measure its current position and use a PD controller to calculate the correction needed to bring it back.

<p align="center">
  <img src="assets/x-control.gif" width="450">
</p>

So you can see, very hilariously, that all the controller cares about is keeping the robot on the horizontal line. It's only clamp is getting the x position as close to the equilibrium as possible. 

Since the controller's only goal is to get the robot back to x=0, it doesn't worry itself with keeping it up.

So this is good for getting the robot to get back to one place, but horrible for keeping it upright.

<br>

So we have two controllers, each solving a different problem, but neither one can do everything we need.

How do we combine them?

## 3. Cascaded Control!

This is where things get interesting.

Instead of having both controllers independently fight for control of the motors, we can arrange them in a hierarchy.

This is called cascaded control.

The idea is pretty simple:

- The outer controller handles the robot's position.
- The inner controller handles the robot's angle.

The outer controller doesn't directly control the motors. Instead, it calculates the desired pitch angle that would move the robot towards its target position.

The inner controller then takes that desired pitch and works to achieve it by controlling the motor torque.

In other words, the position controller tells the robot how much it should lean, while the angle controller makes sure it actually achieves that lean.

<p align="center">
  <img src="assets/cascaded-control.png" width="500">
</p>

### Why PID for the inner loop?

The angle controller needs to respond quickly and keep the robot upright.

We use all three PID terms here:

- P responds to the difference between the desired pitch and actual pitch.
- D helps dampen the robot's movement and reduces oscillation.
- I helps eliminate persistent angle errors.

This gives us a controller that can maintain the desired angle while responding to disturbances.

### Why PD for the outer loop?

The position controller has a slightly different responsibility.

It calculates the desired pitch based on how far the robot is from its target position and how quickly its position is changing.

$
\theta_{desired} = K_{px}e_x + K_{dx}\frac{de_x}{dt}
$

The proportional term tells the robot how much it needs to lean based on its position error.

The derivative term tells it how quickly its position is changing, helping it slow down as it approaches the target.

We don't necessarily need an integral term here. Adding one can cause accumulated position error to generate increasingly large pitch commands, which can lead to excessive leaning and integral windup.

For this implementation, PD is sufficient for the outer position loop.

### Putting Everything Together

So our control architecture looks something like this:

1. Measure the robot's current X position.
2. Calculate the position error.
3. Use the outer PD controller to determine the desired pitch.
4. Measure the actual pitch.
5. Use the inner PID controller to calculate the motor input.
6. Repeat!

tada!

We now have a robot that can balance itself while also controlling where it moves.

<p align="center">
  <img src="assets/pid.gif" width="450">
</p>

The final simulation combines both controllers, allowing the robot to maintain its upright position while responding to position commands.

---

# Running the Simulations

All the simulation scripts are located in the `sim/` directory.

| File | Description |
|---|---|
| `sim/angle_pid.py` | Demonstrates upright angle control using PID. |
| `sim/xcontrol_pid.py` | Demonstrates position control using PD. |
| `sim/pid.py` | Combines both controllers to achieve cascaded position and angle control. |

### Controls

For the final simulation:

- **P** - Drive to the right.
- **Q** - Drive to the left.
- **↑ (Up Arrow)** - Apply a forward movement command.

The individual simulations are also worth exploring. Try changing the controller gains and observe how the robot responds.

# Final Thoughts

And that's essentially what we're doing here!

PID isn't some magical algorithm that automatically makes robots stable. It's a control technique that gives us a systematic way of responding to errors.

The interesting part is understanding what we're controlling, what we want the system to achieve and how we can structure our controllers to make that happen.

Feel free to explore the scripts, play around with the gains and see what happens.

Happy building! :)