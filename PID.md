# What On Earth is PID?
  
hi guys.

PID is a control algorithm that focuses on maximizing stability. When you have an ideal (equilibrium) position that you want your robot to be, PID is one way to get there.

## Terms
Equililbrium - This is the ideal position (or path) you want your robot to be (or path you want it to follow). For a drone it could be a point in space, for a car it can be a path, for an arm it could be a position.
  
Error - The difference between the current position of the robot and the equilibrium position.

## Math Stuff
The formula for PID is usually in the form:

U = $K_p$ • e  +  $K_d$ • e'  +  ∫$K_i$ • e

## Constant Tuning
### $K_p$

$K_p$ is the fundamental term in a PID controller, the lowest for of a PID controller is a P controller. This would only have the proportional control. 

$\tau$ = $K_p$• $\theta$

If we have only proportional correction in our controller, then the input changes depend only on how much the error is. So if the robot is far from the eq position, then the correction force would be large, and if the error is small then the corrective force would be small.  
  
This sounds alright but there's a hidden issue. If the robot leans too much the right, the controller applies a leftward force. This force would make the robot pass eq and now be at the left. The cotroller notices this and applies a rightward force. This control force pushes the robot to the right and now we're right bach where we started.  

<p align="center"> <img src="assets/PController.gif" width="350"> </p>

The main issue with proportional control is that it inadvertently produces oscillation about the eq point. So because the forces are both being applied from either side one after the other then periodic motion naturally happens as a result. 

<p align="center"> <img src="assets/pcontrol-plot.png" width="350"> </p>  

As you can see from the plot (pitch refers to the tilt of the robot), the pitch oscillates about the eq position. The control input at the bottom also oscillates and grows with increasing pitch since they are directly proportional. (the straight line is the return to zero after the simulation is finished). 

### $K_d$

The D in $K_d$ stands for derivative, it handles derivative control. 

$\tau$ = $K_d$ •   $\frac{d\theta}{dt}$

In derivative control, the torque $\tau$ applies a force according to how fast the error is changing. So in theory, your robot can be far from eq, but as long as it's stable and not changing (the error doesn't grow or shrink), then the derivative control won't have any effect on the robot.  

Let's break it down.   

For $K_p$, the torque is applied as a direct response to how much the error, $\theta$ is. So if the robot is tilted $4^o$, then the torque would be greater than if it was tilted just $0.5^o$. It's a simple direct relationship.  
But for $K_d$, the torque is applied based on how fast the robot is falling. If the robot is falling very slowly, $\tau$ would be small, if the robot is falling down very fast, the corrective torque would be very high. 

<p align="center"> <img src="assets/dcontrol-plot.png" width="350"> </p>  

The bottom plot is the torque and the top graph is the pitch.  
It's a bit difficult to see (you won't even notice it in the simulation) but I hope you're able to get the idea.  
The point is that the highest values of the the control torque, $\tau$, happen when the pitch changes the fastest. So during extreme spikes and dips, that's when the correction is the strongest.  

So this is nice because it helps us correct the runaway growth that happens with a solo P controller. By adjusting the input based on how fast the robot is falling (not just how far), we're able to slow down our corrective torque the closer we get to eq. 
But there's a fat disadvantage. Imagine for some reason I'm able to get my robot to balance in an akward position.  

<p align="center"> <img src="assets/dcontrol-akwbalance.png" width="350"> </p>

If the robot is able to stay still in this position, the rate of change of $\theta$ is zero because it's stable. But it's still very far from eq. The derivative controller doesn't know this, that's not it's job :(  
That's the major drawback of a solo D controller, but as we'll see, when it's paired with a P controller (making a PD), then we have on our hands a very good algorithm.