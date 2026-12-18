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

$\tau$ = $K_p$• e

If we have only proportional correction in our controller, then the input changes depend only on how much the error is. So if the robot is far from the eq position, then the correction force would be large, and if the error is small then the corrective force would be small. 


