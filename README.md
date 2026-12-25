# Self Balaning Robot

This repo walks you through the different ways of balancing a two-wheeled upright self-balancing robot.  

Starting with PID (Proportional-Integral-Derivative), we learn hwo to implement the algorithm and arrive at optimal values for $K_p$, $K_d$ & $K_i$ while also walking through why we need two cascaded controllers for balancing the robot.

| <img src="assets/lance_1.png" width="400"> | <img src="assets/lance.png" width="400"> |
| :---: | :---: |
| Model Overview | Robot in Sim Environment |


The PID walkthrough is covered in [PID.md](./PID.md) and explains the buildup of how we arrived at the final balanced robot from scratch

<p align="center">
  <img src="assets/pid.gif" width="350">
  <br>
  <em>PID based self-balancing robot</em>
</p>



