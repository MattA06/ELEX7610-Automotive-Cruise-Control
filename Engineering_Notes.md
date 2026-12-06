# Engineering Notes and Observations

## 1. Project Selection

I chose to investigate automotive cruise control because of my interest in cars and the opportunity to apply concepts from Linear Physical Systems to a practical engineering problem. I selected the 2026 Toyota GR Supra as the reference vehicle.

## 2. Vehicle Modelling

I initially used the simplified cruise control model provided by the University of Michigan as a starting point. However, I wanted to determine representative vehicle parameters rather than select arbitrary values.

I investigated rolling resistance and aerodynamic drag to determine an equivalent motion resistance coefficient. I decided to retain the simplified linear model to focus on transfer function analysis and feedback control.

## 3. Maximum Driving Force

I investigated the relationship between engine power, drivetrain efficiency, and vehicle velocity to estimate the maximum available driving force.

I decided to use a constant driving-force limit of 9229 N to simplify the saturation investigation. Although the available driving force of an actual vehicle varies with velocity and other operating conditions, this assumption allowed me to investigate the limitations of the controller.

## 4. Initial Operating Conditions

I wanted to represent a vehicle already travelling at highway speeds rather than accelerating from rest. Therefore, I selected an initial velocity of 100 km/h and a reference velocity of 120 km/h.

Deviation variables were introduced to account for the initial operating conditions while maintaining zero initial conditions for transfer function analysis.

## 5. Parameter Investigation

I investigated vehicle mass and motion resistance independently to better understand their effects on the system.

One interesting observation was that increasing motion resistance reduced the settling time but also reduced the final velocity. This demonstrated that a faster response does not necessarily indicate better overall performance.

## 6. Controller Design

I selected the proportional gain based on a desired settling time of approximately five seconds or less.

When introducing integral control, I maintained the same proportional gain to isolate the effects of the integral contribution.

I investigated three integral gains representing overdamped, critically damped, and underdamped characteristic roots.

I initially expected the critically damped condition to eliminate overshoot. However, the simulation results demonstrated that overshoot could still occur because of the zero in the closed-loop transfer function.

I selected an integral gain of 404.25 N/m as a compromise between settling time and overshoot.

## 7. Driving-Force Saturation

When comparing the driving forces requested by the controllers, I observed that the initial requested force exceeded the estimated maximum available driving force.

I also observed that the ideal PI controller requested negative driving force during overshoot recovery.

These observations demonstrated the importance of considering physical limitations rather than relying entirely on ideal transfer function responses.

Driving-force saturation and an anti-windup mechanism were therefore implemented in Simulink.

## 8. Maximum Road Gradient Investigation

I calculated a theoretical maximum road gradient of approximately 65.14% and investigated three conditions in Simulink:

- Below the theoretical maximum: 60%
- At the theoretical maximum: 65.1353%
- Above the theoretical maximum: 70%

An interesting observation was that the vehicle recovered significantly more slowly at the theoretical maximum gradient. I determined that this occurred because the controller was operating at its maximum available driving force, causing the response during saturation to depend on the original vehicle dynamics.

Above the theoretical maximum gradient, the vehicle could no longer maintain the reference velocity.

## 9. Lessons Learned

Throughout this project, I developed a better understanding of:

- Applying differential equations and transfer functions to physical systems.
- Using deviation variables to represent nonzero operating conditions.
- The effects of proportional and integral control.
- The relationship between system poles, zeros, and transient response.
- Disturbance rejection and actuator saturation.
- The importance of verifying theoretical calculations through simulation.
- The limitations of simplified mathematical models.

The project demonstrated that designing a controller involves balancing mathematical performance requirements with the physical limitations of the system.

## 10. Potential Improvements

If I were to continue developing this project, I would investigate nonlinear motion resistance, velocity-dependent driving-force limits, active braking, and controller optimization. I would also consider comparing the simulation results with actual vehicle measurements.
