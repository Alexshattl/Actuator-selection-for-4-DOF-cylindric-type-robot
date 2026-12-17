Analysis for worst and best configurations of a 4 DOF cylindric robot, using Matlab code

Next, we proceed with the following commands. First, we import the URDF model. The data format must be row-based. -> 

matlab -> 
%% 1. Import the model from the URDF -> 
robot = importrobot('scara_4dof.urdf');
robot.DataFormat = 'row';

We display the detailed structure and the parameters of complex objects in the command window. -> 

matlab -> 
showdetails(robot); % Check link names and joint limits

Then, we apply inverse kinematics to the robot.

matlab -> 
%% 2. Inverse kinematics solver -> 
ik = inverseKinematics('RigidBodyTree', robot);

We set the orientation degrees of freedom (roll, pitch, yaw) and the Cartesian axes (x, y, z). -> 

matlab -> 
% Weights [Roll Pitch Yaw X Y Z] -> 
% 4 DOF SCARA: only controls Yaw and XYZ position -> 
pesos = [0 0 1 1 1 1];

We return the robot's initial configuration. -> 

matlab -> 
configInicial = homeConfiguration(robot);

X, Y, Z position of the desired pose and a 45° yaw angle. -> 

matlab -> 
%% 3. Desired pose -> 
posDeseada = [0.40, 0.15, 0.22]; % X, Y, Z [m]
yawDeseado = deg2rad(45);

Converts a set of Euler angles into a 4x4 homogeneous transformation matrix representing a pure rotation in 3D space. -> 

matlab -> 
orientacionDeseada = eul2tform([yawDeseado, 0, 0], 'ZYX');

Converts a 3D translation vector into a 4x4 homogeneous transformation matrix. -> 

matlab -> 
poseObjetivo = trvec2tform(posDeseada) * orientacionDeseada; 

We solve the inverse kinematics.

matlab -> 
%% 4. Solve IK -> 
[configSolucion, info] = ik('end_effector', poseObjetivo, pesos, configInicial);

We verify the result, reporting the solver status, the pose error and the number of iterations. If the pose error is greater than 10⁻³, the point must be outside the workspace. -> 

matlab -> 
%% 5. Verify result -> 
fprintf('Solver status: %s\n', info.Status);
fprintf('Pose error: %.2e\n', info.PoseErrorNorm);
fprintf('Iterations: %d\n', info.Iterations);

if info.PoseErrorNorm > 1e-3
    warning('The solution does not converge: the point may be outside the workspace.');
end
disp('Solution [q1(rad), q2(rad), d3(m), q4(rad)]:');
disp(configSolucion);
fprintf('q1 = %.2f°, q2 = %.2f°, d3 = %.3f m, q4 = %.2f°\n', ...
    rad2deg(configSolucion(1)), rad2deg(configSolucion(2)), ...
    configSolucion(3), rad2deg(configSolucion(4)));

We check the positions and yaw reached by the robot using the transform for this robot configuration. -> 

matlab -> 
%% 6. Check with forward kinematics -> 
T = getTransform(robot, configSolucion, 'end_effector');
fprintf('Reached position: [%.3f %.3f %.3f]\n', T(1:3,4));
fprintf('Reached yaw: %.2f°\n', rad2deg(tform2eul(T, 'ZYX')));

We visualize the robot configuration. -> 

matlab -> 
%% 7. Visualize -> 
figure;
show(robot, configSolucion);
hold on;
plot3(posDeseada(1), posDeseada(2), posDeseada(3), 'r*', 'MarkerSize', 12);
title('SCARA - IK Solution');
Exercise 1
Robot: (4 bodies)
Idx  Body Name       Joint Name  Joint Type  Parent Name(Idx)  Children Name(s)
1    link_1          joint_1     revolute    base_link(0)      link_2(2)
2    link_2          joint_2     revolute    link_1(1)         vertical_link(3)
3    vertical_link   joint_3     prismatic   link_2(2)         end_effector(4)
4    end_effector    joint_4     revolute    vertical_link(3)
Solver status: success
Pose error: 9.69e-09
Iterations: 23

Solution [q1(rad), q2(rad), d3(m), q4(rad)]:
   -0.2519    1.3694   -0.0800   -0.3322

q1 = -14.43°, q2 = 78.46°, d3 = -0.080 m, q4 = -19.03°
Reached position: [0.400 0.150 0.220]

Reached yaw: 45.00°
Reached yaw: -0.00°
Reached yaw: 0.00°

Solution: We obtained the following results: the 4 DOF mechanism is solved; the error is practically zero (9.69 × 10⁻⁹); the method needed 23 iterations to find the solution; and the joint configuration found is q1 = -0.2519 rad, q2 = 78.46°, d3 = -0.08 m, q4 = -19.03°. The position obtained from forward kinematics is [x, y, z] = [0.4, 0.15, 0.22]. There are no singularities, and the mechanism is not redundant.

The variation of the end-effector Cartesian coordinates as a function of the joints:

X = L₁ cos(q₁) + L₂ cos(q₁ + q₂),
Y = L₁ sin(q₁) + L₂ sin(q₁ + q₂),
Z = Z₀ − d₃

Derivative of X with respect to q₁: ∂X/∂q₁ = −L₁ sin(q₁) − L₂ sin(q₁ + q₂)
Derivative of X with respect to q₂: ∂X/∂q₂ = −L₂ sin(q₁ + q₂)
Derivative of Y with respect to q₁: ∂Y/∂q₁ = L₁ cos(q₁) + L₂ cos(q₁ + q₂)
Derivative of Y with respect to q₂: ∂Y/∂q₂ = L₂ cos(q₁ + q₂)

The Jacobian of the mechanism is:

J(q) = ∂X/∂q =
| ∂X/∂q₁ ∂X/∂q₂ |
| ∂Y/∂q₁ ∂Y/∂q₂ |

=
| −L₁ sin(q₁) − L₂ sin(q₁ + q₂) −L₂ sin(q₁ + q₂) |
| L₁ cos(q₁) + L₂ cos(q₁ + q₂) L₂ cos(q₁ + q₂) |

The determinant is: det(J(q)) = L₁L₂ sin(q₂)
