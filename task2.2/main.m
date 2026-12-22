
clc;
clear;
close all;

%% Simulation parameters
dt = 0.01;
T = 20;

time = 0:dt:T;
N = length(time);

%% Drone parameters
mass = 1.5;
g = 9.81;
Iyy = 0.03;

%% Initial state
% [x; z; theta; vx; vz; omega]

state = [0;
         3;
         0;
         0;
         0;
         0];

%% Data storage
xLog = zeros(1,N);
zLog = zeros(1,N);
thetaLog = zeros(1,N);

xRefLog = zeros(1,N);
zRefLog = zeros(1,N);
thetaRefLog = zeros(1,N);

thrustLog = zeros(1,N);
torqueLog = zeros(1,N);

%% Simulation loop
for k = 1:N

    % Current position
    position = state(1:2);

    % Current velocity
    velocity = state(4:5);

    % Current pitch and angular velocity
    theta = state(3);
    omega = state(6);

    % Generate trajectory
    [xRef, zRef, vxRef, vzRef, axRef, azRef] = trajectoryGeneratorcircle(time(k));

    positionRef = [xRef; zRef];
    velocityRef = [vxRef; vzRef];
    accelerationRef = [axRef; azRef];
    
    % Combined position and attitude controller
    [thrust, torque, thetaRef] = controller(position, velocity, theta, omega, positionRef, velocityRef, accelerationRef,mass, g, Iyy);

    % Update drone dynamics
    state = droneDynamics2D(state, thrust, torque, mass, g, Iyy, dt);

    % Store data
    xLog(k) = state(1);
    zLog(k) = state(2);
    thetaLog(k) = state(3);

    xRefLog(k) = xRef;
    zRefLog(k) = zRef;
    thetaRefLog(k) = thetaRef;

    thrustLog(k) = thrust;
    torqueLog(k) = torque;

end

%% Plot trajectory
figure('Color','w');

plot(xRefLog, zRefLog, '--r', 'LineWidth', 2);
hold on;

plot(xLog, zLog, 'b', 'LineWidth', 1.8);

plot(0, 3, 'go', 'MarkerFaceColor','g');

xlabel('Horizontal Position (m)');
ylabel('Altitude (m)');
title('Quadcopter Circle Trajectory Tracking');

legend('Desired trajectory','Actual trajectory','Start');
axis equal;
grid on;

%% Plot pitch angle
figure('Color','w');

plot(time, rad2deg(thetaLog), 'b', 'LineWidth', 1.5);
hold on;

plot(time, rad2deg(thetaRefLog), '--r', 'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Pitch Angle (degrees)');
title('Drone Pitch Response');

legend('Actual pitch','Desired pitch');
grid on;

%% Plot thrust
figure('Color','w');

plot(time, thrustLog, 'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Thrust (N)');
title('Total Thrust Response');
grid on;

%% Plot torque
figure('Color','w');

plot(time, torqueLog, 'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Torque (Nm)');
title('Pitch Torque Response');
grid on;

%% Animate drone
animateDrone2D(time, xLog, zLog, thetaLog, xRefLog, zRefLog);

