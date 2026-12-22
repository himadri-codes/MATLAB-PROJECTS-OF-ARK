
clc;
clear;
close all;

%% Simulation parameters
dt = 0.01;
T = 10;
time = 0:dt:T;
N = length(time);

%% Drone parameters
mass = 1.5;
g = 9.81;
maxThrust = 30;

%% Desired altitude
zRef = 5;

%% Initial conditions
state = [0; 0];       % [altitude; velocity]

previousError = 0;
integralError = 0;

%% Data storage
altitude = zeros(1,N);
velocity = zeros(1,N);
thrustLog = zeros(1,N);

%% Simulation loop
for k = 1:N

    % Current altitude error
    error = zRef - state(1);

    % PID controller
    [thrust, integralError] = pidController(error, previousError, integralError, dt, mass, g);

    % Apply thrust limit
    thrust = max(0, min(maxThrust, thrust));

    % Update drone dynamics
    state = droneDynamics(state, thrust, mass, g, dt, 0);

    % Store results
    altitude(k) = state(1);
    velocity(k) = state(2);
    thrustLog(k) = thrust;

    % Update previous error
    previousError = error;

end
%% Calculate settling time

tolerance = 0.02 * abs(zRef);

% Find all points outside the settling band
outsideBand = find(abs(altitude - zRef) > tolerance);

if isempty(outsideBand)
    settlingTime = 0;

elseif outsideBand(end) == N
    settlingTime = NaN;

else
    settlingTime = time(outsideBand(end) + 1);
end

disp('-----------------------------')
disp(['Settling Time: ', num2str(settlingTime), ' seconds'])
disp('-----------------------------')
%% Plot altitude
figure;

plot(time, altitude, 'LineWidth', 1.8);
hold on;
yline(zRef, '--r', 'Target altitude');

xlabel('Time (s)');
ylabel('Altitude (m)');
title('Drone Altitude Response');
grid on;

%% Plot thrust
figure;

plot(time, thrustLog, 'LineWidth', 1.8);

xlabel('Time (s)');
ylabel('Thrust (N)');
title('Thrust Response');
grid on;

%% Plot velocity
figure;

plot(time, velocity, 'LineWidth', 1.8);

xlabel('Time (s)');
ylabel('Vertical velocity (m/s)');
title('Vertical Velocity Response');
grid on;

animateDrone(time, altitude, zRef);

