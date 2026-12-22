
clc;
clear;
close all;

%% 1. DRONE PARAMETERS

mass = 1.5;
g = 9.81;
inertia = [0.03; 0.03; 0.05];

dt = 0.01;
simulationTime = 30;

time = 0:dt:simulationTime;
N = length(time);

%% 2. INITIAL DRONE STATE

% [x;y;z;vx;vy;vz;phi;theta;psi;p;q;r]

state = zeros(12,1);
% I have changed the [0;0;3] to [2;0;3]
state(1:3) = [2;0;3];

%% 3. INITIALISE INTEGRAL ERROR

integralpositionError = zeros(3,1);
integralError = zeros(3,1)
previousDesiredAngles = zeros(3,1);

previousAngularVelocityRef = zeros(3,1);

angularVelocityRef = zeros(3,1);

angularAccelerationRef = zeros(3,1);

%% 4. LOGGING ARRAYS

stateLog = zeros(12,N);

referencePositionLog = zeros(3,N);
referenceVelocityLog = zeros(3,N);
referenceAccelerationLog = zeros(3,N);

thrustLog = zeros(1,N);
torqueLog = zeros(3,N);
desiredAnglesLog = zeros(3,N);

%% 5. SIMULATION LOOP

for k = 1:N

    % Current time
    t = time(k);

    % Generate reference trajectory
    [positionRef, velocityRef, accelerationRef] = ...
        trajectoryGeneratorSpiral(t);

    % Extract current drone state
    position = state(1:3);
    velocity = state(4:6);

    attitude = state(7:9);
    angularVelocity = state(10:12);

    % Call controller
    [thrust, torque, desiredAngles, integralpositionError, integralError] = ...
        controller(position, velocity, attitude, angularVelocity, ...
        positionRef, velocityRef, accelerationRef, ...
        angularVelocityRef, angularAccelerationRef, ...
        mass, g, inertia, integralpositionError,integralError, dt);
    %% UPDATE DESIRED ANGULAR REFERENCES

    angleDifference = atan2( ...
        sin(desiredAngles - previousDesiredAngles), ...
        cos(desiredAngles - previousDesiredAngles));

    newAngularVelocityRef = angleDifference/dt;

    newAngularAccelerationRef = ...
        (newAngularVelocityRef - previousAngularVelocityRef)/dt;

    previousDesiredAngles = desiredAngles;

    previousAngularVelocityRef = newAngularVelocityRef;

    angularVelocityRef = newAngularVelocityRef;

    angularAccelerationRef = newAngularAccelerationRef;

    % Log results
    stateLog(:,k) = state;

    referencePositionLog(:,k) = positionRef;
    referenceVelocityLog(:,k) = velocityRef;
    referenceAccelerationLog(:,k) = accelerationRef;

    thrustLog(k) = thrust;
    torqueLog(:,k) = torque;
    desiredAnglesLog(:,k) = desiredAngles;

    % Update drone dynamics
    if k < N
        state = droneDynamics3D( ...
            state, thrust, torque, mass, g, inertia, dt);
    end

end

%% 6. POSITION TRACKING

figure('Name','Position Tracking');

subplot(3,1,1);
plot(time,referencePositionLog(1,:),'r--','LineWidth',1.5);
hold on;
plot(time,stateLog(1,:),'b','LineWidth',1.5);
ylabel('X (m)');
legend('Reference','Actual');
grid on;
title('Position Tracking');

subplot(3,1,2);
plot(time,referencePositionLog(2,:),'r--','LineWidth',1.5);
hold on;
plot(time,stateLog(2,:),'b','LineWidth',1.5);
ylabel('Y (m)');
legend('Reference','Actual');
grid on;

subplot(3,1,3);
plot(time,referencePositionLog(3,:),'r--','LineWidth',1.5);
hold on;
plot(time,stateLog(3,:),'b','LineWidth',1.5);
ylabel('Z (m)');
xlabel('Time (s)');
legend('Reference','Actual');
grid on;

%% 7. 3D TRAJECTORY

figure('Name','3D Trajectory');

plot3(referencePositionLog(1,:), ...
      referencePositionLog(2,:), ...
      referencePositionLog(3,:), ...
      'r--','LineWidth',1.8);

hold on;

plot3(stateLog(1,:), ...
      stateLog(2,:), ...
      stateLog(3,:), ...
      'b','LineWidth',1.5);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('3D Trajectory Tracking');
legend('Reference','Actual');

grid on;
axis equal;
view(3);


%% 8. PLANAR TRAJECTORY COMPARISON

figure('Name','Trajectory Tracking - Plane Views', ...
    'Color','w');

% XY PLANE
subplot(1,3,1);

plot(referencePositionLog(1,:), ...
    referencePositionLog(2,:), ...
    'r--','LineWidth',1.8);

hold on;

plot(stateLog(1,:),stateLog(2,:), ...
    'b','LineWidth',1.5);

xlabel('X (m)');
ylabel('Y (m)');
title('XY Plane');
legend('Desired','Actual');
axis equal;
grid on;

% YZ PLANE
subplot(1,3,2);

plot(referencePositionLog(2,:), ...
    referencePositionLog(3,:), ...
    'r--','LineWidth',1.8);

hold on;

plot(stateLog(2,:),stateLog(3,:), ...
    'b','LineWidth',1.5);

xlabel('Y (m)');
ylabel('Z (m)');
title('YZ Plane');
legend('Desired','Actual');
axis equal;
grid on;

% XZ PLANE
subplot(1,3,3);

plot(referencePositionLog(1,:), ...
    referencePositionLog(3,:), ...
    'r--','LineWidth',1.8);

hold on;

plot(stateLog(1,:),stateLog(3,:), ...
    'b','LineWidth',1.5);

xlabel('X (m)');
ylabel('Z (m)');
title('XZ Plane');
legend('Desired','Actual');
axis equal;
grid on;

%% 8. VELOCITY RESPONSE

figure('Name','Velocity Response');

plot(time,stateLog(4:6,:)','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Velocity Response');

legend('Vx','Vy','Vz');
grid on;

%% 9. ATTITUDE RESPONSE

figure('Name','Attitude Response');

plot(time,rad2deg(stateLog(7:9,:)'),'LineWidth',1.5);

xlabel('Time (s)');
ylabel('Angle (degrees)');
title('Drone Attitude');

legend('Roll','Pitch','Yaw');
grid on;

%% 10. DESIRED VS ACTUAL ATTITUDE

figure('Name','Attitude Tracking');

plot(time,rad2deg(stateLog(7:9,:)'),'LineWidth',1.5);
hold on;

plot(time,rad2deg(desiredAnglesLog'),'--','LineWidth',1.2);

xlabel('Time (s)');
ylabel('Angle (degrees)');
title('Desired vs Actual Attitude');

legend('Actual Roll','Actual Pitch','Actual Yaw', ...
       'Desired Roll','Desired Pitch','Desired Yaw');

grid on;

%% 11. THRUST AND TORQUE

figure('Name','Control Inputs');

subplot(2,1,1);
plot(time,thrustLog,'LineWidth',1.5);
yline(30,'r--');
ylabel('Thrust (N)');
title('Thrust');
grid on;

subplot(2,1,2);
plot(time,torqueLog','LineWidth',1.5);
xlabel('Time (s)');
ylabel('Torque (Nm)');
legend('Roll','Pitch','Yaw');
title('Torque');
grid on;

%% 12. PERFORMANCE

positionError = referencePositionLog - stateLog(1:3,:);

errorMagnitude = vecnorm(positionError);

RMSE = sqrt(mean(errorMagnitude.^2));

fprintf('\n========== PERFORMANCE ==========\n');

fprintf('Position RMSE: %.4f m\n',RMSE);

fprintf('Final position error: %.4f m\n', ...
    norm(positionError(:,end)));

fprintf('Final speed: %.4f m/s\n', ...
    norm(stateLog(4:6,end)));

%% ATTITUDE PERFORMANCE

attitudeErrorLog = atan2( ...
    sin(desiredAnglesLog - stateLog(7:9,:)), ...
    cos(desiredAnglesLog - stateLog(7:9,:)));

attitudeRMSE = sqrt(mean(attitudeErrorLog.^2,2));

fprintf('\n======= ATTITUDE PERFORMANCE =======\n');

fprintf('Roll RMSE: %.4f degrees\n', ...
    rad2deg(attitudeRMSE(1)));

fprintf('Pitch RMSE: %.4f degrees\n', ...
    rad2deg(attitudeRMSE(2)));

fprintf('Yaw RMSE: %.4f degrees\n', ...
    rad2deg(attitudeRMSE(3)));
%% TORQUE SATURATION ANALYSIS

torqueLimits = [0.5; 0.5; 0.25];

saturationCount = abs(torqueLog) >= torqueLimits - 1e-6;

saturationPercentage = 100*sum(saturationCount,2)/N;

fprintf('\n======= TORQUE SATURATION =======\n');

fprintf('Roll Torque Saturation: %.2f%%\n', saturationPercentage(1));

fprintf('Pitch Torque Saturation: %.2f%%\n', saturationPercentage(2));

fprintf('Yaw Torque Saturation: %.2f%%\n', saturationPercentage(3));

%% 13. ANIMATION

animateDrone3D(time,stateLog);

