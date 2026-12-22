
clc;
clear;
close all;

%% 1. SIMULATION PARAMETERS

dt = 0.01;

%% 2. GENERATE TARGET TRAJECTORY

[targetPosition,targetVelocity,targetAcceleration,time] = ...
    targetTrajectory2D();

N = length(time);


%% 4. INITIAL DRONE STATE

% State = [x; y; vx; vy]

state = zeros(4,1);

% Initial position
state(1:2) = [-10; -10];

%% 5. LOGGING VARIABLES

stateLog = zeros(4,N);
targetLog = zeros(2,N);
referenceLog = zeros(2,N);

distanceLog = zeros(1,N);
relativeVelocityLog = zeros(1,N);

intercepted = false;

%% 6. SIMULATION LOOP

for k = 1:N

    % Current target information
    currentTargetPosition = targetPosition(:,k);
    currentTargetVelocity = targetVelocity(:,k);
    currentTargetAcceleration = targetAcceleration(:,k);

    % Current interceptor state
    position = state(1:2);
    velocity = state(3:4);

    %% GUIDANCE

    [positionRef,velocityRef] = guidance2D( ...
        position,velocity, ...
        currentTargetPosition, ...
        currentTargetVelocity, ...
        currentTargetAcceleration);

    %% CONTROLLER

    accelerationCommand = controller2D( ...
        position,velocity,positionRef,velocityRef);

    %% LOGGING

    stateLog(:,k) = state;
    targetLog(:,k) = currentTargetPosition;
    referenceLog(:,k) = positionRef;

    %% INTERCEPTION METRICS

    distanceLog(k) = norm( ...
        position-currentTargetPosition);

    relativeVelocityLog(k) = norm( ...
        velocity-currentTargetVelocity);

    %% CHECK INTERCEPTION

    if distanceLog(k) <= 0.2 && ...
       relativeVelocityLog(k) <= 0.3

        intercepted = true;

        fprintf('\nINTERCEPTION SUCCESSFUL!\n');
        fprintf('Guidance: %s\n',guidanceMode= 'predictive guidance');
        fprintf('Time: %.2f seconds\n',time(k));
        fprintf('Distance: %.3f m\n',distanceLog(k));
        fprintf('Relative velocity: %.3f m/s\n', ...
            relativeVelocityLog(k));

        break;

    end

    %% UPDATE DRONE DYNAMICS

    if k < N

        state = droneDynamics2D( ...
            state,accelerationCommand,dt);

    end

end

%% 7. FINAL RESULTS

lastIndex = k;

if ~intercepted

    fprintf('\nINTERCEPTION FAILED!\n');

    fprintf('Guidance: %s\n',guidanceMode= 'predictive guidance');

    fprintf('Minimum distance: %.3f m\n', ...
        min(distanceLog(1:lastIndex)));

    fprintf('Final distance: %.3f m\n', ...
        distanceLog(lastIndex));

    fprintf('Final relative velocity: %.3f m/s\n', ...
        relativeVelocityLog(lastIndex));

end

%% 8. ANIMATION

animateInterceptor2D( ...
    time(1:lastIndex), ...
    stateLog(:,1:lastIndex), ...
    targetLog(:,1:lastIndex), ...
    distanceLog(1:lastIndex), ...
    relativeVelocityLog(1:lastIndex));

