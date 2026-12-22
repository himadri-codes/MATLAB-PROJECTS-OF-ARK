
function stateNext = droneDynamics2D(state,accelerationCommand,dt)

% STATE:
% [x; y; vx; vy]

maxSpeed = 6;

% Extract state
position = state(1:2);
velocity = state(3:4);

% Limit acceleration
maxAcceleration = 4;

accelerationMagnitude = norm(accelerationCommand);

if accelerationMagnitude > maxAcceleration

    accelerationCommand = accelerationCommand * ...
        maxAcceleration/accelerationMagnitude;

end

% Update velocity
velocityNext = velocity + accelerationCommand*dt;

% Limit velocity
speed = norm(velocityNext);

if speed > maxSpeed

    velocityNext = velocityNext * maxSpeed/speed;

end

% Update position
positionNext = position + velocityNext*dt;

% Updated state
stateNext = [
    positionNext;
    velocityNext
    ];

end
