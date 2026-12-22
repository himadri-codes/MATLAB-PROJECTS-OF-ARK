
function nextState = droneDynamics(state, thrust, torque, mass, g, Iyy, dt)

% State variables
x = state(1);
z = state(2);
theta = state(3);

vx = state(4);
vz = state(5);
omega = state(6);

% Translational accelerations
ax = (thrust * sin(theta)) / mass;

az = (thrust * cos(theta)) / mass - g;

% Rotational acceleration
angularAcceleration = torque / Iyy;

% Update velocities
nextVx = vx + ax * dt;
nextVz = vz + az * dt;
nextOmega = omega + angularAcceleration * dt;

% Update position and attitude
nextX = x + nextVx * dt;
nextZ = z + nextVz * dt;
nextTheta = theta + nextOmega * dt;

% Return new state
nextState = [nextX;
    nextZ;
    nextTheta;
    nextVx;
    nextVz;
    nextOmega];

end

