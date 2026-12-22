
function nextState = droneDynamics3D(state, thrust, torque, mass, g, inertia, dt)

%% EXTRACT STATE

position = state(1:3);
velocity = state(4:6);

phi = state(7);
theta = state(8);
psi = state(9);

p = state(10);
q = state(11);
r = state(12);

Ix = inertia(1);
Iy = inertia(2);
Iz = inertia(3);

%% ROTATION MATRIX: BODY TO WORLD

R = [cos(psi)*cos(theta), ...
    cos(psi)*sin(theta)*sin(phi)-sin(psi)*cos(phi), ...
    cos(psi)*sin(theta)*cos(phi)+sin(psi)*sin(phi);

    sin(psi)*cos(theta), ...
    sin(psi)*sin(theta)*sin(phi)+cos(psi)*cos(phi), ...
    sin(psi)*sin(theta)*cos(phi)-cos(psi)*sin(phi);

    -sin(theta), ...
    cos(theta)*sin(phi), ...
    cos(theta)*cos(phi)];

%% TRANSLATIONAL DYNAMICS

thrustBody = [0; 0; thrust];

gravity = [0; 0; -g];

acceleration = (R*thrustBody)/mass + gravity;

%% ROTATIONAL DYNAMICS

tauPhi = torque(1);
tauTheta = torque(2);
tauPsi = torque(3);

pDot = (tauPhi + (Iy-Iz)*q*r)/Ix;

qDot = (tauTheta + (Iz-Ix)*p*r)/Iy;

rDot = (tauPsi + (Ix-Iy)*p*q)/Iz;

angularAcceleration = [pDot; qDot; rDot];

%% EULER ANGLE RATES

E = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
    0, cos(phi),            -sin(phi);
    0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

eulerRates = E*[p; q; r];

%% STATE INTEGRATION

nextVelocity = velocity + acceleration*dt;

nextPosition = position + nextVelocity*dt;

nextAngularVelocity = [p; q; r] + angularAcceleration*dt;

nextEulerAngles = [phi; theta; psi] + eulerRates*dt;

%% OUTPUT

nextState = [nextPosition;
    nextVelocity;
    nextEulerAngles;
    nextAngularVelocity];

end
