
function nextState = droneDynamics(state, thrust, mass, g, dt, disturbance)

% State variables
z = state(1);       % Altitude
vz = state(2);      % Vertical velocity

% Newton's second law
acceleration = (thrust - mass*g + disturbance)/mass;

% Update velocity
nextVz = vz + acceleration*dt;

% Update altitude
nextZ = z + nextVz*dt;

% Return updated state
nextState = [nextZ; nextVz];

end
