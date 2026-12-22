
function [thrust, torque, thetaRef] = controller(position, velocity, theta, omega, positionRef, velocityRef, accelerationRef, mass, g, Iyy)

Kp_theta = 784;
Kd_theta = 56;

Kp_pos = 7;
Kd_pos = 5.29;

% Calculate position error
positionError = positionRef-position;

% Calculate velocity error
velocityError = velocityRef-velocity;

% Desired acceleration
accelerationCommand = accelerationRef+Kp_pos*positionError+Kd_pos*velocityError

axCommand = accelerationCommand(1);
azCommand = accelerationCommand(2);

thetaRef = atan(axCommand/(g+azCommand))

% Maximum pitch angle
maxPitch = deg2rad(25);

% Regulate theta
thetaRef = max( min(thetaRef,maxPitch),-maxPitch );

% Calculate required thrust
thrust = mass*(g+azCommand)/cos(theta);

% Maximum thrust
maxthrust=2*mass*g;
thrust = max(min(thrust,maxthrust),0)


% Pitch error
thetaError = thetaRef-theta

% Desired angular acceleration
angularAccelerationCommand = Kp_theta*thetaError-Kd_theta*omega

% Calculate torque
torque = Iyy * angularAccelerationCommand;

% Torque saturation
torque = max(min(torque, 1.0), -1.0);

end
