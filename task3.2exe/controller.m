function [thrust, torque, desiredAngles, integralpositionError, integralError] = controller(position, velocity, attitude, angularVelocity, ...
    positionRef, velocityRef, accelerationRef, ...
    angularVelocityRef, angularAccelerationRef, ...
    mass, g, inertia, integralpositionError, integralError, dt)

%1.outer loop

Kp_pos = [2;2;5];
Ki_pos = [0.05;0.05;0.1]
Kd_pos = [3;3;4];

positionerror= positionRef-position;
velocityerror= velocityRef-velocity;

integralpositionError = integralpositionError + positionerror*dt

integralpositionlimit = [2;2;2]

integralpositionError = max(min(integralpositionError, integralpositionlimit),-integralpositionlimit)

accelerationCommand = accelerationRef+ Kp_pos.*positionerror + Kd_pos.*velocityerror+ Ki_pos.*integralpositionError;

maxHorizontalAcceleration = 2.5;
accelerationCommand(1)= max(min(accelerationCommand(1), maxHorizontalAcceleration), -maxHorizontalAcceleration);
accelerationCommand(2)= max(min(accelerationCommand(2), maxHorizontalAcceleration), -maxHorizontalAcceleration);
accelerationCommand(3) = max(min(accelerationCommand(3), 6), -4);
%2.desired attitude calculation
ax = accelerationCommand(1);
ay = accelerationCommand(2);
az = accelerationCommand(3);

yawref = 0;
%pitch reference
thetaRef = atan2(ax, g + az);
%roll reference
phiRef = atan2(-ay, sqrt(ax^2 + (g+az)^2));
maxRoll = deg2rad(20);
maxPitch = deg2rad(20);
phiRef = max(min(phiRef, maxRoll), -maxRoll);
thetaRef = max(min(thetaRef, maxPitch), -maxPitch);
attituderef = [phiRef;thetaRef;yawref];
desiredAngles = attituderef

% inner loop
Kp_att = [8;8;4];
Ki_att = [0.05;0.05;0.05];
Kd_att = [4;4;3];

attitudeerror = attituderef - attitude;

integralError = integralError + attitudeerror*dt;

integrallimit = [0.3;0.3;0.3];

integralError = max(min(integralError, integrallimit), -integrallimit);

 
% torque calculation
phi=attitude(1)
theta=attitude(2)

omega=angularVelocity

E = [1, sin(attitude(1))*tan(attitude(2)), cos(attitude(1))*tan(attitude(2));
    0, cos(attitude(1)), -sin(attitude(1));
    0, sin(attitude(1))/cos(attitude(2)), cos(attitude(1))/cos(attitude(2))];

eulerRates = E*omega;
eulerRateError = angularVelocityRef - eulerRates;

angularVelocityerror = angularVelocityRef - eulerRates;
angularAccelerationCommand =  Kp_att.*attitudeerror + Kd_att.*angularVelocityerror + Ki_att.*integralError;

omega = angularVelocity;

%% 6. EULER ANGULAR ACCELERATION COMMAND

eulerAccelerationCommand = angularAccelerationRef ...
    + Kp_att.*attitudeerror ...
    + Kd_att.*eulerRateError ...
    + Ki_att.*integralError;


%% 7. EULER ACCELERATION TO BODY ANGULAR ACCELERATION

phiDot = eulerRates(1);
thetaDot = eulerRates(2);

dEdPhi = [0, cos(phi)*tan(theta), -sin(phi)*tan(theta);
    0, -sin(phi),           -cos(phi);
    0, cos(phi)/cos(theta), -sin(phi)/cos(theta)];

dEdTheta = [0, sin(phi)/cos(theta)^2, cos(phi)/cos(theta)^2;
    0, 0, 0;
    0, sin(phi)*tan(theta)/cos(theta), cos(phi)*tan(theta)/cos(theta)];

Edot = dEdPhi*phiDot + dEdTheta*thetaDot;

bodyAngularAccelerationCommand = E \ (eulerAccelerationCommand - Edot*omega);


torque = inertia.*angularAccelerationCommand ...
    + cross(omega, inertia.*omega);
maxTorque = [0.5; 0.5; 0.25];
torque = max(min(torque, maxTorque), -maxTorque);



% thrust calculation 
thrust= mass*(g+az)/(cos(phiRef)*cos(thetaRef));
minThrust=0;
maxThrust=30;

thrust= max(min(thrust,maxThrust),minThrust)



%% LIMITS


maxTorque = [0.5; 0.5; 0.25];

end
