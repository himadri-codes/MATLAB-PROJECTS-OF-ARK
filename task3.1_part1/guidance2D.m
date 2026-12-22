function [positionRef,velocityRef, accelerationRef] = guidance2D( ...
    interceptorPosition,interceptorVelocity, ...
    targetPosition,targetVelocity,targetAcceleration);

% pure pursuit guidance
% 1.relative position vector
R = targetPosition - interceptorPosition;

% 2.calculate distance
distance = norm(R);

% 3.desired speed
desiredspeed=5;
% 4.unit vector
if distance< 0.0001
    r = [0; 0];
else
r = R / norm(R);
end
% 5. reference velocity
velocityRef = desiredspeed* r;
% 6.reference position 
 positionRef = targetPosition;
% 7.targetaccelerationfeedback
accelerationRef = targetAcceleration


end