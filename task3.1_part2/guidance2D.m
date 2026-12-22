function [positionRef,velocityRef] = guidance2D( ...
    interceptorPosition,interceptorVelocity, ...
    targetPosition,targetVelocity,targetAcceleration)

%1.position reference
R= targetPosition-interceptorPosition;
desiredSpeed = 5;

% 2.interceptor time(T)
c4 = 0.25 * dot(targetAcceleration,targetAcceleration);

c3 = dot(targetVelocity,targetAcceleration);

c2 = dot(targetVelocity,targetVelocity) ...
    + dot(R,targetAcceleration) - desiredSpeed^2;

c1 = 2 * dot(R,targetVelocity);

c0 = dot(R,R);

% Polynomial coefficients
coefficients = [c4 c3 c2 c1 c0];

% Calculate roots
T_roots = roots(coefficients);

% Select positive real roots
validRoots = T_roots( ...
    abs(imag(T_roots)) < 1e-8 & real(T_roots) > 0);

if isempty(validRoots)
    T = NaN;
else
    T = min(real(validRoots));
end
% 3.distance
distance=norm(R+targetVelocity*T+0.5*targetAcceleration*T*T);

%4.position reference
positionRef= targetPosition+targetVelocity*T+0.5*targetAcceleration*T*T;
%5.unit direction
if distance<0.0001
    r=[0;0];
else
r=(R+targetVelocity*T+0.5*targetAcceleration*T*T)/norm(R+targetVelocity*T+0.5*targetAcceleration*T*T);
end
%6.velocity reference
velocityRef= desiredSpeed.*r;
end