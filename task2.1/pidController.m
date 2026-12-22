function [thrust, integralError] = pidController(error, previousError, integralError, dt, mass, g)

% PID gains
Kp = 10;
Ki = 0.5;
Kd = 5;


integralError = integralError + error*dt ;
derivativeError = (error-previousError)/dt;

% PID correction
correction = Kp*error+Ki*integralError+Kd*derivativeError;


thrust = mass*(g+correction);

% Thrust saturation
thrust = min(max(thrust,0),30);

end