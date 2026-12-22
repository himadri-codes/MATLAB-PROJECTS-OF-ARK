function accelerationCommand = controller2D( ...
    position,velocity,positionRef,velocityRef)
maxAcceleration = 4;
% positionerror
positionError = positionRef - position;

% velocityerror
velocityError = velocityRef - velocity;

% controller gains
Kp = 0.05;
Kd = 0.4472;
% acceleration command
accelerationCommand = Kp * positionError + Kd * velocityError;
accelerationmagnitude=norm(accelerationCommand);
if accelerationmagnitude>maxAcceleration
    accelerationCommand= accelerationCommand*maxAcceleration/accelerationmagnitude;

end

end

