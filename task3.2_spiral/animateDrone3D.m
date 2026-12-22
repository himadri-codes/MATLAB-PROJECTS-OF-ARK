
function animateDrone3D(time,stateLog)

figure('Name','3D Drone Animation','Color','w');

hold on;
grid on;
axis equal;
view(3);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('3D Quadcopter Movement');

% Ground plane
plot3([-10 10 10 -10 -10], ...
      [-10 -10 10 10 -10], ...
      [0 0 0 0 0],'k--');

% Set viewing limits
xlim([-3 10]);
ylim([-3 10]);

zMin = min(stateLog(3,:))-1;
zMax = max(stateLog(3,:))+1;
zlim([-3 10]);

% Drone geometry in body coordinates
armLength = 0.3;
propRadius = 0.09;

% Four motor locations
motorPositions = [ ...
     armLength,  armLength, -armLength, -armLength;
     armLength, -armLength,  armLength, -armLength;
     0,          0,          0,          0];

% Arms
arm1 = plot3(zeros(1,2),zeros(1,2),zeros(1,2), ...
    'k','LineWidth',4);

arm2 = plot3(zeros(1,2),zeros(1,2),zeros(1,2), ...
    'k','LineWidth',4);

% Propeller markers
motors = plot3(zeros(1,4),zeros(1,4),zeros(1,4), ...
    'ro','MarkerFaceColor','r','MarkerSize',9);

% Drone centre
body = plot3(0,0,0,'bo', ...
    'MarkerFaceColor','b','MarkerSize',10);

% Flight trail
trail = animatedline('Color','b','LineWidth',1.5);

% Propeller circles
angle = linspace(0,2*pi,30);

circle = [propRadius*cos(angle);
          propRadius*sin(angle);
          zeros(size(angle))];

propellers = gobjects(1,4);

for j = 1:4
    propellers(j) = plot3(zeros(1,30), ...
                          zeros(1,30), ...
                          zeros(1,30),'r');
end

% Animation loop
for k = 1:3:length(time)

    % Drone position
    position = stateLog(1:3,k);

    % Drone attitude
    phi = stateLog(7,k);
    theta = stateLog(8,k);
    psi = stateLog(9,k);

    % Rotation matrix
    R = [cos(psi)*cos(theta), ...
         cos(psi)*sin(theta)*sin(phi)-sin(psi)*cos(phi), ...
         cos(psi)*sin(theta)*cos(phi)+sin(psi)*sin(phi);

         sin(psi)*cos(theta), ...
         sin(psi)*sin(theta)*sin(phi)+cos(psi)*cos(phi), ...
         sin(psi)*sin(theta)*cos(phi)-cos(psi)*sin(phi);

         -sin(theta), ...
         cos(theta)*sin(phi), ...
         cos(theta)*cos(phi)];

    % Transform motor positions
    worldMotors = R*motorPositions + position;

    % Update arms
    set(arm1,'XData',worldMotors(1,[1 4]), ...
             'YData',worldMotors(2,[1 4]), ...
             'ZData',worldMotors(3,[1 4]));

    set(arm2,'XData',worldMotors(1,[2 3]), ...
             'YData',worldMotors(2,[2 3]), ...
             'ZData',worldMotors(3,[2 3]));

    % Update motor markers
    set(motors,'XData',worldMotors(1,:), ...
               'YData',worldMotors(2,:), ...
               'ZData',worldMotors(3,:));

    % Update propeller circles
    for j = 1:4

        propWorld = R*circle + worldMotors(:,j);

        set(propellers(j), ...
            'XData',propWorld(1,:), ...
            'YData',propWorld(2,:), ...
            'ZData',propWorld(3,:));

    end

    % Update body centre
    set(body,'XData',position(1), ...
             'YData',position(2), ...
             'ZData',position(3));

    % Update trail
    addpoints(trail,position(1),position(2),position(3));

    title(sprintf('3D Quadcopter Movement | Time: %.2f s',time(k)));

    drawnow;

end

end
