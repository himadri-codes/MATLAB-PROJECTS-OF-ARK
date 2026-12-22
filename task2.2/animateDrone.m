
function animateDrone(time, xLog, zLog, thetaLog, xRefLog, zRefLog)

    %% Figure setup
    figure('Name','Quadcopter Flight Animation','Color','w');

    hold on;
    grid on;
    axis equal;

    xlim([-2 5]);
    ylim([0 6]);

    xlabel('Horizontal Position (m)');
    ylabel('Altitude (m)');

    title('2D Quadcopter Diamond Flight');

    %% Ground
    plot([-2 5],[0 0],'k','LineWidth',2);

    %% Reference trajectory
    plot(xRefLog,zRefLog,'--r','LineWidth',1.5);

    %% Flight trail
    trail = plot(NaN,NaN,'b','LineWidth',1.5);

    %% Drone dimensions
    armLength = 0.65;
    bodyLength = 0.5;
    bodyHeight = 0.14;

    %% Drone body
    body = patch(NaN,NaN,[0.2 0.5 0.9], ...
                 'EdgeColor','k');

    %% Arms
    arm1 = plot(NaN,NaN,'k','LineWidth',3);
    arm2 = plot(NaN,NaN,'k','LineWidth',3);

    %% Propeller bars
    prop1 = plot(NaN,NaN,'k','LineWidth',4);
    prop2 = plot(NaN,NaN,'k','LineWidth',4);

    %% Landing legs
    leg1 = plot(NaN,NaN,'k','LineWidth',2);
    leg2 = plot(NaN,NaN,'k','LineWidth',2);

    %% Landing skid
    skid = plot(NaN,NaN,'k','LineWidth',2);

    %% Information
    info = text(-1.8,5.7,'','FontSize',10);

    %% Animation loop
    for k = 1:5:length(time)

        x = xLog(k);
        z = zLog(k);
        theta = thetaLog(k);

        % Rotation matrix
        R = [cos(theta) -sin(theta);
             sin(theta)  cos(theta)];

        % Body corners in local coordinates
        bodyPoints = [-bodyLength/2 -bodyHeight/2;
                       bodyLength/2 -bodyHeight/2;
                       bodyLength/2  bodyHeight/2;
                      -bodyLength/2  bodyHeight/2]';

        % Rotate and translate body
        bodyWorld = R*bodyPoints + [x;z];

        set(body,'XData',bodyWorld(1,:), ...
                 'YData',bodyWorld(2,:));

        % Arm endpoints
        armLocal = [-armLength armLength;
                     0         0];

        armWorld = R*armLocal + [x;z];

        set(arm1,'XData',armWorld(1,:), ...
                 'YData',armWorld(2,:));

        % Second arm, slightly offset
        armLocal2 = [-0.4 0.4;
                      0.08 0.08];

        armWorld2 = R*armLocal2 + [x;z];

        set(arm2,'XData',armWorld2(1,:), ...
                 'YData',armWorld2(2,:));

        % Propeller positions
        propLocal = [-armLength armLength;
                      0         0];

        propWorld = R*propLocal + [x;z];

        set(prop1,'XData',[propWorld(1,1)-0.15 ...
                           propWorld(1,1)+0.15], ...
                  'YData',[propWorld(2,1) ...
                           propWorld(2,1)]);

        set(prop2,'XData',[propWorld(1,2)-0.15 ...
                           propWorld(1,2)+0.15], ...
                  'YData',[propWorld(2,2) ...
                           propWorld(2,2)]);

        % Landing legs
        legsLocal = [-0.16 0.16;
                     -0.08 -0.28];

        legsWorld = R*legsLocal + [x;z];

        set(leg1,'XData',legsWorld(1,[1 1]), ...
                 'YData',legsWorld(2,[1 2]));

        set(leg2,'XData',legsWorld(1,[2 2]), ...
                 'YData',legsWorld(2,[1 2]));

        % Landing skid
        skidLocal = [-0.3 0.3;
                     -0.28 -0.28];

        skidWorld = R*skidLocal + [x;z];

        set(skid,'XData',skidWorld(1,:), ...
                 'YData',skidWorld(2,:));

        % Flight trail
        set(trail,'XData',xLog(1:k), ...
                  'YData',zLog(1:k));

        % Information display
        set(info,'String',sprintf( ...
            'Time: %.2f s\nAltitude: %.2f m\nPitch: %.1f deg', ...
            time(k),z,rad2deg(theta)));

        drawnow;
        pause(0.01);

    end

end
