
function animateDrone(time, altitude, targetAltitude)

    % Create simulation window
    figure('Name','Drone Altitude Simulation', ...
           'Color','w');

    hold on;
    grid on;
    axis equal;

    xlim([-2 2]);
    ylim([-0.5 targetAltitude + 2]);

    xlabel('Horizontal position (m)');
    ylabel('Altitude (m)');
    title('PID Controlled Quadcopter Takeoff');

    % Ground
    plot([-2 2], [0 0], 'k', 'LineWidth', 3);

    % Target altitude
    yline(targetAltitude, '--r', ...
          'Target altitude', 'LineWidth', 1.5);

    % Drone body
    body = plot([-0.3 0.3], [0 0], ...
                'k', 'LineWidth', 5);

    % Drone arms
    leftArm = plot([-0.3 -0.85], [0 0.2], ...
                   'b', 'LineWidth', 3);

    rightArm = plot([0.3 0.85], [0 0.2], ...
                    'b', 'LineWidth', 3);

    % Propellers
    leftRotor = rectangle('Position', ...
        [-1.05 0.15 0.4 0.12], ...
        'Curvature', [1 1], ...
        'EdgeColor', 'k', 'LineWidth', 2);

    rightRotor = rectangle('Position', ...
        [0.65 0.15 0.4 0.12], ...
        'Curvature', [1 1], ...
        'EdgeColor', 'k', 'LineWidth', 2);

    % Landing legs
    leftLeg = plot([-0.15 -0.3], [0 -0.3], ...
                   'k', 'LineWidth', 2);

    rightLeg = plot([0.15 0.3], [0 -0.3], ...
                    'k', 'LineWidth', 2);

    landingSkid = plot([-0.3 0.3], [-0.3 -0.3], ...
                       'k', 'LineWidth', 3);

    % Altitude trail
    trail = plot(1.5, 0, 'b-', 'LineWidth', 2);

    % Information display
    info = text(-1.8, targetAltitude + 1.3, '', ...
                'FontSize', 11, ...
                'FontWeight', 'bold');

    % Animate
    frameStep = 5;

    for i = 1:frameStep:length(time)

        z = altitude(i);

        % Update drone body
        set(body, 'YData', [z z]);

        set(leftArm, 'YData', [z z+0.2]);
        set(rightArm, 'YData', [z z+0.2]);

        % Update propellers
        set(leftRotor, 'Position', ...
            [-1.05 z+0.15 0.4 0.12]);

        set(rightRotor, 'Position', ...
            [0.65 z+0.15 0.4 0.12]);

        % Update landing gear
        set(leftLeg, 'YData', [z-0.05 z-0.3]);
        set(rightLeg, 'YData', [z-0.05 z-0.3]);

        set(landingSkid, 'YData', ...
            [z-0.3 z-0.3]);

        % Update altitude trail
        set(trail, 'XData', [0 0], 'YData', [0 z]);

        % Display altitude
        set(info, 'String', ...
            sprintf('Altitude: %.2f m / %.2f m', ...
            z, targetAltitude));

        drawnow;
        pause(0.02);

    end

end
