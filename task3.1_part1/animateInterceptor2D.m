
function animateInterceptor2D( ...
    time,stateLog,targetLog,distanceLog,relativeVelocityLog)

%% FIGURE SETUP

figure('Name','2D Drone Interception', ...
    'Color','w', ...
    'Position',[100 100 1400 750]);

tiledlayout(2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

red = [0.85 0.15 0.15];
blue = [0.1 0.35 0.85];

lineWidth = 2.5;
markerSize = 10;

%% 1. XY TRAJECTORY

ax1 = nexttile([2 1]);

hold(ax1,'on');
grid(ax1,'on');
box(ax1,'on');
axis(ax1,'equal');

xlabel(ax1,'X (m)');
ylabel(ax1,'Y (m)');
title(ax1,'Top View - Drone Interception');

% Complete target path
plot(ax1,targetLog(1,:),targetLog(2,:), ...
    '-','Color',red,'LineWidth',lineWidth);

% Complete interceptor path
plot(ax1,stateLog(1,:),stateLog(2,:), ...
    '-','Color',blue,'LineWidth',lineWidth);

% Moving target marker
targetMarker = plot(ax1,targetLog(1,1),targetLog(2,1), ...
    'o','MarkerFaceColor',red, ...
    'MarkerEdgeColor',red,'MarkerSize',markerSize);

% Moving interceptor marker
droneMarker = plot(ax1,stateLog(1,1),stateLog(2,1), ...
    'o','MarkerFaceColor',blue, ...
    'MarkerEdgeColor',blue,'MarkerSize',markerSize);

legend(ax1,{'Target Path','Interceptor Path', ...
    'Target','Interceptor'},'Location','best');

%% 2. RELATIVE DISTANCE

ax2 = nexttile;

hold(ax2,'on');
grid(ax2,'on');
box(ax2,'on');

title(ax2,'Relative Distance');
xlabel(ax2,'Time (s)');
ylabel(ax2,'Distance (m)');

plot(ax2,time,distanceLog, ...
    '-','Color',blue,'LineWidth',2.2);

yline(ax2,0.2,'r--','Interception Limit');

distanceMarker = plot(ax2,time(1),distanceLog(1), ...
    'ko','MarkerFaceColor','k','MarkerSize',7);

%% 3. RELATIVE VELOCITY

ax3 = nexttile;

hold(ax3,'on');
grid(ax3,'on');
box(ax3,'on');

title(ax3,'Relative Velocity');
xlabel(ax3,'Time (s)');
ylabel(ax3,'Velocity (m/s)');

plot(ax3,time,relativeVelocityLog, ...
    '-','Color',red,'LineWidth',2.2);

yline(ax3,0.3,'b--','Interception Limit');

velocityMarker = plot(ax3,time(1), ...
    relativeVelocityLog(1), ...
    'ko','MarkerFaceColor','k','MarkerSize',7);

%% 4. ANIMATION LOOP

for k = 1:5:length(time)

    % Update target
    set(targetMarker, ...
        'XData',targetLog(1,k), ...
        'YData',targetLog(2,k));

    % Update interceptor
    set(droneMarker, ...
        'XData',stateLog(1,k), ...
        'YData',stateLog(2,k));

    % Update distance marker
    set(distanceMarker, ...
        'XData',time(k), ...
        'YData',distanceLog(k));

    % Update relative velocity marker
    set(velocityMarker, ...
        'XData',time(k), ...
        'YData',relativeVelocityLog(k));

    sgtitle(sprintf( ...
        '2D Drone Interception | Time: %.2f s',time(k)));

    drawnow;

end

end
