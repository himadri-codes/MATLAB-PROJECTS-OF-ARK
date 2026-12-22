
%%TUNING 
Q =  diag([2 3 0 3])               % [x y vx vy] tracking-error weights
R =   eye(2)               % [ax ay] control-effort weights

showFigures = ~strcmp(getenv('LQR_HEADLESS'),'1');
playInRealTime = true;

%% Mission requirements and fixed scoring rule 
c.dt = 0.04;                         
c.start = [2;11]; c.goal = [29;11]; c.area = [30;21];
c.radius = 0.15; c.minClear = 0.30;  
c.maxSpeed = 1.20; c.maxAcc = 2.0; c.maxJerk = 3.0;
c.posTol = 0.35; c.velScale = 0.45; c.goalTol = 0.20; c.stopSpeed = 0.15;
c.deadline = 65; c.cruise = 0.90; c.ramp = 2.4; c.hold = 1.60;
% Fixed spatial crosswind near an exposed opening (units/s^2);

c.gustCenter = [14.45;15.05]; c.gustWidth = [3.6;1.15]; c.gustPeak = [0;-0.95];
[c.rect,c.names,c.tasks] = makeMaze();
c.low = c.rect(:,1:2)'; c.high = c.low + c.rect(:,3:4)';
I = eye(2); A = [I c.dt*I; zeros(2) I]; B = [c.dt^2/2*I; c.dt*I];

%% Rank the five routes 
paths = cell(5,1);
for r = 1:numel(paths)
    paths{r} = makeReference(r,c);
end

evaluatePair = @(q,r) evaluateRoutes(q,r,A,B,c,paths);
[winner,routeTable,flights,score] = evaluatePair(Q,R);
disp(routeTable);
if winner>0
    flight = flights{winner};
    fprintf('Same controller on all five routes. Winner: Route %d (%s), cost %.3f.\n', ...
        winner,c.names{winner},score(winner));
    fprintf('Final position (%.3f, %.3f); final speed %.3f units/s.\n', ...
        flight.X(1,end),flight.X(2,end),norm(flight.X(3:4,end)));
else
    fprintf('No feasible flight with this controller. Inspect Status and retune.\n');
end
% Named tables in the workspace: 
% Stating samples include the final time; held accelerations have one row per interval.
stateData = table();
intervalData = table();
diagnosticsFigure = [];
inspectFlight = @(route,records) plotFlightDiagnostics(c,route,records{route});
if winner>0
    stateData = flights{winner}.stateData;
    intervalData = flights{winner}.intervalData;
    if showFigures
        diagnosticsFigure = inspectFlight(winner,flights);
    end
end
if showFigures
    displayMission(c,paths,flights,score,winner,playInRealTime);
end

%% Maze generation
function [rect,names,tasks] = makeMaze()
    
    rect = [6.4 16.05 18.2 .36; 6.4 12.64 18.2 .36;
            6.4  9.05 18.2 .36; 6.4  5.19 18.2 .36;
            11.6 16.41 2.4 1.85;                         % R1: climb around tall block
            13.1 13.00 2.7 1.25;                         % R2: one broad bypass
            10.3 5.55 1.6 1.95; 15.0 7.48 1.6 1.57;      % R3: staggered blocks
            20.0 2.85 1.7 2.34;                          % R4: drop under hanging baffle
            13.0 9.41 4.0 1.19; 13.0 11.40 4.0 1.24];    % R5: narrow central throat
    names = {'Upper climb';'Broad bypass';'Slalom';'Low detour';'Narrow throat'};
    tasks = {'Long upper excursion around a tall block';'Exposed gradual bend around a shelf'; ...
        'Two opposite bends between staggered blocks';'Long descent below a hanging baffle'; ...
        'Shortest path, but only 0.80 units wide at the throat'};
end

function y = shape(x,r)
    levels = [18.45 14.40 7.50 3.45 11.00];
    enter = ease((x-2)/4.15); leave = ease((29-x)/4.15);
    switch r
        case 1
            bend = 1.00*exp(-((x-12.8)/2.45).^2);
        case 2
            bend = 0.82*exp(-((x-14.45)/3.15).^2);
        case 3
            bend = 1.04*exp(-((x-11.1)/1.95).^2)-1.04*exp(-((x-15.8)/1.95).^2);
        case 4
            bend = -1.38*exp(-((x-20.85)/2.50).^2);
        case 5
            bend = zeros(size(x));
    end
    y = 11 + enter.*leave.*(levels(r)-11+bend);
end

function z = ease(z)
    z = max(0,min(1,z)); z = z.^3.*(10-15*z+6*z.^2);
end

function ref = makeReference(r,c)
    x = linspace(c.start(1),c.goal(1),5001); y = shape(x,r);
    P = [x;y]; s = [0 cumsum(vecnorm(diff(P,1,2),2,1))]; L = s(end);
    % Sinusoidal speed ramps, constant cruise, and a terminal hold.
    T = ceil((L/c.cruise+c.ramp)/c.dt)*c.dt; V = L/(T-c.ramp);
    t = (0:round((T+c.hold)/c.dt))*c.dt; tr = c.ramp;
    arc = V*(t-tr/2);
    up = t<tr;
    arc(up) = V*(t(up)/2-tr/(2*pi)*sin(pi*t(up)/tr));
    down = t>T-tr & t<T; left = T-t(down);
    arc(down) = L - V*(left/2-tr/(2*pi)*sin(pi*left/tr));
    arc(t>=T) = L; arc = max(0,min(L,arc));
    p = interp1(s,P',arc,'pchip')';
    v = [zeros(2,1), (p(:,3:end)-p(:,1:end-2))/(2*c.dt), zeros(2,1)];
    % Feedforward acceleration is the desired interval change in velocity.
    ref = struct('p',p,'v',v,'a',diff(v,1,2)/c.dt,'t',t,'line',P,'length',L);
end

%% Tuning, plant, hard constraints and common loss
function [winner,report,flights,score] = evaluateRoutes(Q,R,A,B,c,paths)
    assert(isequal(size(Q),[4 4]) && isequal(size(R),[2 2]),'Q must be 4x4; R must be 2x2.');
    assert(isreal(Q) && isreal(R) && all(isfinite([Q(:);R(:)])) && ...
        issymmetric(Q) && issymmetric(R),'Use real, finite, symmetric weights.');
    assert(min(eig(Q))>=0 && min(eig(R))>0,'Q must be positive semidefinite; R positive definite.');
    [K,~,poles] = dlqr(A,B,Q,R);
    assert(max(abs(poles))<1,'The nominal regulator is not stable with these weights.');
    g = struct('Q',Q,'R',R,'K',K);
    flights = cell(size(paths));
    for r = 1:numel(paths)
        flights{r} = fly(paths{r},g,A,B,c);
    end
    score = cellfun(@(f) f.score,flights);
    [winningCost,winner] = min(score);
    if ~isfinite(winningCost), winner = 0; end
    report = table((1:numel(paths))',c.names,score, ...
        cellfun(@(f) f.duration,flights),cellfun(@(f) f.clearLB,flights), ...
        cellfun(@(f) f.maxErr,flights),cellfun(@(f) f.effort,flights), ...
        cellfun(@(f) f.updates,flights),cellfun(@(f) f.note,flights,'UniformOutput',false), ...
        'VariableNames',{'Route','Challenge','CommonCost','Time_s','DiskClearanceLB', ...
        'PeakPositionError','Effort','FeedbackUpdates','Status'});
end

function f = fly(ref,g,A,B,c)
    n = numel(ref.t)-1; X = zeros(4,n+1); X(:,1) = [c.start;0;0];
    U = zeros(2,n); acc = zeros(2,n); prev = [0;0];
    % Same deterministic, unmeasured acceleration disturbance for every trial.
    t = ref.t(1:n);
    wind = [0.12*sin(0.47*t)+0.06*cos(0.21*t); 0.19*sin(0.59*t)+0.08*cos(0.28*t)];
    for k = 1:n
        e = X(:,k)-[ref.p(:,k);ref.v(:,k)];
        request = cap(ref.a(:,k)-g.K*e,c.maxAcc);
        u = prev+cap(request-prev,c.maxJerk*c.dt);
        % Position-dependent gust; evaluate once per zero-order-hold plant step.
        offset = (X(1:2,k)-c.gustCenter)./c.gustWidth;
        localWind = c.gustPeak*exp(-sum(offset.^2));
        U(:,k) = u;
        acc(:,k) = u+wind(:,k)+localWind;
        X(:,k+1) = A*X(:,k)+B*acc(:,k);
        prev = u;
    end
    p = X(1:2,:); v = X(3:4,:); dp = p-ref.p; dv = v-ref.v;
    speed = vecnorm(v,2,1); err = vecnorm(dp,2,1);
    jerk = diff([zeros(2,1) U],1,2)/c.dt;
    assert(max(vecnorm(U,2,1))<=c.maxAcc+1e-9 && max(vecnorm(jerk,2,1))<=c.maxJerk+1e-9);
    % Check disk clearance on the actual constant total acceleration arcs.
    % Clearance is 1-Lipschitz. Any point is no more than h/4 away from one of the
    % three sampling points; speed on a step is bounded by its end maximum.
    pm = p(:,1:n)+v(:,1:n)*c.dt/2+acc*c.dt^2/8;
    cp = diskGap(p,c); cm = diskGap(pm,c);
    lower = min([cp(1:n);cm;cp(2:end)],[],1)-max(speed(1:n),speed(2:end))*c.dt/4;
    clearLB = min(lower); maxErr = max(err); time = ref.t(end);
    goalErr = norm(p(:,end)-c.goal); endSpeed = speed(end);
    ratios = [(c.minClear-clearLB)/c.minClear, maxErr/c.posTol-1, ...
        max(speed)/c.maxSpeed-1, goalErr/c.goalTol-1, endSpeed/c.stopSpeed-1, time/c.deadline-1];
    failed = ratios>1e-9;
    reasons = {'clearance','tracking','speed','goal position','terminal speed','deadline'};
    effort = c.dt*sum(U(:).^2);
    % Same physical score for every route and every participant 
    % Unit running time penalizes long routes; error integrals use trapezoids.
    cost = time + trapz(ref.t,sum(dp.^2,1)/c.posTol^2+sum(dv.^2,1)/c.velScale^2) ...
           + effort/c.maxAcc^2;
    feasible = ~any(failed); score = cost; note = 'Feasible';
    if ~feasible, score = inf; note = strjoin(reasons(failed),', '); end
    f = struct('X',X,'U',U,'Q',g.Q,'R',g.R,'K',g.K,'feasible',feasible, ...
        'score',score,'rawCost',cost,'violation',sum(max(ratios,0)), ...
        'clearLB',clearLB,'maxErr',maxErr,'effort',effort,'duration',time,'updates',n,'note',note);
    % Log the simulated quantities
    f.stateData = table(ref.t',dp(1,:)',dp(2,:)',err',v(1,:)',v(2,:)', ...
        ref.v(1,:)',ref.v(2,:)',speed',vecnorm(ref.v,2,1)', ...
        'VariableNames',{'Time_s','ErrX','ErrY','ErrNorm','Vx','Vy', ...
        'RefVx','RefVy','Speed','RefSpeed'});
    f.intervalData = table(ref.t(1:n)',ref.t(2:end)',U(1,:)',U(2,:)', ...
        acc(1,:)',acc(2,:)',vecnorm(U,2,1)',vecnorm(acc,2,1)',lower', ...
        'VariableNames',{'Start_s','End_s','CommandAx','CommandAy', ...
        'NetAx','NetAy','CommandNorm','NetNorm','ClearanceLB'});
end

function z = cap(z,lim)
    m = norm(z);
    if m>lim, z = z*(lim/m); end
end

function d = diskGap(p,c)
    d = min([p(1,:);p(2,:);c.area(1)-p(1,:);c.area(2)-p(2,:)],[],1);
    for j = 1:size(c.low,2)
        away = p-max(c.low(:,j),min(p,c.high(:,j)));
        d = min(d,vecnorm(away,2,1));
    end
    d = d-c.radius;
end

%% Result display
function displayMission(c,paths,best,score,winner,pace)
    fig = figure('Name','Five-path LQR challenge','Color','w');
    if isprop(fig,'Theme'), fig.Theme = 'light'; end
    ax = axes('Parent',fig); hold(ax,'on'); axis(ax,'equal'); grid(ax,'on');
    xlim(ax,[0 c.area(1)]); ylim(ax,[0 c.area(2)]);
    xlabel(ax,'x [units]'); ylabel(ax,'y [units]');
    for j = 1:size(c.rect,1)
        rectangle(ax,'Position',c.rect(j,:),'FaceColor',[.34 .37 .41],'EdgeColor','none');
    end
    % Dotted ellipse: contour at 1/e of the peak spatial wind
    angle = linspace(0,2*pi,120);
    windEdge = c.gustCenter+c.gustWidth.*[cos(angle);sin(angle)];
    plot(ax,windEdge(1,:),windEdge(2,:),':','Color',[0.15 0.48 0.63],'LineWidth',1.1);
    quiver(ax,c.gustCenter(1),c.gustCenter(2),0,-0.7,0,'Color',[0.15 0.48 0.63]);
    text(ax,c.gustCenter(1)+0.3,c.gustCenter(2)+0.45,'crosswind','Color',[0.15 0.48 0.63]);
    col = lines(5); handles = gobjects(5,1); labels = cell(5,1);
    for r = 1:5
        P = paths{r}.line;
        handles(r) = plot(ax,P(1,:),P(2,:),'--','Color',col(r,:),'LineWidth',1.3);
        labels{r} = sprintf('%d: %s',r,c.names{r});
    end
    plot(ax,c.start(1),c.start(2),'go','MarkerFaceColor','g');
    plot(ax,c.goal(1),c.goal(2),'rp','MarkerFaceColor','r','MarkerSize',12);
    if winner==0
        legend(ax,handles,labels,'Location','eastoutside'); title(ax,'No feasible route'); return;
    end
    f = best{winner}; X = f.X; t = paths{winner}.t;
    trace = plot(ax,nan,nan,'k-','LineWidth',1.9);
    theta = linspace(0,2*pi,33); circle = c.radius*[cos(theta);sin(theta)];
    drone = patch(ax,nan(1,33),nan(1,33),[.97 .48 .08],'EdgeColor','k');
    legend(ax,[handles;trace],[labels;{'Actual flight'}],'Location','eastoutside');
    title(ax,sprintf('Winner: Route %d, %s | cost %.2f',winner,c.names{winner},score(winner)));
    clock = tic;
    for k = unique([1:3:numel(t) numel(t)])
        if ~isgraphics(fig), return; end
        if pace, pause(max(0,t(k)-toc(clock))); end
        disk = X(1:2,k)+circle;
        set(trace,'XData',X(1,1:k),'YData',X(2,1:k));
        set(drone,'XData',disk(1,:),'YData',disk(2,:)); drawnow limitrate;
    end
    drawnow;
end

%% Time histories
function fig = plotFlightDiagnostics(c,route,f)
    S = f.stateData;
    I = f.intervalData;
    t = S.Time_s;
    % Repeat the LAST held value only for stair rendering to the true end time.
    % This table only retain n intervals and n+1 state samples.
    heldTime = [I.Start_s; I.End_s(end)];
    held = @(values) [values;values(end)];
    xColor = [0.00 0.36 0.65];
    yColor = [0.75 0.31 0.03];
    normColor = [0.12 0.15 0.20];
    limitColor = [0.60 0.12 0.23];

    fig = figure('Name',sprintf('Flight diagnostics | Route %d',route), ...
        'NumberTitle','off','Color','w','Position',[90 70 1170 780]);
    if isprop(fig,'Theme'), fig.Theme = 'light'; end
    ax = gobjects(1,6);
    for i = 1:6
        ax(i) = subplot(3,2,i,'Parent',fig);
        hold(ax(i),'on'); grid(ax(i),'on'); box(ax(i),'off');
    end

    plot(ax(1),t,S.ErrX,'Color',xColor);
    plot(ax(1),t,S.ErrY,'Color',yColor);
    plot(ax(1),t,S.ErrNorm,'Color',normColor,'LineWidth',1.5);
    yline(ax(1),c.posTol,':','Color',limitColor,'LineWidth',1.5);
    title(ax(1),sprintf('Position error | peak %.3f',max(S.ErrNorm)));
    ylabel(ax(1),'Error [units]');
    legend(ax(1),{'x error','y error','Magnitude','Max magnitude'},'Location','best');

    plot(ax(2),t,S.Vx,'Color',xColor,'LineWidth',1.5);
    plot(ax(2),t,S.Vy,'Color',yColor,'LineWidth',1.5);
    plot(ax(2),t,S.RefVx,'--','Color',xColor);
    plot(ax(2),t,S.RefVy,'--','Color',yColor);
    title(ax(2),'Velocity tracking'); ylabel(ax(2),'Velocity [units/s]');
    legend(ax(2),{'Actual x','Actual y','Reference x','Reference y'},'Location','best');

    stairs(ax(3),heldTime,held(I.CommandAx),'Color',xColor,'LineWidth',1.2);
    stairs(ax(3),heldTime,held(I.CommandAy),'Color',yColor,'LineWidth',1.2);
    stairs(ax(3),heldTime,held(I.NetAx),'--','Color',xColor);
    stairs(ax(3),heldTime,held(I.NetAy),'--','Color',yColor);
    title(ax(3),'Acceleration | command vs. motion');
    ylabel(ax(3),'Acceleration [units/s^2]');
    legend(ax(3),{'Command x','Command y','Net x','Net y'},'Location','best');

    plot(ax(4),t,S.Speed,'Color',xColor,'LineWidth',1.5);
    plot(ax(4),t,S.RefSpeed,'--','Color',normColor);
    yline(ax(4),c.maxSpeed,':','Color',limitColor,'LineWidth',1.5);
    title(ax(4),sprintf('Speed | peak %.3f',max(S.Speed)));
    ylabel(ax(4),'Speed [units/s]');
    legend(ax(4),{'Actual','Reference','Speed limit'},'Location','best');

    stairs(ax(5),heldTime,held(I.CommandNorm),'Color',xColor,'LineWidth',1.5);
    stairs(ax(5),heldTime,held(I.NetNorm),'--','Color',normColor);
    yline(ax(5),c.maxAcc,':','Color',limitColor,'LineWidth',1.5);
    title(ax(5),'Acceleration magnitude | limit applies to command');
    ylabel(ax(5),'Acceleration [units/s^2]'); xlabel(ax(5),'Time [s]');
    legend(ax(5),{'Actuator command','Net (with wind)','Command limit'},'Location','best');

    stairs(ax(6),heldTime,held(I.ClearanceLB),'Color',xColor,'LineWidth',1.5);
    yline(ax(6),c.minClear,':','Color',limitColor,'LineWidth',1.5);
    title(ax(6),sprintf('Disk clearance | lower bound %.3f',min(I.ClearanceLB)));
    ylabel(ax(6),'Clearance [units]'); xlabel(ax(6),'Time [s]');
    legend(ax(6),{'Lower bound per interval','Minimum required'},'Location','best');

    linkaxes(ax,'x'); xlim(ax(1),[t(1) t(end)]);
    sgtitle(fig,sprintf('Route %d: %s | %s | flight time %.2f s', ...
        route,c.names{route},f.note,t(end)),'FontWeight','bold');
    drawnow;
end
