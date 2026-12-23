clear all;

load exampleMaps

vMax = 1;
vMin = -0.3;

wMax = 1;
wMin = -1;

%% Map initialization

oldResolution = 4;
newResolution = 20;

scale = newResolution / oldResolution;

newMap = imresize(simpleMap, scale, 'nearest');

map = occupancyMap(newMap,newResolution);
mapPath = occupancyMap(newMap,newResolution);

inflate(mapPath,0.1);

%% Global path planning

ss = stateSpaceSE2;
sv = validatorOccupancyMap(ss);

sv.Map = mapPath;
sv.ValidationDistance = 0.01;

ss.StateBounds = [map.XWorldLimits;
                  map.YWorldLimits;
                  [-pi pi]];

planner = plannerRRTStar(ss,sv, ...
          ContinueAfterGoalReached=true, ...
          MaxIterations=2500, ...
          MaxConnectionDistance=0.3);

start = [1 1 0];
goal = [5 1 0];

rng(100,'twister') % repeatable result

[pthObj,solnInfo] = plan(planner,start,goal);

%% Path smoothing

originalPath = [pthObj.States(:,1:2); goal(1:2)];

options = optimizePathOptions;

options.ObstacleSafetyMargin = 0.15;
options.MinTurningRadius = 0.1;

options.MaxVelocity = vMax;
options.MaxAngularVelocity = wMax;

options.MaxAcceleration = 1;
options.MaxAngularAcceleration = 1;

options.ReferenceDeltaTime = 0.1;
options.MaxPathStates = 500;

smoothPath = optimizePath(originalPath,map,options);

path = smoothPath(:,1:2);

%% Signed distance map

occupied = occupancyMatrix(map) >= map.OccupiedThreshold;

sdm = signedDistanceMap(occupied,map.Resolution);

%% Simulation parameters

s0 = [start';zeros(2,1)];

dt = 0.1;

t = 0:dt:45;

t1 = 0;

s = s0;

N = 10;

states = zeros(size(s,1),numel(t));
Jhist = zeros(1,numel(t));

lb = repmat([-2;-1],N,1);
ub = repmat([1;1],N,1);

z0 = zeros(2*N,1);

% Robot radius
rr = 0.1;

% Lookahead distance
Ld = 0.5;

%% Visualization

show(map)

phi = linspace(0,2*pi,100);

L = 0.08; % displayed heading-arrow length

hold on

plot(originalPath(:,1),originalPath(:,2), ...
    'r--','LineWidth',1.5)

plot(path(:,1),path(:,2), ...
    'g-','LineWidth',2)

plot(goal(1),goal(2), ...
    'rx','MarkerSize',10,'LineWidth',2)

trail = animatedline('Color','b','LineWidth',1.5);

addpoints(trail,s(1),s(2))

robot = plot(s(1) + rr*cos(phi), ...
             s(2) + rr*sin(phi), ...
             'bo','MarkerFaceColor','b');

heading = quiver(s(1),s(2), ...
                 L*cos(s(3)),L*sin(s(3)),0,'b');

drawnow

%% Simulation loop

for k = 1:numel(t)

    if norm([s(1)-goal(1), s(2)-goal(2)]) <= 0.1

        break;

    end

    % Pure Pursuit-inspired lookahead reference

    pthGoal = lookaheadTarget(path,Ld,[s(1),s(2)]);

    % MPC objective

    cost = @(z) objective(z,s,pthGoal,dt);

    % MPC constraints

    constraints = @(z) trajectoryConstraints(...
        z,s,dt,vMin,vMax,wMin,wMax,rr,sdm);

    % Optimization

    [zobj,jobj,exitflag] = fmincon(...
        cost,z0,[],[],[],[],lb,ub,constraints);

    % Warm start

    z0 = [zobj(3:end);zobj(end-1:end)];

    U = reshape(zobj,2,[]);

    Xpred = predictTrajectories(s,U,dt);

    % Apply first control input

    s = Xpred(:,2);

    states(:,k) = s;
    Jhist(k) = jobj;

    tPred = t1 + (0:N)*dt;

    t1 = t1 + dt;

    % Update visualization

    addpoints(trail,s(1),s(2))

    set(robot, ...
        'XData',s(1) + rr*cos(phi), ...
        'YData',s(2) + rr*sin(phi))

    set(heading, ...
        'XData',s(1), ...
        'YData',s(2), ...
        'UData',L*cos(s(3)), ...
        'VData',L*sin(s(3)))

    drawnow

end

plot(s(1),s(2),'go','MarkerSize',10,'LineWidth',2)


%% ========================================================
%                    LOCAL FUNCTIONS
% =========================================================


%% Prediction model

function sNext = predictStep(s,u,dt)

    % u = [a, alpha]
    % s = [x, y, theta, v, w]

    vm = s(4) + 0.5*(u(1)*dt);

    wm = s(5) + 0.5*(u(2)*dt);

    theta_m = s(3) + 0.5*(s(5)*dt) ...
              + 0.125*(u(2)*dt^2);

    x = s(1) + vm*dt*cos(theta_m);

    y = s(2) + vm*dt*sin(theta_m);

    theta = s(3) + wm*dt;

    v = s(4) + u(1)*dt;

    w = s(5) + u(2)*dt;

    sNext = [x;y;theta;v;w];

end


%% Trajectory prediction

function X = predictTrajectories(s0,U,dt)

    X = [s0,zeros(size(s0,1),size(U,2))];

    for i = 2:size(X,2)

        X(:,i) = predictStep(...
            X(:,i-1),U(:,i-1),dt);

    end

end


%% SDF-based obstacle avoidance

function cObs = mapAvoidance(rr,X,sdm)

    positions = X(1:2,2:end).';

    d = distance(sdm,positions);

    delta = 0.05;

    cObs = rr + delta - d;

end


%% MPC constraints

function [c,ceq] = trajectoryConstraints(...
    z,s0,dt,vMin,vMax,wMin,wMax,rr,sdm)

    U = reshape(z,2,[]);

    X = predictTrajectories(s0,U,dt);

    c = speedConstraints(X,vMin,vMax,wMin,wMax);

    c = [c;mapAvoidance(rr,X,sdm)];

    ceq = [];

end


%% MPC objective

function J = objective(z,s0,goal,dt)

    U = reshape(z,2,[]);

    X = predictTrajectories(s0,U,dt);

    J = costFunction(X,goal,dt);

end


%% Velocity constraints

function c = speedConstraints(X,vMin,vMax,wMin,wMax)

    v = X(4,2:end).';

    w = X(5,2:end).';

    c = [v-vMax;
         vMin-v;
         w-wMax;
         wMin-w];

end


%% Cost function

function J = costFunction(X,goal,dt)

    J = 0;

    for i = 2:size(X,2)

        J = J + dt*((X(1,i)-goal(1))^2 ...
                  + (X(2,i)-goal(2))^2);

    end

end


%% Cumulative path length

function l = pathLength(path)

    l = [0;cumsum(vecnorm(diff(path,1,1),2,2))];

end


%% Continuous robot progress along the path

function lr = robotProgress(path,robotPos)

    l = pathLength(path);

    nSegments = size(path,1)-1;

    dists = zeros(nSegments,1);

    lambdas = zeros(nSegments,1);

    for i = 1:nSegments

        A = path(i,:);

        B = path(i+1,:);

        [Q,lambda] = projectSegment(A,B,robotPos);

        dists(i) = norm(Q-robotPos);

        lambdas(i) = lambda;

    end

    [~,idx] = min(dists);

    lr = l(idx) + lambdas(idx)*(l(idx+1)-l(idx));

end


%% Pure Pursuit-inspired lookahead target

function target = lookaheadTarget(path,Ld,robotPos)

    l = pathLength(path);

    lr = robotProgress(path,robotPos);

    lg = min(l(end,:),lr+Ld);

    target = interp1(l,path,lg);

end


%% Orthogonal projection onto a path segment

function [Q,lambda] = projectSegment(A,B,P)

    r = B-A;

    q = P-A;

    lambda = max(0,min(1,dot(q,r)/dot(r,r)));

    Q = A + lambda*r;

end