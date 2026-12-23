clc;
% close all;

% Extract logged data
P = out.pointsOdom.Data;
V = out.lidarValid.Data;
S = out.states.Data;
t = out.pointsOdom.Time;

N = length(t);

% Ensure state dimensions are 5 x N
if size(S,1) == N && size(S,2) == 5
    S = S.';
else
    S = reshape(S,5,[]);
end

% Verify synchronization of logged signals
assert(isequal(t,out.lidarValid.Time));
assert(isequal(t,out.states.Time));

% Animation settings
playbackSpeed = 1;
frameStep = 1;
headingLength = 0.2;

% Initialize figure
figure;
hold on;
grid on;
axis equal;

xlabel('X [m]');
ylabel('Y [m]');

% Graphics objects
trajectory = animatedline('Color','b','LineWidth',1.5);

cloud = scatter(nan,nan,8,'k','filled');

robot = plot(nan,nan,'ro','MarkerSize',8);

heading = quiver(0,0,0,0,0,...
    'Color','r','LineWidth',2);

legend('Trajectory','Obstacles','Robot','Heading');

% Animation loop
timer = tic;

for k = 1:frameStep:N

    % Robot state
    x = S(1,k);
    y = S(2,k);
    theta = S(3,k);

    % Current LiDAR measurements
    points = P(:,:,k);
    valid = logical(V(:,1,k));

    % Update trajectory
    addpoints(trajectory,x,y);

    % Update point cloud
    set(cloud,...
        'XData',points(valid,1),...
        'YData',points(valid,2));

    % Update robot position
    set(robot,'XData',x,'YData',y);

    % Update robot heading
    set(heading,...
        'XData',x,...
        'YData',y,...
        'UData',headingLength*cos(theta),...
        'VData',headingLength*sin(theta));

    title(sprintf('Time: %.2f s',t(k)));

    % Maintain playback timing
    targetTime = (t(k)-t(1))/playbackSpeed;
    pause(max(0,targetTime-toc(timer)));

    drawnow;

    if ~isgraphics(robot)
        break;
    end

end