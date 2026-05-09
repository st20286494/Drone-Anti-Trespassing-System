%% Artificial Potential Field Algorithm
%% Map Initialisation
scaleFactor = 100;
MAX_X = 20;
MAX_Y = 20;
MAP = 2*(ones(MAX_X, MAX_Y));

yTarget = MAX_X;
xTarget = MAX_Y;
MAP(xTarget, yTarget) = 0;

yStart = 1;
xStart = 1;
MAP(xStart, yStart) = 1;

% Graph Plotting
figure(1)
axis([0 MAX_X+1 0 MAX_Y+1])
grid on;
hold on;
plot(xTarget, yTarget,'gd');
plot(xStart, yStart,'bo');

% Obstacle Implementation - Generates Number of Random Obstacles
obstacleCount = 60;
rng(222,"twister")
randX = 0;
randY = 0;
marked = 0;
obstaclePositions = zeros(obstacleCount,2);

for i = 1:obstacleCount
    marked = 0;
    while marked == 0
        randX = randi([2 (MAX_X-1)],1,1);
        randY = randi([2 (MAX_Y-1)],1,1);
        if MAP(randX,randY) ~= -1
            MAP(randX,randY) = -1;
            obstaclePositions(i,1) = randX;
            obstaclePositions(i,2) = randY;
            marked = 1;
            plot(randX, randY,'ro');
        end
    end
end

% Map Scaling
obstaclePositions = obstaclePositions * scaleFactor;
xTarget = xTarget * scaleFactor;
yTarget = yTarget * scaleFactor;
xStart = xStart * scaleFactor;
yStart = yStart * scaleFactor;

% Define APF Obstacle Positions
apfObstacles = zeros(scaleFactor*4,2,obstacleCount);
for i = 1:obstacleCount
    x1 = obstaclePositions(i,1) - scaleFactor/2;
    x2 = obstaclePositions(i,1) + scaleFactor/2;   
    y1 = obstaclePositions(i,2) - scaleFactor/2; 
    y2 = obstaclePositions(i,2) + scaleFactor/2;
    
    x = [linspace(x1,x1,scaleFactor) linspace(x1,x2,scaleFactor) linspace(x2,x2,scaleFactor) linspace(x2,x1,scaleFactor)]';
    y = [linspace(y1,y2,scaleFactor) linspace(y2,y2,scaleFactor) linspace(y2,y1,scaleFactor) linspace(y1,y1,scaleFactor)]';

    apfObstacles(1:end,1,i) = x;
    apfObstacles(1:end,2,i) = y;
end

% Define APF Parameters
zeta = 0.1;
eta = 100;
dstar = 0.3;
Qstar = 300;


%{
%% APF Pathfinding Simulation - Original
% Determine Initial Heading, Drone Will Be Assumed to Be Facing The Target
initialHeading = atan((xTarget - xStart) / (yTarget - yStart));

% Run Simulation
apfPathfinder = sim('DroneAPF.slx');
Translation = apfPathfinder.Translation.Data;
North = Translation(:,1);
East = Translation(:,2);

% Plot
figure(2)
hold on
grid on
plot(North, East, '-r')
plot(xStart, yStart,'bo');
plot(xTarget, yTarget,'gd');

for i = 1:obstacleCount
    plot(apfObstacles(1:400,1,i), apfObstacles(1:400,2,i), 'g-')
end

title("APF Pathfinding");
xlabel('North Position (m)');
ylabel('East Position (m)')
legend('Flight Path','Start Position','Target Position','Obstacle Boundaries');


ylim ([0 2100]);
xlim ([0 2100]);
hold off
%}

%% APF Pathfinding Simulation - Local Window
% Determine Initial Heading, Drone Will Be Assumed to Be Facing The Target
initialHeading = atan((xTarget - xStart) / (yTarget - yStart));

% Run Simulation
tic;
apfPathfinder = sim('DroneAPFLocal.slx');
toc;
Translation = apfPathfinder.Translation.Data;
North = Translation(:,1);
East = Translation(:,2);

% Plot
figure(3)
hold on
grid on
plot(North, East, '-r')
plot(xStart, yStart,'bo');
plot(xTarget, yTarget,'gd');

for i = 1:obstacleCount
    plot(apfObstacles(1:400,1,i), apfObstacles(1:400,2,i), 'g-')
end

title("APF Pathfinding (Windowed dsearchn function)");
xlabel('North Position (m)');
ylabel('East Position (m)')
legend('Flight Path','Start Position','Target Position','Obstacle Boundaries');

ylim ([0 2100]);
xlim ([0 2100]);
hold off


%% APF Pathfinding Simulation - Local Window, Lookahead Function
% Determine Initial Heading, Drone Will Be Assumed to Be Facing The Target
initialHeading = atan((xTarget - xStart) / (yTarget - yStart));

% Assign Lookahead Distance
lookaheadDistance = 50;

% Run Simulation
tic;
apfPathfinder = sim('DroneAPFLocalWithLookAhead.slx');
toc;
Translation = apfPathfinder.Translation.Data;
North = Translation(:,1);
East = Translation(:,2);

% Plot
figure(4)
hold on
grid on
plot(North, East, '-r')
plot(xStart, yStart,'bo');
plot(xTarget, yTarget,'gd');

for i = 1:obstacleCount
    plot(apfObstacles(1:400,1,i), apfObstacles(1:400,2,i), 'g-')
end

title("APF Pathfinding (Added Lookahead)");
xlabel('North Position (m)');
ylabel('East Position (m)')
legend('Flight Path','Start Position','Target Position','Obstacle Boundaries');


ylim ([0 2100]);
xlim ([0 2100]);
hold off



%% APF Using Circular Obstacle Structure
% Define APF Obstacle Positions
apfObstacles = zeros(1000,2,obstacleCount);
p = linspace(0,2*pi,1000);
r = sqrt((scaleFactor/2)^2+(scaleFactor/2)^2);
for i = 1:obstacleCount   
    x = obstaclePositions(i,1) + r*cos(p);
    y = obstaclePositions(i,2) + r*sin(p);

    apfObstacles(1:end,1,i) = x;
    apfObstacles(1:end,2,i) = y;
end

% Define Original Trespass Regions
trespassRegion = zeros(400,2,obstacleCount);
for i = 1:obstacleCount
    x1 = obstaclePositions(i,1) - scaleFactor/2;
    x2 = obstaclePositions(i,1) + scaleFactor/2;   
    y1 = obstaclePositions(i,2) - scaleFactor/2; 
    y2 = obstaclePositions(i,2) + scaleFactor/2;
    
    x = [linspace(x1,x1,scaleFactor) linspace(x1,x2,scaleFactor) linspace(x2,x2,scaleFactor) linspace(x2,x1,scaleFactor)]';
    y = [linspace(y1,y2,scaleFactor) linspace(y2,y2,scaleFactor) linspace(y2,y1,scaleFactor) linspace(y1,y1,scaleFactor)]';

    trespassRegion(1:end,1,i) = x;
    trespassRegion(1:end,2,i) = y;
end

% Determine Initial Heading, Drone Will Be Assumed to Be Facing The Target
initialHeading = atan((xTarget - xStart) / (yTarget - yStart));

% Assign Lookahead Distance
lookaheadDistance = 50;

% Run Simulation
tic;
apfPathfinder = sim('DroneAPFLocalWithLookAhead.slx');
toc;
Translation = apfPathfinder.Translation.Data;
North = Translation(:,1);
East = Translation(:,2);

% Plot
figure(5)
hold on
grid on
plot(North, East, '-b')
plot(xStart, yStart,'bo');
plot(xTarget, yTarget,'gd');

for i = 1:obstacleCount
    plot(apfObstacles(1:end,1,i), apfObstacles(1:end,2,i), 'k-')
end

for i = 1:obstacleCount
    plot(trespassRegion(1:end,1,i), trespassRegion(1:end,2,i), 'g--')
end

title("APF Pathfinding");
xlabel('North Position (m)');
ylabel('East Position (m)')
legend('Flight Path','Start Position','Target Position','APF Particles');

ylim ([0 2100]);
xlim ([0 2100]);
hold off
