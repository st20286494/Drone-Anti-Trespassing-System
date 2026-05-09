%% A* + APF Pathfinding Algorithm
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





% Obstacle Implementation - Generates Number of Random Obstacles
% Also adds obstacles to the closed list
obstacleCount = 60;
rng(222,"twister")
randX = 0;
randY = 0;
marked = 0;
CLOSED = [];

for i = 1:obstacleCount
    marked = 0;
    while marked == 0
        randX = randi([2 (MAX_X-1)],1,1);
        randY = randi([2 (MAX_Y-1)],1,1);
        if MAP(randX,randY) ~= -1
            MAP(randX,randY) = -1;
            CLOSED(i,1)= randX;
            CLOSED(i,2)= randY;
            marked = 1;
            
        end
    end
end

%% Altered Node Map, Obstacles Now 3*3 node instead of single 
obstaclePositions = [CLOSED(1:obstacleCount,1) CLOSED(1:obstacleCount,2)];
yStart = 1;
xStart = 1;

MAX_X = MAX_X*2+1;
MAX_Y = MAX_Y*2+1;
MAP = 2*(ones(MAX_X, MAX_Y));
xTarget = xTarget*2;
yTarget = yTarget*2;
xStart = xStart*2;
yStart = yStart*2;

MAP(xTarget, yTarget) = 0;


MAP(xStart, yStart) = 1;

% Graph Plotting and CLOSED List
figure(3)
axis([0 MAX_X+1 0 MAX_Y+1])
grid on;
hold on;
plot(xTarget, yTarget,'gd');
plot(xStart, yStart,'bo');
CLOSED = [];

newObstacle = [0 0];
for i = 1:obstacleCount
    for u = -1:1
        for p = -1:1
            newObstacle = [obstaclePositions(i,1)*2+u, obstaclePositions(i,2)*2+p];
            MAP(newObstacle(1),newObstacle(2)) = -1;
            
            marked = 1;
            plot(newObstacle(1), newObstacle(2),'ro');
            CLOSED(end+1, 1:2) = [newObstacle(1) newObstacle(2)];
        end
    end
end
%% A* Algorithm - Adapted from 'A* (A Star) search for path planning tutorial'
% Copyright (c) 2016, The MathWorks, Inc. All rights reserved.

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%LISTS USED FOR ALGORITHM
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%OPEN LIST STRUCTURE
%--------------------------------------------------------------------------
%IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
%--------------------------------------------------------------------------
OPEN=[];
%CLOSED LIST STRUCTURE
%--------------
%X val | Y val |
%--------------

CLOSED_COUNT=size(CLOSED,1);
%set the starting node as the first node
xNode = xStart;
yNode = yStart;
OPEN_COUNT=1;
path_cost=0;
goal_distance=distance(xNode,yNode,xTarget,yTarget);
OPEN(OPEN_COUNT,:)=insert_open(xNode,yNode,xNode,yNode,path_cost,goal_distance,goal_distance);
OPEN(OPEN_COUNT,1)=0;
CLOSED_COUNT=CLOSED_COUNT+1;
CLOSED(CLOSED_COUNT,1)=xNode;
CLOSED(CLOSED_COUNT,2)=yNode;
NoPath=1;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% START ALGORITHM
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
while((xNode ~= xTarget || yNode ~= yTarget) && NoPath == 1)
%  plot(xNode+.5,yNode+.5,'go');
 exp_array=expand_array(xNode,yNode,path_cost,xTarget,yTarget,CLOSED,MAX_X,MAX_Y);
 exp_count=size(exp_array,1);
 %UPDATE LIST OPEN WITH THE SUCCESSOR NODES
 %OPEN LIST FORMAT
 %--------------------------------------------------------------------------
 %IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
 %--------------------------------------------------------------------------
 %EXPANDED ARRAY FORMAT
 %--------------------------------
 %|X val |Y val ||h(n) |g(n)|f(n)|
 %--------------------------------
 for i=1:exp_count
    flag=0;
    for j=1:OPEN_COUNT
        if(exp_array(i,1) == OPEN(j,2) && exp_array(i,2) == OPEN(j,3) )
            OPEN(j,8)=min(OPEN(j,8),exp_array(i,5)); %#ok<*SAGROW>
            if OPEN(j,8)== exp_array(i,5)
                %UPDATE PARENTS,gn,hn
                OPEN(j,4)=xNode;
                OPEN(j,5)=yNode;
                OPEN(j,6)=exp_array(i,3);
                OPEN(j,7)=exp_array(i,4);
            end %End of minimum fn check
            flag=1;
        end %End of node check
%         if flag == 1
%             break;
    end %End of j for
    if flag == 0
        OPEN_COUNT = OPEN_COUNT+1;
        OPEN(OPEN_COUNT,:)=insert_open(exp_array(i,1),exp_array(i,2),xNode,yNode,exp_array(i,3),exp_array(i,4),exp_array(i,5));
    end %End of insert new element into the OPEN list
 end %End of i for
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 %END OF WHILE LOOP
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 %Find out the node with the smallest fn 
  index_min_node = min_fn(OPEN,OPEN_COUNT,xTarget,yTarget);
  if (index_min_node ~= -1)    
   %Set xNode and yNode to the node with minimum fn
   xNode=OPEN(index_min_node,2);
   yNode=OPEN(index_min_node,3);
   path_cost=OPEN(index_min_node,6);%Update the cost of reaching the parent node
  %Move the Node to list CLOSED
  CLOSED_COUNT=CLOSED_COUNT+1;
  CLOSED(CLOSED_COUNT,1)=xNode;
  CLOSED(CLOSED_COUNT,2)=yNode;
  OPEN(index_min_node,1)=0;
  else
      %No path exists to the Target!!
      NoPath=0;%Exits the loop!
  end%End of index_min_node check
end%End of While Loop
%Once algorithm has run The optimal path is generated by starting of at the
%last node(if it is the target node) and then identifying its parent node
%until it reaches the start node.This is the optimal path
i=size(CLOSED,1);
Optimal_path=[];
xval=CLOSED(i,1);
yval=CLOSED(i,2);
i=1;
Optimal_path(i,1)=xval;
Optimal_path(i,2)=yval;
i=i+1;
if ( (xval == xTarget) && (yval == yTarget))
    inode=0;
   %Traverse OPEN and determine the parent nodes
   parent_x=OPEN(node_index(OPEN,xval,yval),4);%node_index returns the index of the node
   parent_y=OPEN(node_index(OPEN,xval,yval),5);
   
   while( parent_x ~= xStart || parent_y ~= yStart)
           Optimal_path(i,1) = parent_x;
           Optimal_path(i,2) = parent_y;
           %Get the grandparents:-)
           inode=node_index(OPEN,parent_x,parent_y);
           parent_x=OPEN(inode,4);%node_index returns the index of the node
           parent_y=OPEN(inode,5);
           i=i+1;
   end
 j=size(Optimal_path,1);
 %Plot the Optimal Path!
 p=plot(Optimal_path(j,1),Optimal_path(j,2),'bo');
 j=j-1;
 for i=j:-1:1
  pause(.25);
  set(p,'XData',Optimal_path(i,1),'YData',Optimal_path(i,2));
 drawnow ;
 end
 plot(Optimal_path(:,1),Optimal_path(:,2));
else
 pause(1);
 h=msgbox('Sorry, No path exists to the Target!','warn');
 uiwait(h,5);
end
hold off

%% APF Algorithm
% Map Scaling
obstaclePositions = obstaclePositions * 100;
xTarget = xTarget/2 * 100;
yTarget = yTarget/2 * 100;
xStart = xStart/2 * 100;
yStart = yStart/2 * 100;

% Define APF Obstacles
apfObstacles = zeros(1000,2,obstacleCount);
p = linspace(0,2*pi,1000);
r = sqrt((scaleFactor/2)^2+(scaleFactor/2)^2);
for i = 1:obstacleCount   
    x = obstaclePositions(i,1) + r*cos(p);
    y = obstaclePositions(i,2) + r*sin(p);

    apfObstacles(1:end,1,i) = x;
    apfObstacles(1:end,2,i) = y;
end

% Define Trespass Regions
trespassRegion = zeros(400,2,obstacleCount);
for i = 1:obstacleCount
    x1 = obstaclePositions(i,1) - 50;
    x2 = obstaclePositions(i,1) + 50;   
    y1 = obstaclePositions(i,2) - 50; 
    y2 = obstaclePositions(i,2) + 50;
    
    x = [linspace(x1,x1,100) linspace(x1,x2,100) linspace(x2,x2,100) linspace(x2,x1,100)]';
    y = [linspace(y1,y2,100) linspace(y2,y2,100) linspace(y2,y1,100) linspace(y1,y1,100)]';

    trespassRegion(1:end,1,i) = x;
    trespassRegion(1:end,2,i) = y;
end

% Define APF Parameters
zeta = 10;
eta = 100;
dstar = 0.3;
Qstar = 300;

%% A* + APF Waypoint Following Simulation
% Determine Initial Heading, Drone Will Be Assumed to Be Facing The Target
initialHeading = atan((xTarget - xStart) / (yTarget - yStart));

% Assign Lookahead Distance
lookaheadDistance = 0;

% Assign Variance Range
range = 0.35;

% Run Simulation
waypoints = flip([Optimal_path zeros(length(Optimal_path),1)],1);
waypoints = waypoints/2 * 100;
waypoints(:,3) = ones(length(Optimal_path),1)*50;

% Run Simulation
counter = 1;
tic;
apfPathfinder = sim('DroneAStarAPFCombined.slx');
toc;
Translation = apfPathfinder.Translation.Data;
North = Translation(:,1);
East = Translation(:,2);

% Plot
figure(2)
hold on
grid on
plot(waypoints(:,1),waypoints(:,2),'--b')
plot(North, East, '-r')
% plot(CombinedMoving(:,1),CombinedMoving(:,2),'-g')
plot(TranslationAStarCombinedOld(:,1),TranslationAStarCombinedOld(:,2),'-g')
plot(xStart, yStart,'bo');
plot(xTarget, yTarget,'gd');

for i = 1:obstacleCount
    plot(apfObstacles(1:end,1,i), apfObstacles(1:end,2,i), 'k-')
end

for i = 1:obstacleCount
    plot(trespassRegion(1:end,1,i), trespassRegion(1:end,2,i), 'g--')
end

title("A*-APF Pathfinding")
legend('Planned Path','Flight Path (Moving Target)','Flight Path (Old)','Start Position','Target Position','APF Particles');
xlabel('North Position (m)');
ylabel('East Position (m)');

ylim ([0 2100]);
xlim ([0 2100]);
hold off