clear
load exampleMaps

map = occupancyMap(simpleMap,4);

ss = stateSpaceSE2;
sv = validatorOccupancyMap(ss);

sv.Map = map;
sv.ValidationDistance = 0.01;
ss.StateBounds = [map.XWorldLimits; map.YWorldLimits; [-pi pi]];

planner = plannerRRTStar(ss,sv, ...
          ContinueAfterGoalReached=true, ...
          MaxIterations=2500, ...
          MaxConnectionDistance=0.3);

start = [1 1 0];
goal = [5 1 0];

rng(100,'twister') % repeatable result
[pthObj,solnInfo] = plan(planner,start,goal);

show(map)

hold on

plot(pthObj.States(:,1),pthObj.States(:,2),'r-','LineWidth',2)