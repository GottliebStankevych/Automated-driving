function scenario = basic_scenario_designer(openApp)
% Replan the saved scenario and open a replay in Driving Scenario Designer.
% The scenario file is read but not overwritten.
if nargin>0 && (ischar(openApp) || isstring(openApp))
    if strcmpi(openApp,'network-moving')
        scenario=runMovingTraffic(true); return
    elseif strcmpi(openApp,'network-moving-test')
        scenario=runMovingTraffic(false); return
    elseif strcmpi(openApp,'network-passing-test')
        scenario=runMovingTraffic(false,true); return
    elseif strcmpi(openApp,'signal-gate-test')
        testSignalGate(); scenario=[]; return
    elseif strcmpi(openApp,'network')
        scenario=networkSimulation(true); return
    elseif strcmpi(openApp,'network-test')
        scenario=networkSimulation(false); return
    elseif strcmpi(openApp,'network-blocked-test')
        scenario=networkSimulation(false,true); return
    elseif strcmpi(openApp,'lights')
        previewTrafficLights(); scenario=[]; return
    elseif strcmpi(openApp,'lights-test')
        trafficLightSelfTest(); scenario=[]; return
    else
        error('Unknown mode. Use basic_scenario_designer(''lights'') for the light preview.');
    end
end
if nargin<1, openApp=true; end
result=planBasicScenario();
folder=fileparts(mfilename('fullpath'));
loaded=load(fullfile(folder,'basic_scenario.mat'),'data');
spec=loaded.data; a=spec.ActorSpecifications; rs=spec.RoadSpecifications(1);
% gets the data about the road and vehicles 
% it gets vehicle positions, dimensions and orientations, as well as the road's centre and width.
assert(size(result.path,1)>1,'No movement is available for a Designer replay.');
path=result.path; lengths=hypot(diff(path(:,1)),diff(path(:,2)));
times=[0;cumsum(lengths)/result.speed];
scenario=drivingScenario('SampleTime',0.05,'StopTime',times(end)+0.05);
road(scenario,rs.Centers,'Lanes',rs.Lanes);
cars=cell(1,numel(a)); egoIndex=find([a.ActorID]==spec.EgoCarId,1);
for k=1:numel(a)
    cars{k}=vehicle(scenario,'ClassID',a(k).ClassID,'Length',a(k).Length, ...
        'Width',a(k).Width,'Height',a(k).Height,'Mesh',a(k).Mesh, ...
        'Position',a(k).Position,'Yaw',a(k).Yaw,'PlotColor',a(k).PlotColor, ...
        'RearOverhang',a(k).RearOverhang,'FrontOverhang',a(k).FrontOverhang, ...
        'Wheelbase',a(k).Wheelbase);
end
waypoints=[path(:,1:2),repmat(a(egoIndex).Position(3),size(path,1),1)];
course=path(:,3);
course(2:end-1)=(path(2:end-1,3)+path(3:end,3))/2;
trajectory(cars{egoIndex},waypoints,'TimeOfArrival',times, ...
    'Course',rad2deg(course));
% Verify the trajectory that Designer will actually replay, including its
% interpolation, at the scenario sampling times before opening the app.
c=rs.Centers; [~,order]=sort(c(:,1)); c=c(order,:);
slope=(c(2,2)-c(1,2))/(c(2,1)-c(1,1)); halfWidth=sum(rs.Lanes.Width)/2;
count=0; bad=false; reason='';
while advance(scenario)
    count=count+1;
    v=corners(cars{egoIndex});
    roadCenter=c(1,2)+slope*(v(:,1)-c(1,1));
    if any(abs(v(:,2)-roadCenter)>halfWidth)
        bad=true; reason='ego vehicle leaves the road'; break
    end
    for k=1:numel(cars)
        if k==egoIndex, continue; end
        if overlaps(v,corners(cars{k}))
            bad=true; reason=sprintf('overlap with actor %d',a(k).ActorID); break
        end
    end
if bad
    [~,nearest]=min(abs(path(:,1)-cars{egoIndex}.Position(1)));
    fprintf('Closest planned pose: x %.2f y %.2f yaw %.1f degrees\n',path(nearest,1),path(nearest,2),rad2deg(path(nearest,3)));
    break
end
end
assert(~bad,'Designer replay check failed at %.2f s: %s (ego x %.2f, y %.2f, yaw %.1f).',scenario.SimulationTime,reason,cars{egoIndex}.Position(1),cars{egoIndex}.Position(2),cars{egoIndex}.Yaw);
restart(scenario);
fprintf('Replay checked at %d time steps; no sampled overlaps or road departures.\n',count);
if ~result.reachedGoal
    fprintf('Only a partial path was found; the vehicle stops at the last waypoint.\n');
end
if openApp
    drivingScenarioDesigner(scenario);
    fprintf('Press Play in Driving Scenario Designer. This is a planned replay.\n');
end
end

function v=corners(car)
local=[-car.RearOverhang -car.Width/2;car.Length-car.RearOverhang -car.Width/2; ...
    car.Length-car.RearOverhang car.Width/2;-car.RearOverhang car.Width/2];
ang=deg2rad(car.Yaw); R=[cos(ang) -sin(ang);sin(ang) cos(ang)];
v=local*R.'+car.Position(1:2);
end

function hit=overlaps(a,b)
hit=true;
for p={a,b}
    poly=p{1};
    for j=1:2
        edge=poly(j+1,:)-poly(j,:); axis=[-edge(2),edge(1)];
        aa=a*axis.'; bb=b*axis.';
        if max(aa)<min(bb) || max(bb)<min(aa), hit=false; return; end
    end
end
end

function result = planBasicScenario()
% Simple offline path search with stationary traffic.

% Uses saved scenario geometry, not camera/lidar measurements.

file = fullfile(fileparts(mfilename('fullpath')), 'basic_scenario.mat');
s = load(file, 'data');
roadSpec = s.data.RoadSpecifications;
actors = s.data.ActorSpecifications;
assert(numel(roadSpec)==1 && size(roadSpec.Centers,1)==2, ...
    'This first planner requires one straight road with two road centers.');
assert(all(abs([actors.Yaw])<1e-6), ...
    'This first planner requires vehicles facing in the positive X direction.');
assert(all(arrayfun(@(a) isempty(a.Waypoints), actors(2:end))), ...
    'This planner assumes stationary traffic; remove traffic trajectories first.');

ego = actors(s.data.EgoCarId);
traffic = actors([actors.ActorID] ~= ego.ActorID);
c = roadSpec.Centers;
[~,ix] = sort(c(:,1)); c = c(ix,:);
slope = (c(2,2)-c(1,2))/(c(2,1)-c(1,1));
mid = @(x) c(1,2) + slope*(x-c(1,1));
halfRoad = sum(roadSpec.Lanes.Width)/2;
% The code uses the two road-centre points to calculate the middle of the road at any X position
% The planner prefers to stay near mid(x). It also checks that the vehicle stays between the road edges.
dx = 0.5; dy = 0.10; margin = 0.10;
speed = 5; % m/s, demonstration speed; not a time-optimal speed profile.
% The search considers positions every 0.5 m forward and 0.1 m sideways. The margin adds 10 cm around the ego vehicle when the planner checks obstacles. spe
%At each forward step, the search can consider moving left, right or straight. Over many steps, these small changes form a path that can bend around traffic.
x0 = ego.Position(1); y0 = ego.Position(2);
xEnd = c(2,1) - (ego.Length-ego.RearOverhang) - margin - dx;
x = x0:dx:xEnd;
y = y0 + (-ceil(2*halfRoad/dy):ceil(2*halfRoad/dy))*dy;
steps = -3:3; ns = numel(steps); ny = numel(y); nx = numel(x);
cost = inf(ny,ns); startY = find(abs(y-y0)<1e-9,1); cost(startY,steps==0)=0;
previousY = zeros(ny,ns,nx,'uint16');
previousS = zeros(ny,ns,nx,'uint8');
lastReachable = 1;
for i=2:nx
    next = inf(ny,ns);
    for oldY=1:ny
        for oldS=1:ns
            if ~isfinite(cost(oldY,oldS)), continue; end
            for newS=1:ns
                if abs(steps(newS)-steps(oldS))>1, continue; end
                newY=oldY+steps(newS);
                if newY<1 || newY>ny, continue; end
                yaw=atan2(y(newY)-y(oldY),dx);
                if ~clearPose(x(i),y(newY),yaw,ego,traffic,mid,halfRoad,margin,dx)
                    continue
                end
                oldYaw=atan2(steps(oldS)*dy,dx);
                if ~clearPose((x(i)+x(i-1))/2,(y(newY)+y(oldY))/2, ...
                        (yaw+oldYaw)/2,ego,traffic,mid,halfRoad,margin,dx)
                    continue
                end
                % Short paths near the line, with a preference for gentle changes.
                segment=hypot(dx,y(newY)-y(oldY));
                penalty=0.025*(y(newY)-mid(x(i)))^2 + ...
                    5*(steps(newS)-steps(oldS))^2;
                trial=cost(oldY,oldS)+segment+penalty;
                if trial<next(newY,newS)
                    next(newY,newS)=trial;
                    previousY(newY,newS,i)=oldY;
                    previousS(newY,newS,i)=oldS;
                end
            end
        end
    end
    if ~any(isfinite(next(:))), break; end
    cost=next; lastReachable=i;
end
% If the goal is unreachable, retain the safest reachable partial path.
[~,best]=min(cost(:)); [iy,is]=ind2sub(size(cost),best);
path=zeros(lastReachable,3);
for i=lastReachable:-1:1
    path(i,:)=[x(i),y(iy),atan2(steps(is)*dy,dx)];
    if i>1
        oldY=previousY(iy,is,i); oldS=previousS(iy,is,i);
        iy=double(oldY); is=double(oldS);
    end
end
path(1,3)=deg2rad(ego.Yaw);
result.path=path;
result.reachedGoal=lastReachable==nx;
result.speed=speed;
result.travelTime=sum(hypot(diff(path(:,1)),diff(path(:,2))))/speed;
if result.reachedGoal
    fprintf('Path found: %.1f m, simulated travel time %.1f s at %.1f m/s.\n', ...
        result.travelTime*speed,result.travelTime,speed);
else
    fprintf('No complete path found on this grid. The vehicle stops at X = %.1f m.\n',path(end,1));
end
end

function ok=clearPose(x,y,yaw,ego,traffic,mid,halfRoad,margin,dx)
v=vehicleCorners(x,y,yaw,ego,margin);
if any(abs(v(:,2)-mid(v(:,1)))>halfRoad), ok=false; return; end
ok=true;
for k=1:numel(traffic)
    a=traffic(k);
    other=vehicleCorners(a.Position(1),a.Position(2),deg2rad(a.Yaw),a,0);
    if overlaps(v,other)
        ok=false; return
    end
end
end

function v=vehicleCorners(x,y,yaw,a,margin)
rear=-a.RearOverhang-margin; front=a.Length-a.RearOverhang+margin;
w=a.Width/2+margin;
local=[rear -w;front -w;front w;rear w];
R=[cos(yaw) -sin(yaw);sin(yaw) cos(yaw)];
v=local*R.'+[x y];
end

function previewTrafficLights()
% Visual demonstration only. The vehicle and signal controls are not linked.
s=load(fullfile(fileparts(mfilename('fullpath')),'basic_scenario.mat'),'data');
d=s.data; a=d.ActorSpecifications;
lights=find([a.ClassID]==7);
assert(numel(lights)>=2,'The saved scenario needs at least two class 7 traffic-light actors.');
sc=drivingScenario;
for k=1:numel(d.RoadSpecifications)
    r=d.RoadSpecifications(k); road(sc,r.Centers,'Lanes',r.Lanes);
end
for k=1:numel(a)
    if a(k).ClassID==7
        actor(sc,'ClassID',7,'Length',a(k).Length,'Width',a(k).Width, ...
            'Height',a(k).Height,'Position',a(k).Position,'Yaw',a(k).Yaw,'PlotColor',a(k).PlotColor);
    else
        vehicle(sc,'ClassID',a(k).ClassID,'Length',a(k).Length,'Width',a(k).Width, ...
            'Height',a(k).Height,'Position',a(k).Position,'Yaw',a(k).Yaw,'PlotColor',a(k).PlotColor, ...
            'RearOverhang',a(k).RearOverhang,'FrontOverhang',a(k).FrontOverhang,'Wheelbase',a(k).Wheelbase);
    end
end
fig=figure('Name','Traffic-light preview: stationary vehicles','NumberTitle','off');
plot(sc); hold on
h=gobjects(1,2);
for k=1:2
    p=a(lights(k)).Position;
    h(k)=plot(p(1),p(2),'o','MarkerSize',16,'MarkerEdgeColor','k','LineWidth',1.5);
    text(p(1)+2,p(2)+2,sprintf('Light %d',k),'FontWeight','bold');
end
fprintf('Light preview only: vehicles are stationary and do not react to the lights.\n');
start=tic;
while isgraphics(fig)
    t=toc(start); [one,two]=signalStates(t);
    set(h(1),'MarkerFaceColor',lightColour(one));
    set(h(2),'MarkerFaceColor',lightColour(two));
    title(sprintf('Signal preview: %.1f s | Light 1: %s | Light 2: %s',t,one,two));
    drawnow; pause(0.1);
end
end

function [one,two]=signalStates(t)
% Two 10-second greens, two 3-second yellows and two 1-second all-red gaps.
p=mod(t,28);
if p<10, one='green'; two='red';
elseif p<13, one='yellow'; two='red';
elseif p<14, one='red'; two='red';
elseif p<24, one='red'; two='green';
elseif p<27, one='red'; two='yellow';
else, one='red'; two='red';
end
end

function c=lightColour(state)
if strcmp(state,'green'), c=[0 0.8 0];
elseif strcmp(state,'yellow'), c=[1 0.8 0];
else, c=[1 0 0]; end
end

function result = runMovingTraffic(show,testPassing)
% Circulate on one continuous figure-eight route through the saved roads.
if nargin<2, testPassing=false; end
folder = fileparts(mfilename('fullpath'));
saved = load(fullfile(folder,'basic_scenario.mat'),'data');
spec = saved.data;
actors = spec.ActorSpecifications;
ego = find([actors.ActorID]==spec.EgoCarId,1);
assert(numel(spec.RoadSpecifications)==4 && ~isempty(ego), ...
    'Moving traffic expects the saved four-road figure eight.');
vehicles = find(ismember([actors.ClassID],[1 2]));
assert(ismember(ego,vehicles),'The ego actor must be a vehicle.');
traffic = setdiff(vehicles,ego,'stable');
lights = find([actors.ClassID]==7);
assert(numel(lights)==2,'The figure eight needs two traffic-light actors.');
[route, roads] = closedRoadRoute(spec.RoadSpecifications);
a = actors(vehicles);
egoIndex = find(vehicles==ego);
trafficIndex = find(vehicles~=ego);
count = numel(a);
startS = zeros(count,1);
initialOffset = startS;
position = zeros(count,2);
yaw = startS;
yawSaved = deg2rad([a.Yaw].');
for i=1:count
    [startS(i),initialOffset(i)] = projectToLoop(route,a(i).Position(1:2),yawSaved(i));
end

% Precompute where the full rectangular footprint fits at each route sample.
dims = [[a.Length].' [a.Width].' [a.RearOverhang].'];
[shapes,~,shapeIndex] = unique(dims,'rows');
lower = zeros(numel(route.s),size(shapes,1));
upper = lower;
for i=1:size(shapes,1)
    [lower(:,i),upper(:,i)] = routeLaneLimits(route,roads,a(find(shapeIndex==i,1)));
    [lower(:,i),upper(:,i)] = smoothLaneLimits(route.s,lower(:,i),upper(:,i));
end
route.lower = lower;
route.upper = upper;
roadGrid = loopRoadGrid(roads);
side = sign(initialOffset);
side(side==0) = 1;
% Keep each vehicle on the side it originally occupied.
normalOffset = side.*max(abs(initialOffset),1.25);
offset = initialOffset;
for i=1:count
    [position(i,:),yaw(i),offset(i)] = loopPose(route,startS(i),offset(i),shapeIndex(i));
end
egoStart = a(egoIndex).Position(1:2);
% Preserve the exact saved start and finish pose of the ambulance.
position(egoIndex,:) = egoStart;
yaw(egoIndex) = yawSaved(egoIndex);
savedPositions = reshape([a.Position],3,[]).';
fprintf('Continuous route %.1f m. Maximum adjustment to traffic start poses %.2f m.\n', ...
    route.length,max(vecnorm(position(trafficIndex,:)-savedPositions(trafficIndex,1:2),2,2)));

dt = 0.25;
requiredClearance = 0.25;
speed = ones(count,1);
speed(egoIndex) = 3;
geometry.front = [a.Length].'-[a.RearOverhang].';
geometry.rear = [a.RearOverhang].';
geometry.radius = hypot(max(geometry.front,geometry.rear),[a.Width].'/2);
unwrapped = startS;
finishS = startS(egoIndex)+route.length;
distanceDriven = zeros(count,1);
yielded = false(count,1);
egoFinished = false;
waitSeconds = 0;
finishTime = NaN;
atFinish = NaN(count,1);
time = 0;
lastMotionTime = 0;
redClearances = 0;
collision = false;
offRoad = false;
boxes = zeros(4,2,count);
padded = boxes;
smallestGap = inf;
clearanceViolation = false;
previousStations = unwrapped;
egoTarget = 0;
egoPrepare = false;
replanAt = 0;
rejection = strings(count,1);
for i=1:count
    boxes(:,:,i) = vehicleCorners(position(i,1),position(i,2),yaw(i),a(i),0);
    padded(:,:,i) = vehicleCorners(position(i,1),position(i,2),yaw(i),a(i),requiredClearance/2);
end
junction = loopJunction(spec.RoadSpecifications);
seenAhead = false(count,1);
passTimes = NaN(count,1);
passOffsets = NaN(count,1);
if show
    [fig,handles,lamp,status] = drawMovingLoop(roads,route,boxes,a,actors(lights));
end
while show || time<2400
    if show && ~isgraphics(fig), break; end
    time = time+dt;
    [mainLight,crossLight] = signalStates(time+12);
    signalGreen = [strcmp(mainLight,'green'), strcmp(crossLight,'green')];
    axisAt = 1+double(abs(sin(yaw))>abs(cos(yaw)));
    trafficVelocity = min(1,max(0,(unwrapped-previousStations)/dt));
    previousStations = unwrapped;
    yieldNow = vecnorm(position-position(egoIndex,:),2,2)<=30;
    yielded(trafficIndex) = yielded(trafficIndex) | yieldNow(trafficIndex);
    % Move the leaders first so a queue can advance in the same time step.
    [~,order] = sort(mod(unwrapped,route.length),'descend');
    for i=order.'
        if i==egoIndex && egoFinished, continue; end
        isEgo = i==egoIndex;
        passingParkedEgo = false;
        desired = normalOffset(i);
        if yielded(i), desired = side(i)*3.5; end
        if isEgo
            if time>=replanAt && unwrapped(i)<=finishS-12
                [egoTarget,egoPrepare] = choosePassingOffset(route,unwrapped,offset,shapeIndex,a, ...
                    i,trafficIndex,trafficVelocity,padded,geometry,requiredClearance,roadGrid);
                replanAt = time+0.75;
            end
            desired = egoTarget;
            if unwrapped(i)>finishS-12
                fraction = max(0,1-(finishS-unwrapped(i))/12);
                desired = fraction*initialOffset(i);
                egoPrepare = false;
            end
        elseif egoFinished
            % The ambulance is parked at its saved start. Keep its lane
            % passable for circulating traffic via a gradual merge.
            toParked = mod(startS(egoIndex)-unwrapped(i),route.length);
            pastParked = mod(unwrapped(i)-startS(egoIndex),route.length);
            if toParked<26 || pastParked<12
                passingParkedEgo = true;
                desired = -side(egoIndex)*2.0;
            end
        end
        [candidate,sNext,yNext,oNext,bNext,clearOnRed,rejection(i)] = nextLoopMove( ...
            i,egoIndex,position,yaw,boxes,padded,a,axisAt,junction,signalGreen, ...
            route,unwrapped,offset(i),desired,shapeIndex(i),speed(i)*dt, ...
            finishS,egoStart,yawSaved(egoIndex),egoFinished,passingParkedEgo,roadGrid,geometry, ...
            requiredClearance,isEgo && egoPrepare);
        displacement = norm(candidate-position(i,:));
        if sNext==unwrapped(i) && displacement<1e-8
            if isEgo, waitSeconds = waitSeconds+dt; end
            continue
        end
        distanceDriven(i) = distanceDriven(i)+displacement;
        lastMotionTime = time;
        position(i,:) = candidate;
        unwrapped(i) = sNext;
        yaw(i) = yNext;
        offset(i) = oNext;
        boxes(:,:,i) = bNext;
        padded(:,:,i) = vehicleCorners(candidate(1),candidate(2),yNext,a(i),requiredClearance/2);
        axisAt(i) = 1+double(abs(sin(yNext))>abs(cos(yNext)));
        redClearances = redClearances+clearOnRed;
        if isEgo && sNext>=finishS-1e-8
            egoFinished = true;
            finishTime = time;
            atFinish = unwrapped;
            fprintf('Ambulance returned to its start at %.1f s. Traffic continues.\n',time);
        end
    end
    % Independent checks on the accepted poses.
    if ~all(loopRoadQuery(reshape(permute(boxes,[1 3 2]),[],2),roadGrid))
        offRoad = true;
        break
    end
    for i=1:count-1
        near = find(vecnorm(position(i+1:end,:)-position(i,:),2,2) ...
            <=geometry.radius(i)+geometry.radius(i+1:end))+i;
        if any(arrayfun(@(j) overlaps(boxes(:,:,i),boxes(:,:,j)),near))
            collision = true;
            break
        end
    end
    if collision, break; end
    nearby = trafficIndex(vecnorm(position(trafficIndex,:)-position(egoIndex,:),2,2) ...
        <=geometry.radius(egoIndex)+geometry.radius(trafficIndex)+2);
    currentGap = inf;
    for i=reshape(nearby,1,[])
        currentGap = min(currentGap,rectangleGap(boxes(:,:,i),boxes(:,:,egoIndex)));
    end
    smallestGap = min(smallestGap,currentGap);
    if currentGap<requiredClearance-1e-7
        clearanceViolation = true;
        break
    end
    if ~egoFinished
        separation=mod(unwrapped-unwrapped(egoIndex)+route.length/2,route.length)-route.length/2;
        seenAhead(trafficIndex)=seenAhead(trafficIndex) | ...
            (separation(trafficIndex)>0 & separation(trafficIndex)<30);
        passed=seenAhead & isnan(passTimes) & separation>-20 & ...
            separation < -(geometry.rear(egoIndex)+geometry.front+requiredClearance);
        passTimes(passed)=time;
        passOffsets(passed)=offset(egoIndex);
    end
    if testPassing && time>=35, break; end
    laps = floor((unwrapped-startS+1e-7)/route.length);
    if show
        if ~isgraphics(fig), break; end
        for i=1:count
            set(handles(i),'XData',boxes(:,1,i),'YData',boxes(:,2,i));
        end
        set(lamp(1),'MarkerFaceColor',lightColour(mainLight))
        set(lamp(2),'MarkerFaceColor',lightColour(crossLight))
        if egoFinished
            message = sprintf('Ambulance back at start | traffic laps %d to %d',min(laps(trafficIndex)),max(laps(trafficIndex)));
        else
            progress = 100*(unwrapped(egoIndex)-startS(egoIndex))/route.length;
            gapLabel = 'clear';
            if isfinite(currentGap), gapLabel=sprintf('%.2f m',currentGap); end
            message = sprintf('Ambulance %.0f%% | nearby gap %s | t %.0f s',progress,gapLabel,time);
        end
        set(status,'String',message,'Tag','MovingTrafficStatus')
        drawnow limitrate
        pause(.015);
    elseif egoFinished && all(laps(trafficIndex)>=2) && ...
            all(unwrapped(trafficIndex)-atFinish(trafficIndex)>=route.length)
        break
    elseif time-lastMotionTime>60
        fprintf('No vehicle could advance for 60 simulated seconds.\n');
        break
    elseif mod(time,300)==0
        fprintf('t %.0f s, ambulance %.0f%% of lap, traffic minimum %d laps.\n', ...
            time,100*(unwrapped(egoIndex)-startS(egoIndex))/route.length,min(laps(trafficIndex)));
    end
end
laps = floor((unwrapped-startS+1e-7)/route.length);
result = struct('completedLoop',egoFinished,'finishTime',finishTime, ...
    'returnError',norm(position(egoIndex,:)-egoStart),'routeLength',route.length, ...
    'trafficActorIDs',[a(trafficIndex).ActorID],'trafficLaps',laps(trafficIndex).', ...
    'trafficLapsAfterReturn',((unwrapped(trafficIndex)-atFinish(trafficIndex))/route.length).', ...
    'trafficDistance',distanceDriven(trafficIndex).','yielded',nnz(yielded), ...
    'waitSeconds',waitSeconds,'nonGreenClearanceSteps',redClearances, ...
    'collision',collision,'roadDeparture',offRoad,'positions',position, ...
    'minimumClearance',smallestGap,'requiredClearance',requiredClearance,'clearanceViolation',clearanceViolation, ...
    'overtakenActorIDs',[a(~isnan(passTimes)).ActorID], ...
    'passTimes',passTimes(~isnan(passTimes)).','passOffsets',passOffsets(~isnan(passTimes)).', ...
    'time',time,'station',mod(unwrapped,route.length),'laneOffset',offset,'rejection',rejection);
fprintf('Ambulance lap %d, traffic laps %d to %d, simulation %.1f s, overlaps %d, off road %d.\n', ...
    egoFinished,min(result.trafficLaps),max(result.trafficLaps),time,collision,offRoad);
fprintf('Smallest sampled ambulance-to-traffic gap %.3f m (minimum %.2f m).\n',smallestGap,requiredClearance);
end

function [route,roads] = closedRoadRoute(spec)
roads = cell(1,numel(spec));
axisLines = cell(size(roads));
for i=1:numel(spec)
    temp = drivingScenario;
    road(temp,spec(i).Centers,'Lanes',spec(i).Lanes);
    poly = roadBoundaries(temp);
    assert(numel(poly)==1,'Expected a single boundary polygon for road %d.',i);
    poly = poly{1}(:,1:2);
    roads{i} = poly;
    [~,caps] = maxk(vecnorm(diff(poly),2,2),2);
    caps = sort(caps);
    edgeA = poly(caps(1)+1:caps(2),:);
    edgeB = poly([caps(2)+1:end-1,1:caps(1)],:);
    assert(size(edgeA,1)==size(edgeB,1),'Road %d boundary samples could not be paired.',i);
    line = (edgeA+flipud(edgeB))/2;
    if norm(line(1,:)-spec(i).Centers(1,1:2))>norm(line(end,:)-spec(i).Centers(1,1:2))
        line = flipud(line);
    end
    axisLines{i} = line;
end
% Road 1 east, road 3 around the first bend, road 2 north, road 4 back.
parts = {flipud(axisLines{1}),flipud(axisLines{3}),flipud(axisLines{2}),axisLines{4}};
knots = zeros(0,2);
joins = zeros(numel(parts),2);
for k=1:numel(parts)
    p=parts{k};
    next = parts{mod(k,numel(parts))+1};
    joins(k,:) = (p(end,:)+next(1,:))/2;
    % Leave space for the spline to round each seam between road segments.
    trim=6;
    along=[0;cumsum(vecnorm(diff(p),2,2))];
    knots=[knots;p(along>=trim & along<=along(end)-trim,:)]; %#ok<AGROW>
end
knots = [knots;knots(1,:)];
u = [0;cumsum(vecnorm(diff(knots),2,2))];
period = u(end);
wrap = min(20,size(knots,1)-2);
uWide = [u(end-wrap:end-1)-period;u;u(2:wrap+1)+period];
pWide = [knots(end-wrap:end-1,:);knots;knots(2:wrap+1,:)];
q = linspace(0,period,ceil(period/0.20)+1).';
xy = interp1(uWide,pWide,q,'spline');
tangent = [xy(2,:)-xy(end-1,:);xy(3:end,:)-xy(1:end-2,:);xy(2,:)-xy(end-1,:)];
route.s = [0;cumsum(vecnorm(diff(xy),2,2))];
route.xy = xy;
route.heading = unwrap(atan2(tangent(:,2),tangent(:,1)));
route.length = route.s(end);
route.lookups = griddedInterpolant(route.s,[route.xy route.heading],'linear');
% On the two curves, vehicles queue single file so their swept outlines
% can use the width at the joins. Allow room to merge before each curve.
joinS = zeros(1,numel(parts));
for k=1:numel(parts)
    [~,ix] = min(sum((xy-joins(k,:)).^2,2));
    joinS(k) = route.s(ix);
end
route.curveStarts = joinS([1 3])-24;
route.curveLengths = mod(joinS([2 4])-route.curveStarts,route.length)+14;
end

function [s,offset] = projectToLoop(route,p,h)
start = route.xy(1:end-1,:);
steps = diff(route.xy);
fraction = min(1,max(0,sum((p-start).*steps,2)./sum(steps.^2,2)));
projected = start+fraction.*steps;
err = sum((projected-p).^2,2);
heading = route.heading(1:end-1);
err(abs(mod(heading-h+pi,2*pi)-pi)>pi/2) = inf;
[~,i] = min(err);
s = route.s(i)+fraction(i)*(route.s(i+1)-route.s(i));
ref = route.lookups(s);
offset = dot(p-ref(1:2),[-sin(ref(3)) cos(ref(3))]);
end

function [lower,upper] = routeLaneLimits(route,roads,a)
% Tabulate the contiguous interval of allowed rear-axle offsets.
offsets = -3.6:.1:3.6;
heading = route.heading;
forward = [cos(heading) sin(heading)];
left = [-sin(heading) cos(heading)];
usable = true(numel(heading),numel(offsets));
front = a.Length-a.RearOverhang+0.03;
rear = -a.RearOverhang-0.03;
width = a.Width/2+0.03;
for along=[rear (rear+front)/2 front]
    for across=[-width width]
        point = route.xy+along*forward+across*left;
        x = point(:,1)+left(:,1)*offsets;
        y = point(:,2)+left(:,2)*offsets;
        usable = usable & reshape(loopOnRoad([x(:) y(:)],roads),size(usable));
    end
end
lower = zeros(size(heading));
upper = lower;
for j=1:numel(heading)
    [~,middle] = min(abs(offsets)+100*~usable(j,:));
    if ~usable(j,middle)
        error('No %.1f m wide vehicle pose fits at route station %.1f m near [%.2f %.2f].', ...
            a.Width,route.s(j),route.xy(j,1),route.xy(j,2));
    end
    first = find(~usable(j,1:middle),1,'last');
    last = find(~usable(j,middle:end),1,'first');
    if isempty(first), first=0; end
    if isempty(last), last=numel(offsets)-middle+2; end
    lower(j) = offsets(first+1);
    upper(j) = offsets(middle+last-2);
end
end

function [lower,upper] = smoothLaneLimits(s,lower,upper)
% Move inward before an upcoming pinch point. A limit at one station
% constrains neighbouring stations as well, based on distance to it.
ds = diff(s);
for rate=[.18 .30 .50 .80 1.25]
    low = repmat(lower(1:end-1),3,1);
    high = repmat(upper(1:end-1),3,1);
    step = repmat(rate*ds,3,1);
    for i=2:numel(low)
        low(i) = max(low(i),low(i-1)-step(i-1));
        high(i) = min(high(i),high(i-1)+step(i-1));
    end
    for i=numel(low)-1:-1:1
        low(i) = max(low(i),low(i+1)-step(i));
        high(i) = min(high(i),high(i+1)+step(i));
    end
    middle = numel(ds)+(1:numel(ds));
    if all(low(middle)<=high(middle))
        lower = low([middle middle(1)]);
        upper = high([middle middle(1)]);
        return
    end
end
end

function on = loopOnRoad(points,roads)
on = false(size(points,1),1);
for k=1:numel(roads)
    b = roads{k};
    near = ~on & points(:,1)>=min(b(:,1)) & points(:,1)<=max(b(:,1)) & ...
        points(:,2)>=min(b(:,2)) & points(:,2)<=max(b(:,2));
    if any(near)
        on(near) = inpolygon(points(near,1),points(near,2),b(:,1),b(:,2));
    end
end
end

function grid = loopRoadGrid(roads)
% Classify cells away from pavement edges once, and use the polygons
% directly for any query in a cell that could contain a boundary.
allPoints = vertcat(roads{:});
grid.origin = floor(min(allPoints,[],1))-1;
grid.step = .5;
last = ceil(max(allPoints,[],1))+1;
x = grid.origin(1)+grid.step/2:grid.step:last(1);
y = grid.origin(2)+grid.step/2:grid.step:last(2);
[X,Y] = ndgrid(x,y);
grid.state = int8(2*reshape(loopOnRoad([X(:) Y(:)],roads),size(X))-1);
for k=1:numel(roads)
    a=roads{k}(1:end-1,:);
    b=roads{k}(2:end,:);
    lo=max(1,floor((min(a,b)-grid.origin)/grid.step)+1);
    hi=min(size(X),floor((max(a,b)-grid.origin)/grid.step)+1);
    for j=1:size(a,1)
        grid.state(lo(j,1):hi(j,1),lo(j,2):hi(j,2))=0;
    end
end
grid.roads=roads;
end

function on = loopRoadQuery(points,grid)
ix=floor((points-grid.origin)/grid.step)+1;
valid=all(ix>=1 & ix<=size(grid.state),2);
state=-ones(size(points,1),1,'int8');
state(valid)=grid.state(sub2ind(size(grid.state),ix(valid,1),ix(valid,2)));
on=state==1;
uncertain=state==0;
if any(uncertain)
    on(uncertain)=loopOnRoad(points(uncertain,:),grid.roads);
end
end

function [p,h,offset] = loopPose(route,s,offset,shape)
s = mod(s,route.length);
ref = route.lookups(s);
ix = max(1,min(numel(route.s)-1,round(s/route.length*(numel(route.s)-1))+1));
while route.s(ix)>s, ix=ix-1; end
while route.s(ix+1)<s, ix=ix+1; end
f = (s-route.s(ix))/(route.s(ix+1)-route.s(ix));
range = (1-f)*[route.lower(ix,shape) route.upper(ix,shape)] + ...
    f*[route.lower(ix+1,shape) route.upper(ix+1,shape)];
offset = min(range(2),max(range(1),offset));
h = ref(3);
p = ref(1:2)+offset*[-sin(h) cos(h)];
end

function bounds = loopJunction(spec)
a=spec(1).Centers(:,1:2); b=spec(2).Centers(:,1:2);
u=diff(a); v=diff(b);
f=[u(:),-v(:)]\(b(1,:)-a(1,:)).';
c=a(1,:)+f(1)*u;
bounds=[c(1)-spec(2).Width/2 c(1)+spec(2).Width/2 ...
    c(2)-spec(1).Width/2 c(2)+spec(1).Width/2];
end

function inside = loopInJunction(boxes,bounds)
inside = reshape(max(boxes(:,1,:),[],1)>=bounds(1) & min(boxes(:,1,:),[],1)<=bounds(2) & ...
    max(boxes(:,2,:),[],1)>=bounds(3) & min(boxes(:,2,:),[],1)<=bounds(4),[],1);
end

function [target,prepare] = choosePassingOffset(route,station,offset,shape,actors,ego,traffic, ...
    velocity,padded,geometry,clearance,roadGrid)
% Compare passing on both sides using every nearby traffic vehicle.
% The predicted footprints rank the choices. Live footprints gate movement.
lookahead = [0.65 1.5 2.75 4.5 6.5 9 12 15 18];
origin = route.lookups(mod(station(ego),route.length));
otherCenters = reshape(mean(padded(:,1:2,traffic),1),2,[]).';
near = traffic(vecnorm(otherCenters-origin(1:2),2,2)<27);
target = 0;
prepare = false;
if isempty(near), return; end
predicted = zeros(4,2,numel(near),numel(lookahead));
predictedRear = zeros(numel(near),2,numel(lookahead));
predictedAdvance = zeros(numel(near),numel(lookahead));
relativeStation = mod(station(near)-station(ego)+route.length/2,route.length)-route.length/2;
passable = relativeStation>0 & relativeStation<22;
for k=1:numel(near)
    j=near(k);
    for q=1:numel(lookahead)
        advance=velocity(j)*lookahead(q)/3;
        s=station(j)+advance;
        [p,h]=loopPose(route,s,offset(j),shape(j));
        predictedRear(k,:,q)=p;
        predicted(:,:,k,q)=vehicleCorners(p(1),p(2),h,actors(j),clearance/2);
        predictedAdvance(k,q)=relativeStation(k)+advance;
    end
end

goals=unique([-2.7:.45:2.7,0,offset(ego)]);
bestScore=-inf;
bestReach=0;
for goal=goals
    [score,reach]=scorePassingLine(goal,offset(ego),0);
    if score>bestScore
        bestScore=score;
        bestReach=reach;
        target=goal;
    end
end

% A vehicle immediately ahead can block every lane change that starts
% with forward motion. Try a safe lateral setup before advancing again.
if bestReach<4.5 && any(passable)
    for goal=goals
        [~,~,setup]=loopPose(route,station(ego),goal,shape(ego));
        shift=abs(setup-offset(ego));
        if shift<.15, continue; end
        valid=true;
        for fraction=linspace(0,1,ceil(shift/.25)+1)
            step=offset(ego)+fraction*(setup-offset(ego));
            [p,h]=loopPose(route,station(ego),step,shape(ego));
            b=vehicleCorners(p(1),p(2),h,actors(ego),0);
            pBox=vehicleCorners(p(1),p(2),h,actors(ego),clearance/2);
            if ~all(loopRoadQuery(b,roadGrid)) || ...
                    any(arrayfun(@(j) overlaps(pBox,padded(:,:,j)),near))
                valid=false;
                break
            end
        end
        if ~valid, continue; end
        score=scorePassingLine(setup,setup,1.5*shift);
        if score>bestScore
            bestScore=score;
            target=setup;
            prepare=true;
        end
    end
end

    function [score,reach] = scorePassingLine(goal,startOffset,setupCost)
        reach=0;
        cleared=0;
        for q=1:numel(lookahead)
            ds=lookahead(q);
            change=max(-.45*ds,min(.45*ds,goal-startOffset));
            [p,h]=loopPose(route,station(ego)+ds,startOffset+change,shape(ego));
            b=vehicleCorners(p(1),p(2),h,actors(ego),0);
            if ~all(loopRoadQuery(b,roadGrid)), break; end
            pBox=vehicleCorners(p(1),p(2),h,actors(ego),clearance/2);
            close = find(vecnorm(predictedRear(:,:,q)-p,2,2) ...
                <=geometry.radius(ego)+geometry.radius(near)+2*clearance);
            if any(arrayfun(@(j) overlaps(pBox,predicted(:,:,j,q)),close)), break; end
            reach=ds;
            cleared=nnz(passable & ds-geometry.rear(ego) > ...
                predictedAdvance(:,q)+geometry.front(near)+clearance);
        end
        % Favour forward progress and passing completely. Prefer the
        % middle line when candidates offer comparable progress.
        score=reach+1.25*cleared-.08*abs(goal)-.05*abs(goal-offset(ego))-setupCost;
    end
end

function gap = rectangleGap(a,b)
if overlaps(a,b), gap=0; return; end
gap=sqrt(min(closestCornerToEdgeSquared(a,b),closestCornerToEdgeSquared(b,a)));
end

function best = closestCornerToEdgeSquared(corners,box)
best=inf;
for k=1:4
    side=box(mod(k,4)+1,:)-box(k,:);
    relative=corners-box(k,:);
    f=min(1,max(0,(relative*side.')/sum(side.^2)));
    best=min(best,min(sum((relative-f.*side).^2,2)));
end
end

function clear = sweptAmbulanceClear(i,ego,other,p0,p1,h0,h1,actors,padded,clearance)
% Certify the entire interpolated move against the other vehicle(s). The
% padded endpoint boxes enclose the sweep except for a bounded turn error.
if i~=ego, other=other(other==ego); end
clear=true;
if isempty(other), return; end
turn=mod(h1-h0+pi,2*pi)-pi;
actor=actors(i);
radius=hypot(max(actor.RearOverhang,actor.Length-actor.RearOverhang)+clearance/2, ...
    actor.Width/2+clearance/2);
ending=vehicleCorners(p1(1),p1(2),h0+turn,actor,clearance/2);
for j=reshape(other,1,[])
    if overlaps(ending,padded(:,:,j)), clear=false; return; end
end
for j=reshape(other,1,[])
    if ~sweepIntervalClear(p0,p1,h0,turn,actor,padded(:,:,j),clearance/2,radius,3)
        clear=false; return
    end
end
end

function safe = sweepIntervalClear(p0,p1,h,turn,actor,obstacle,pad,radius,depth)
a=vehicleCorners(p0(1),p0(2),h,actor,pad);
b=vehicleCorners(p1(1),p1(2),h+turn,actor,pad);
edges=[diff(a(1:3,:));diff(b(1:3,:));diff(obstacle(1:3,:))];
axes=edges./vecnorm(edges,2,2);
ends=[a;b]*axes.';
other=obstacle*axes.';
% A rotated point can deviate from its endpoint chord by at most r*turn^2/8.
errorBound=radius*turn^2/8+1e-10;
safe=any(max(ends,[],1)+errorBound<min(other,[],1) | ...
    max(other,[],1)+errorBound<min(ends,[],1));
if ~safe && depth>0
    mid=(p0+p1)/2;
    safe=sweepIntervalClear(p0,mid,h,turn/2,actor,obstacle,pad,radius,depth-1) && ...
        sweepIntervalClear(mid,p1,h+turn/2,turn/2,actor,obstacle,pad,radius,depth-1);
end
end

function h = parkedBypassHeading(h,s,finish,routeLength,desired,front)
% Point a long vehicle out of the bend slightly earlier during the pass.
distance=mod(finish-s,routeLength);
blend=max(0,min([1,(17-distance)/5,(distance-3)/4]));
if front>5, h=h+sign(desired)*deg2rad(6)*blend; end
end

function [pNew,sNew,yawNew,oNew,boxNew,cleared,rejection] = nextLoopMove( ...
    i,ego,position,yaw,boxes,padded,actors,approach,junction,green, ...
    route,stations,offset,desired,shape,step,finish,egoStart,initialYaw,egoFinished, ...
    passingParkedEgo,roadGrid,geometry,clearance,prepareOnly)
s=stations(i);
pNew=position(i,:); sNew=s; yawNew=yaw(i); oNew=offset; boxNew=boxes(:,:,i); cleared=false;
rejection="speed limit";
isEgo=i==ego;
other = find(vecnorm(position-position(i,:),2,2)<=geometry.radius+geometry.radius(i)+step+2*clearance);
other(other==i)=[];
lateralRate = 0.25;
if passingParkedEgo || isEgo, lateralRate=0.45; end
lateral = max(-lateralRate*step,min(lateralRate*step,desired-offset));
gaps = mod(stations-s,route.length);
tied = gaps<1e-6;
ahead = (~tied & gaps<20) | (tied & (1:numel(stations)).'<i);
if egoFinished, ahead(ego)=false; end
spacing = geometry.front(i)+geometry.rear+2;
scales=[1 .75 .5 .25 .125 .0625];
if prepareOnly && abs(desired-offset)>.05, scales=[]; end
for scale=scales
    sTry=s+step*scale;
    if isEgo, sTry=min(sTry,finish); end
    inCurve = mod(sTry+geometry.front(i)-route.curveStarts,route.length) ...
        <route.curveLengths+geometry.front(i)+geometry.rear(i);
    if ~isEgo && any(inCurve) && any(ahead & gaps-(sTry-s)<spacing)
        rejection="following through bend";
        continue
    end
    shifts = lateral;
    if abs(lateral)>1e-8, shifts(2)=0; end
    for shift=shifts
        trialS=sTry;
        [p,h,o]=loopPose(route,trialS,offset+shift*scale,shape);
        if isEgo && abs(shift)>1e-8 && trialS<finish-1e-8
            % Forward and lateral progress share one speed budget. Reduce
            % both proportionally instead of dropping the lane change.
            movementScale=scale;
            for correction=1:4
                displacement=norm(p-position(i,:));
                if displacement<=step+1e-6, break; end
                movementScale=movementScale*(step/displacement)*.998;
                trialS=s+step*movementScale;
                [p,h,o]=loopPose(route,trialS,offset+shift*movementScale,shape);
            end
        end
        if passingParkedEgo
            h=parkedBypassHeading(h,sTry,finish,route.length,desired,geometry.front(i));
        end
        if isEgo && trialS>=finish-1e-8
            p=egoStart;
            h=initialYaw;
        end
        if norm(p-position(i,:))>step+1e-6, continue; end
        b=vehicleCorners(p(1),p(2),h,actors(i),0);
        hit=false;
        for j=reshape(other,1,[])
            if overlaps(b,boxes(:,:,j)), hit=true; rejection="actor "+actors(j).ActorID; break; end
        end
        if hit, continue; end
        if ~sweptAmbulanceClear(i,ego,other,position(i,:),p,yaw(i),h,actors,padded,clearance)
            rejection="ambulance clearance";
            continue
        end
        if ~all(loopRoadQuery(b,roadGrid)), rejection="road edge"; continue; end
        approachesJunction = loopInJunction(b,junction);
        alreadyInside=false;
        if approachesJunction
            inJunction = loopInJunction(boxes,junction);
            alreadyInside = inJunction(i);
            if ~alreadyInside
                if ~isEgo && ~green(approach(i)), rejection="red"; continue; end
                if any(inJunction & approach~=approach(i)), rejection="intersection occupied"; continue; end
            end
        end
        pNew=p; sNew=trialS; yawNew=h; oNew=o; boxNew=b;
        rejection="";
        cleared=alreadyInside && ~green(approach(i)) && ~isEgo;
        return
    end
end
% Set up a pass when forward motion is blocked and the side remains clear.
if (passingParkedEgo || isEgo) && abs(lateral)>1e-8
    [p,h,o]=loopPose(route,s,offset+lateral,shape);
    if passingParkedEgo
        h=parkedBypassHeading(h,s,finish,route.length,desired,geometry.front(i));
    end
    b=vehicleCorners(p(1),p(2),h,actors(i),0);
    change=norm(p-position(i,:));
    if change>1e-8 && change<=step+1e-6 && all(loopRoadQuery(b,roadGrid)) && ...
            ~any(arrayfun(@(j) overlaps(b,boxes(:,:,j)),other)) && ...
            sweptAmbulanceClear(i,ego,other,position(i,:),p,yaw(i),h,actors,padded,clearance)
        pNew=p; yawNew=h; oNew=o; boxNew=b; rejection="";
    end
end
end

function [fig,handles,lamps,status] = drawMovingLoop(roads,route,boxes,actors,lights)
fig=figure('Name','Ambulance and circulating traffic','NumberTitle','off');
ax=axes('Parent',fig);
hold(ax,'on');
axis(ax,'equal');
grid(ax,'on');
for k=1:numel(roads)
    b=roads{k};
    patch(ax,b(:,1),b(:,2),[.63 .63 .63],'EdgeColor',[.3 .3 .3]);
end
plot(ax,route.xy(:,1),route.xy(:,2),'b--');
handles=gobjects(1,numel(actors));
for i=1:numel(actors)
    handles(i)=patch(ax,boxes(:,1,i),boxes(:,2,i),actors(i).PlotColor,'EdgeColor','k');
end
lamps=gobjects(1,2);
for i=1:2
    p=lights(i).Position;
    lamps(i)=plot(ax,p(1),p(2),'o','MarkerSize',14,'MarkerEdgeColor','k');
end
xlabel(ax,'X (m)');
ylabel(ax,'Y (m)');
status=title(ax,'Circulating traffic');
end
function [allowed,committed]=trafficSignalGate(position,nextPosition,stopLine,exitLine,isGreen,committed)
% stopLine and exitLine are positions of the actor's rear-axle reference.
allowed=true;
if position>=exitLine, committed=false; return; end
if position>stopLine+1e-6, committed=true; end
if ~committed && nextPosition>=stopLine
    if isGreen, committed=true; else, allowed=false; end
end
end

function testSignalGate()
[ok,commit]=trafficSignalGate(89.9,90.1,90,104,true,false); assert(ok && commit);
[ok,commit]=trafficSignalGate(90.1,90.3,90,104,false,commit); assert(ok && commit);
[ok,commit]=trafficSignalGate(89.9,90.1,90,104,false,false); assert(~ok && ~commit);
[ok,commit]=trafficSignalGate(101,101.2,90,104,false,false); assert(ok && commit);
[ok,commit]=trafficSignalGate(104,104.2,90,104,false,true); assert(ok && ~commit);
fprintf('Traffic-light entry and clearance tests passed.\n');
end

function trafficLightSelfTest()
times=[0 10 13 14 24 27 28];
expected={'green','red';'yellow','red';'red','red';'red','green'; ...
    'red','yellow';'red','red';'green','red'};
for k=1:numel(times)
    [a,b]=signalStates(times(k));
    assert(strcmp(a,expected{k,1}) && strcmp(b,expected{k,2}),'Unexpected light phase.');
end
fprintf('Traffic-light timing test passed at all seven phase boundaries.\n');
end

function result=networkSimulation(show,blockedCrossing)
% Experimental ground-truth network simulation for the saved four-road layout.
% Other road-1 vehicles yield during the first eight seconds; car 9 then
% responds to light 2. The ego follows a costmap path and may stop early.
if nargin<2, blockedCrossing=false; end

folder=fileparts(mfilename('fullpath'));
saved=load(fullfile(folder,'basic_scenario.mat'),'data'); d=saved.data;
a=d.ActorSpecifications; nr=numel(d.RoadSpecifications);
assert(nr==4 && numel(a)>=18 && d.EgoCarId==1 && a(8).ClassID==7 && a(18).ClassID==7, ...
    'This experimental network mode expects the current four-road basic_scenario.mat.');
dt=0.1; speed=3; trafficSpeed=1; sideMoveTime=8; yieldTime=sideMoveTime; h=0.25; margin=0.05;
xp=-50:h:175; yp=-110:h:65; [X,Y]=meshgrid(xp,yp); roadMask=false(size(X));
roadPolys=cell(1,nr);
for k=1:nr
    temp=drivingScenario; r=d.RoadSpecifications(k);
    road(temp,r.Centers,'Lanes',r.Lanes); bounds=roadBoundaries(temp);
    roadPolys{k}=bounds;
    for j=1:numel(bounds)
        roadMask=roadMask|inpolygon(X,Y,bounds{j}(:,1),bounds{j}(:,2));
    end
end
original=reshape([a.Position],3,[]).';
roadOne=d.RoadSpecifications(1); rc=roadOne.Centers;
% Clamp only initial traffic already straddling a straight road edge.
for k=[2:7 14 15]
    my=rc(1,2)+(original(k,1)-rc(1,1))*(rc(2,2)-rc(1,2))/(rc(2,1)-rc(1,1));
    lim=sum(roadOne.Lanes.Width)/2-a(k).Width/2-0.05;
    newY=min(max(original(k,2),my-lim),my+lim);
    if abs(newY-original(k,2))>1e-6
        fprintf('Adjusted actor %d initial Y by %.2f m into the road for this simulation.\n',k,newY-original(k,2));
        original(k,2)=newY;
    end
end
target=original;
for k=[2:7 14 15]
    my=rc(1,2)+(original(k,1)-rc(1,1))*(rc(2,2)-rc(1,2))/(rc(2,1)-rc(1,1));
    side=sign(original(k,2)-my); if side==0, side=1; end
    target(k,2)=my+side*(sum(roadOne.Lanes.Width)/2-a(k).Width/2-margin);
end
% Move the parked car at the far bend toward the outer road edge.
target(13,2)=-95.1;
% Vehicles on the vertical road move toward their nearest road edge.
c2=d.RoadSpecifications(2).Centers;
for k=[10 11 12 16 17]
    cx=c2(1,1)+(original(k,2)-c2(1,2))*(c2(2,1)-c2(1,1))/(c2(2,2)-c2(1,2));
    side=sign(original(k,1)-cx); if side==0, side=1; end
    target(k,1)=cx+side*(sum(d.RoadSpecifications(2).Lanes.Width)/2-a(k).Width/2-margin);
end
% The car at the curve exit moves forward as well as to the outside,
% opening the junction for the ambulance.
target(16,2)=-70.5;
% The crossing car eventually stops at y=14; plan the later return using
% that final position instead of its initial position before crossing.
target(9,2)=14;
free=roadMask;
for k=2:numel(a)
    if a(k).ClassID==7 || k==15, continue; end
    theta=deg2rad(a(k).Yaw);
    lx=cos(theta)*(X-target(k,1))+sin(theta)*(Y-target(k,2));
    ly=-sin(theta)*(X-target(k,1))+cos(theta)*(Y-target(k,2));
    free=free & ~(lx>=-a(k).RearOverhang & lx<=a(k).Length-a(k).RearOverhang & abs(ly)<=a(k).Width/2);
end
ego=a(1); dims=vehicleDimensions(ego.Length,ego.Width,ego.Height, ...
    'RearOverhang',ego.RearOverhang,'FrontOverhang',ego.FrontOverhang,'Wheelbase',ego.Wheelbase);
% First let the vehicle at the bend drive along the actual road surface.
% The ambulance stays still until this movement and the lateral yielding end.
lead=a(15); leadDims=vehicleDimensions(lead.Length,lead.Width,lead.Height, ...
    'RearOverhang',lead.RearOverhang,'FrontOverhang',lead.FrontOverhang,'Wheelbase',lead.Wheelbase);
leadMap=vehicleCostmap(double(flipud(~free)),'CellSize',h, ...
    'MapLocation',[xp(1)-h/2 yp(1)-h/2],'CollisionChecker',inflationCollisionChecker(leadDims,5));
leadPlanner=pathPlannerRRT(leadMap,'MinTurningRadius',3,'ConnectionDistance',10, ...
    'MaxIterations',25000,'GoalBias',0.2);
leadStart=[original(15,1:2),lead.Yaw]; leadGoal=[157 -55 -90];
rngState=rng; restore=onCleanup(@()rng(rngState)); %#ok<NASGU>
rng(4); leadPath=[]; leadDistance=[]; targetYaw=[a.Yaw];
if all(checkFree(leadMap,[leadStart;leadGoal]))
    lp=plan(leadPlanner,leadStart,leadGoal);
    if ~isempty(lp.PathSegments)
        leadDistance=unique([0:0.15:lp.Length,lp.Length]);
        leadPath=interpolate(lp,leadDistance);
        target(15,1:2)=leadPath(end,1:2); targetYaw(15)=leadPath(end,3);
        yieldTime=sideMoveTime+lp.Length/trafficSpeed+1;
    end
end
if isempty(leadPath)
    fprintf('The car at the bend cannot clear it; retaining the parked car.\n');
else
    fprintf('Car at bend plans %.1f m along the road before the ambulance departs.\n',leadDistance(end));
    fprintf('Car at bend planned final pose [%.2f %.2f %.1f].\n',leadPath(end,:));
end
theta=deg2rad(targetYaw(15));
lx=cos(theta)*(X-target(15,1))+sin(theta)*(Y-target(15,2));
ly=-sin(theta)*(X-target(15,1))+cos(theta)*(Y-target(15,2));
free=free & ~(lx>=-lead.RearOverhang & lx<=lead.Length-lead.RearOverhang & abs(ly)<=lead.Width/2);
cc=inflationCollisionChecker(dims,5);
cc.InflationRadius=cc.InflationRadius+0.15;
map=vehicleCostmap(double(flipud(~free)),'CellSize',h, ...
    'MapLocation',[xp(1)-h/2 yp(1)-h/2],'CollisionChecker',cc);
goals=[original(1,1:2) ego.Yaw; 88 -1.15 0; 106 -1.1 0; 123 -1.1 0; 133 -4 -40; 150 -35 -60; ...
    154 -65 -100; 146.5 -83.5 -135; 125.5 -93 -175; 109 -88 150; 99 -55 90; 99 -25 90; ...
    99 -5 90; 98 25 90; 90 46.5 160; 70 51 -175; 30 45 -165; -5 34 -165; ...
    original(1,1:2) ego.Yaw];
planner=pathPlannerRRT(map,'MinTurningRadius',3,'ConnectionDistance',10, ...
    'MaxIterations',15000,'GoalBias',0.2);
rng(4); path=[]; lastGoal=1;
for k=1:size(goals,1)-1
    if ~all(checkFree(map,goals(k:k+1,:)))
        fprintf('Checkpoint %d is not collision-free: [%.1f %.1f %.1f].\n',k+1,goals(k+1,:));
        [gx,gy]=meshgrid(-4:0.5:4,-4:0.5:4); candidates=[goals(k+1,1)+gx(:),goals(k+1,2)+gy(:),repmat(goals(k+1,3),numel(gx),1)];
        valid=checkFree(map,candidates); candidates=candidates(valid,:);
        if ~isempty(candidates), [~,j]=min(sum((candidates(:,1:2)-goals(k+1,1:2)).^2,2)); fprintf('Closest sampled clear pose: [%.1f %.1f %.1f].\n',candidates(j,:)); end
        break
    end
    p=plan(planner,goals(k,:),goals(k+1,:));
    for retry=1:4
        if ~isempty(p.PathSegments), break; end
        p=plan(planner,goals(k,:),goals(k+1,:));
    end
    if isempty(p.PathSegments), fprintf('No route found to checkpoint %d.\n',k+1); break; end
    q=unique([0:0.2:p.Length,p.Length]); pts=interpolate(p,q);
    if ~isempty(path), pts=pts(2:end,:); end
    path=[path;pts]; %#ok<AGROW>
    lastGoal=k+1;
end
assert(size(path,1)>1,'No route was found; the ego vehicle must remain stopped.');
distance=[0;cumsum(hypot(diff(path(:,1)),diff(path(:,2))))];
fprintf('Network path reaches checkpoint %d of %d (%.1f m).\n',lastGoal,size(goals,1),distance(end));
if lastGoal<size(goals,1), fprintf('No route found beyond that point; the ego will stop.\n'); end

fig=[]; shapes=gobjects(1,numel(a)); lights=gobjects(1,2); status=[];
if show
    fig=figure('Name','Ambulance network simulation','NumberTitle','off'); hold on; axis equal; grid on
    for k=1:nr
        for j=1:numel(roadPolys{k})
            b=roadPolys{k}{j}; patch(b(:,1),b(:,2),[0.63 0.63 0.63],'EdgeColor',[0.3 0.3 0.3]);
        end
    end
    plot(path(:,1),path(:,2),'b--','LineWidth',1);
    for k=1:numel(a)
        if a(k).ClassID==7, continue; end
        v=vehicleCorners(original(k,1),original(k,2),deg2rad(a(k).Yaw),a(k),0);
        shapes(k)=patch(v(:,1),v(:,2),a(k).PlotColor,'EdgeColor','k');
    end
    ids=[8 18];
    for k=1:2
        lights(k)=plot(original(ids(k),1),original(ids(k),2),'o','MarkerSize',14,'MarkerEdgeColor','k','LineWidth',1.2);
    end
    xlabel('Scenario X (m)'); ylabel('Scenario Y (m)');
    status=title('Preparing simulation');
end
t=0; travelled=0; crossY=original(9,2); collision=false; leftRoad=false; leadLeftRoad=false; yieldLeftRoad=false; waits=0;
trafficCollision=false; trafficPair=[0 0]; lightAtCrossing='not reached'; blockerLogged=false;
lastIndex=1; n=0; maxTime=yieldTime+distance(end)/speed+50; reached=false;
while t<=maxTime
    if show && ~isgraphics(fig), break; end
    n=n+1; pos=original;
    f=min(t/sideMoveTime,1); pos(:,1:2)=original(:,1:2)+f*(target(:,1:2)-original(:,1:2));
    angles=[a.Yaw];
    if ~isempty(leadPath)
        ld=min(max(t-sideMoveTime,0)*trafficSpeed,leadDistance(end));
        li=find(leadDistance>=ld,1); pos(15,1:2)=leadPath(li,1:2); angles(15)=leadPath(li,3);
    end
    [one,two]=signalStates(t-yieldTime+20); % phase chosen to exercise a red approach
    % Cross traffic follows light 2; stop before the intersection on red/yellow.
    if t>yieldTime+22 && ~blockedCrossing
        if strcmp(two,'green') || crossY>-8.6
            crossY=min(crossY+trafficSpeed*dt,14);
        else
            crossY=min(crossY+trafficSpeed*dt,-8.6);
        end
    end
    pos(9,2)=crossY;
    % Conservative crossing guard: if car 9 could enter the junction during
    % the next five seconds, hold the ego before its front reaches it.
    danger=(crossY<8 && crossY+trafficSpeed*5>-12);
    if t>=yieldTime && travelled<distance(end)
        proposed=min(travelled+speed*dt,distance(end));
        idx=find(distance>=proposed,1); if isempty(idx), idx=numel(distance); end
        nextBox=vehicleCorners(path(idx,1),path(idx,2),deg2rad(path(idx,3)),a(1),0.1);
        blocked=false;
        for k=2:numel(a)
            if a(k).ClassID==7, continue; end
            other=vehicleCorners(pos(k,1),pos(k,2),deg2rad(angles(k)),a(k),0);
            if overlaps(nextBox,other)
                blocked=true;
                if ~blockerLogged, fprintf('Holding for actor %d at ego [%.2f %.2f %.1f]; actor [%.2f %.2f %.1f], map free %d.\n',k,path(idx,1),path(idx,2),path(idx,3),pos(k,1),pos(k,2),angles(k),checkFree(map,path(idx,:))); blockerLogged=true; end
                break
            end
        end
        if blocked || (danger && path(idx,1)>90 && path(lastIndex,1)<98)
            waits=waits+1;
        else
            travelled=proposed; lastIndex=idx;
        end
    end
    pos(1,1:2)=path(lastIndex,1:2); yaw=path(lastIndex,3);
    if strcmp(lightAtCrossing,'not reached') && pos(1,1)>=98
        lightAtCrossing=one;
    end
    ev=vehicleCorners(pos(1,1),pos(1,2),deg2rad(yaw),a(1),0);
    onRoad=false(4,1);
    for k=1:nr
        for j=1:numel(roadPolys{k})
            b=roadPolys{k}{j}; onRoad=onRoad|inpolygon(ev(:,1),ev(:,2),b(:,1),b(:,2));
        end
    end
    if ~all(onRoad), leftRoad=true; break; end
    leadBox=vehicleCorners(pos(15,1),pos(15,2),deg2rad(angles(15)),a(15),0);
    leadOnRoad=false(4,1);
    for k=1:nr
        for j=1:numel(roadPolys{k})
            b=roadPolys{k}{j}; leadOnRoad=leadOnRoad|inpolygon(leadBox(:,1),leadBox(:,2),b(:,1),b(:,2));
        end
    end
    if ~all(leadOnRoad), leadLeftRoad=true; break; end
    for k=setdiff(2:numel(a),[8 15 18])
        bcar=vehicleCorners(pos(k,1),pos(k,2),deg2rad(angles(k)),a(k),0);
        carOnRoad=false(4,1);
        for ri=1:nr
            for j=1:numel(roadPolys{ri})
                b=roadPolys{ri}{j}; carOnRoad=carOnRoad|inpolygon(bcar(:,1),bcar(:,2),b(:,1),b(:,2));
            end
        end
        if ~all(carOnRoad), fprintf('Yielding actor %d leaves the road at %.1f s.\n',k,t); yieldLeftRoad=true; break; end
    end
    if yieldLeftRoad, break; end
    for k=2:numel(a)
        if a(k).ClassID==7, continue; end
        v=vehicleCorners(pos(k,1),pos(k,2),deg2rad(angles(k)),a(k),0);
        if overlaps(ev,v), collision=true; break; end
    end
    if collision, break; end
    % Check all vehicle pairs, including while traffic moves to make space.
    for k=2:numel(a)
        if a(k).ClassID==7, continue; end
        vk=vehicleCorners(pos(k,1),pos(k,2),deg2rad(angles(k)),a(k),0);
        for j=k+1:numel(a)
            if a(j).ClassID==7, continue; end
            vj=vehicleCorners(pos(j,1),pos(j,2),deg2rad(angles(j)),a(j),0);
            if overlaps(vk,vj), trafficCollision=true; trafficPair=[k j]; break; end
        end
        if trafficCollision, break; end
    end
    if trafficCollision, break; end
    if show
        for k=1:numel(a)
            if a(k).ClassID==7, continue; end
            angle=angles(k); if k==1, angle=yaw; end
            v=vehicleCorners(pos(k,1),pos(k,2),deg2rad(angle),a(k),0);
            set(shapes(k),'XData',v(:,1),'YData',v(:,2));
        end
        set(lights(1),'MarkerFaceColor',lightColour(one)); set(lights(2),'MarkerFaceColor',lightColour(two));
        set(status,'String',sprintf('t %.1f s | Light 1 %s | Light 2 %s | ego %.0f%%',t,one,two,100*travelled/distance(end)));
        drawnow limitrate; pause(0.03);
    end
    if travelled>=distance(end), reached=true; break; end
    t=t+dt;
end
result=struct('lastCheckpoint',lastGoal,'checkpointCount',size(goals,1), ...
    'collision',collision,'trafficCollision',trafficCollision,'trafficPair',trafficPair, ...
    'lightAtCrossing',lightAtCrossing,'leftRoad',leftRoad,'leadLeftRoad',leadLeftRoad,'yieldLeftRoad',yieldLeftRoad,'reachedPathEnd',reached, ...
    'completedLoop',reached && lastGoal==size(goals,1), ...
    'startPosition',original(1,1:2),'finalPosition',pos(1,1:2), ...
    'returnError',norm(pos(1,1:2)-original(1,1:2)), ...
    'waitSteps',waits,'time',t,'samples',n);
fprintf('Finished %.1f s: checkpoint %d/%d, collision=%d, road departure=%d, crossing waits=%d.\n', ...
    t,lastGoal,size(goals,1),collision,leftRoad,waits);
if ~result.completedLoop, fprintf('The loop was not completed; the vehicle stopped or the run ended.\n'); end
if show && isgraphics(status)
    if result.completedLoop
        set(status,'String','Loop completed: ambulance returned to its starting position');
    else
        set(status,'String','Simulation stopped before completing the loop');
    end
    drawnow;
end
if collision || trafficCollision || leftRoad || leadLeftRoad || yieldLeftRoad, warning('Sampled verification failed. Do not use this run as a collision-free replay.'); end
end





























