function [scnro, egoVehicle, pathPose] = run_apf()
% Reactive APF at a standard intersection:
% - Fast approach to intersection, slight speed reduction only inside intersection
% - Other vehicles pull over to right road edge & stop; cross traffic stays in lane
% - Light-blue vehicle stops with its front edge at Y = 19.0
% - Smooth obstacle avoidance steering further left (+0.30 m extra clearance)

%% Load scenario
[scnro, egoVehicle] = driving_scenario();

scnro.SampleTime = 0.05;
dt = scnro.SampleTime;

%% Spur- & Kreuzungsdefinition
laneSpec = lanespec(2);
if isscalar(laneSpec.Width)
    laneWidth = laneSpec.Width;
else
    laneWidth = laneSpec.Width(1);
end
halfLane = 0.5 * laneWidth;

% Hauptstraße (y = 20):
% West -> Ost (+X): rechte Spur liegt bei y = 20 - halfLane
% Ost -> West (-X): rechte Spur liegt bei y = 20 + halfLane
mainEastRightY = 20.0 - halfLane;
mainWestRightY = 20.0 + halfLane;

% Querstraße (x = 50) - RECHTSVERKEHR:
% Süd -> Nord (+Y): rechts ist Osten -> x = 50 + halfLane
% Nord -> Süd (-Y): rechts ist Westen -> x = 50 - halfLane
crossNorthRightX = 50.0 + halfLane;
crossSouthRightX = 50.0 - halfLane;

intersectionCenter = [50.0, 20.0];
intersectionHalfBox = 9.0;
stopBeforeIntersectionX = 36.0;
desiredLightBlueFrontY = 19.0; % Vorderkante des hellblauen Autos bei Y = 19.0

% Ziel am Ende der Hauptstraße auf der anderen Seite (rechte Spur)
goalPos = [95.0, mainEastRightY];
goalTol = 0.8;

%% Geschwindigkeiten: zügige Anfahrt, leichte Reduktion nur im Kreuzungsbereich
ambulanceCruiseSpeed       = 6.5;  % [m/s] zügige Anfahrt & Fahrt auf der Straße
ambulanceIntersectionSpeed = 3.8;  % [m/s] leicht reduziertes Tempo nur in der Kreuzung
yieldTriggerDist           = 15.5; % [m] Abstand zum Krankenwagen, ab dem reagiert wird
minCarSpacing              = 6.8;  % [m] Mindestabstand zwischen Fahrzeugen

%% Andere Fahrzeuge initialisieren
actors = scnro.Actors;
otherActors = actors([actors.ActorID] ~= egoVehicle.ActorID);
nOther = numel(otherActors);

otherState = repmat(struct( ...
    'axis', 'X', ...             % 'X' (Hauptstraße) oder 'Y' (Querstraße)
    'dir', [1, 0], ...            % Bewegungsrichtung als Einheitsvektor
    'baseYaw', 0.0, ...           % Grund-Gierwinkel der Fahrspur [deg]
    'rightNorm', [0, -1], ...     % Rechts-Normale [dy, -dx] zur eigenen Fahrtrichtung
    'laneCoord', 18.2, ...        % Spurmitte (Y bei X-Fahrt, X bei Y-Fahrt)
    'edgeOffset', 0.0, ...        % Aktueller Versatz nach rechts an den Straßenrand
    'targetEdgeOffset', 0.0, ...  % Ziel-Versatz nach rechts
    'speed', 1.4, ...             % Aktuelle Geschwindigkeit [m/s]
    'cruiseSpeed', 1.4, ...       % Normale Geschwindigkeit [m/s]
    'isLightBlueCar', false, ...  % Hellblaues Kreuzungsfahrzeug
    'stoppedForAmb', false), nOther, 1);

for i = 1:nOther
    act = otherActors(i);
    pos = act.Position(1:2);
    yaw = act.Yaw;

    isLightBlue = contains(act.Name, 'CrossCarSouth2', 'IgnoreCase', true) || ...
                  (abs(pos(1) - 50.0) < 4.0 && pos(2) >= 10.0 && pos(2) <= 22.0);
    otherState(i).isLightBlueCar = isLightBlue;

    if contains(act.Name, 'Cross', 'IgnoreCase', true) || abs(abs(yaw) - 90) < 25
        otherState(i).axis = 'Y';
        if sin(deg2rad(yaw)) >= 0
            dVec = [0, 1];
            otherState(i).laneCoord = crossNorthRightX;
        else
            dVec = [0, -1];
            otherState(i).laneCoord = crossSouthRightX;
        end
        otherState(i).dir = dVec;
        otherState(i).baseYaw = atan2d(dVec(2), dVec(1));
        otherState(i).rightNorm = [dVec(2), -dVec(1)];
        otherState(i).cruiseSpeed = 1.6;
        otherState(i).speed = 1.6;
        act.Position = [otherState(i).laneCoord, pos(2), 0];
        act.Yaw = otherState(i).baseYaw;
    else
        otherState(i).axis = 'X';
        if cos(deg2rad(yaw)) >= 0
            dVec = [1, 0];
            otherState(i).laneCoord = mainEastRightY;
        else
            dVec = [-1, 0];
            otherState(i).laneCoord = mainWestRightY;
        end
        otherState(i).dir = dVec;
        otherState(i).baseYaw = atan2d(dVec(2), dVec(1));
        otherState(i).rightNorm = [dVec(2), -dVec(1)];
        otherState(i).cruiseSpeed = 1.3;
        otherState(i).speed = 1.3;
        act.Position = [pos(1), otherState(i).laneCoord, 0];
        act.Yaw = otherState(i).baseYaw;
    end
end

fprintf('Loaded %d other vehicles (pull-over active, light-blue front edge Y=%.1f). Goal: [%.1f, %.1f].\n', ...
    nOther, desiredLightBlueFrontY, goalPos(1), goalPos(2));

%% Visualisierung aufbauen
fig = figure('Name', 'Ambulance APF - +30cm Ausweichabstand');
ax = axes('Parent', fig);
plot(scnro, 'Parent', ax);
hold(ax, 'on');

startPos = egoVehicle.Position(1:2);
hStart = plot(ax, startPos(1), startPos(2), 'bo', 'MarkerSize', 9, 'MarkerFaceColor', 'b');
hGoal  = plot(ax, goalPos(1), goalPos(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g', 'LineWidth', 1.8);
hPath  = plot(ax, NaN, NaN, 'b-', 'LineWidth', 2.0);

hLightEgo   = plot(ax, intersectionCenter(1) - 6.5, intersectionCenter(2) - 4.8, 'o', ...
    'MarkerSize', 14, 'LineWidth', 2.0, 'MarkerFaceColor', [0.9 0.1 0.1], 'MarkerEdgeColor', 'k');
hLightCross = plot(ax, intersectionCenter(1) + 6.5, intersectionCenter(2) + 4.8, 'o', ...
    'MarkerSize', 15, 'LineWidth', 2.0, 'MarkerFaceColor', [0.1 0.8 0.1], 'MarkerEdgeColor', 'k');

hBlueLight = plot(ax, startPos(1), startPos(2), 'o', ...
    'MarkerSize', 22, 'LineWidth', 2.0, 'Color', [0.0 0.45 1.0]);

xlabel(ax, 'X [m]');
ylabel(ax, 'Y [m]');
legend(ax, [hPath, hStart, hGoal, hLightEgo, hLightCross, hBlueLight], ...
    {'Ambulance Path', 'Start', 'Goal', 'Light Ego (RED)', 'Light Cross (GREEN)', 'Blue Light'}, ...
    'Location', 'best');
grid(ax, 'on');
axis(ax, [0 100 0 40]);

%% Simulationsschleife
p = startPos;
pathHistory = p;
dirPrev = [1, 0];
steerSide = 0;

stepCount = 0;
maxSteps = 5000;

egoL = egoVehicle.Length;
egoW = egoVehicle.Width;

while advance(scnro) && stepCount < maxSteps && isgraphics(fig) && isgraphics(ax)
    stepCount = stepCount + 1;
    p = egoVehicle.Position(1:2);
    egoYaw = egoVehicle.Yaw;

    % 1. Zielprüfung am Ende der Straße
    if norm(goalPos - p) <= goalTol
        egoVehicle.Position = [goalPos, 0];
        pathHistory(end+1, :) = goalPos; %#ok<AGROW>
        if isvalid(hPath)
            set(hPath, 'XData', pathHistory(:,1), 'YData', pathHistory(:,2));
        end
        title(ax, 'Ambulance APF | Ziel am Ende der Straße erreicht - Simulation beendet');
        fprintf('Goal reached at [%.2f, %.2f]. Stopping simulation.\n', goalPos(1), goalPos(2));
        break;
    end

    % Blaulicht pulsieren lassen
    if isvalid(hBlueLight)
        if mod(stepCount, 4) < 2
            set(hBlueLight, 'XData', p(1), 'YData', p(2), ...
                'MarkerSize', 24, 'Color', [0.0 0.5 1.0], 'LineWidth', 2.5);
        else
            set(hBlueLight, 'XData', p(1), 'YData', p(2), ...
                'MarkerSize', 16, 'Color', [0.4 0.75 1.0], 'LineWidth', 1.2);
        end
    end

    % 2. Andere Fahrzeuge steuern:
    % - Hellblaues Auto hält mit Vorderkante bei Y = 19.0 (ohne seitliches Ausweichen)
    % - Übrige Fahrzeuge fahren weich an den rechten Straßenrand und halten an
    for i = 1:nOther
        act = otherActors(i);
        st = otherState(i);
        curPos = act.Position(1:2);

        tooCloseToOtherCar = false;
        for j = 1:nOther
            if i == j, continue; end
            otherPos = otherActors(j).Position(1:2);
            dCars = obbDistance(curPos, act.Length, act.Width, act.Yaw, ...
                              otherPos, otherActors(j).Length, otherActors(j).Width, otherActors(j).Yaw);
            if dCars < minCarSpacing
                relAhead = dot(otherPos - curPos, st.dir);
                if relAhead > 0
                    tooCloseToOtherCar = true;
                    break;
                end
            end
        end

        rectDistAmb = obbDistance(p, egoL, egoW, egoYaw, curPos, act.Length, act.Width, act.Yaw);
        ambApproaching = (rectDistAmb < yieldTriggerDist) && (p(1) < intersectionCenter(1) + 12.0);

        if st.isLightBlueCar
            halfCarLen = 0.5 * act.Length;
            targetCenterY = desiredLightBlueFrontY - halfCarLen * st.dir(2);
            distToStopLine = (targetCenterY - curPos(2)) * st.dir(2);

            if ambApproaching && distToStopLine <= 0.15
                st.speed = max(st.speed - 12.0 * dt, 0.0);
                if st.speed <= 0.05
                    st.speed = 0.0;
                    st.stoppedForAmb = true;
                end
            elseif ambApproaching && distToStopLine > 0.15 && ~tooCloseToOtherCar
                stepCap = max(0.2, distToStopLine / dt);
                st.speed = min([st.speed + 4.0 * dt, max(st.cruiseSpeed, 2.2), stepCap]);
                st.stoppedForAmb = false;
            elseif ~ambApproaching && ~tooCloseToOtherCar
                st.stoppedForAmb = false;
                st.speed = min(st.speed + 2.2 * dt, st.cruiseSpeed);
            else
                st.speed = 0.0;
            end

            longShift = st.speed * dt * st.dir;
            nextY = curPos(2) + longShift(2);
            if ambApproaching && distToStopLine <= 0.15
                nextY = targetCenterY;
            end
            newPos = [st.laneCoord, nextY];
            newYaw = smoothYawTo(act.Yaw, st.baseYaw, 4.5 * dt);
        else
            % Normales Fahrzeug: weich an den rechten Straßenrand fahren und anhalten
            if ambApproaching
                st.targetEdgeOffset = 0.48 * laneWidth;
                if ~tooCloseToOtherCar
                    st.edgeOffset = min(st.edgeOffset + 0.70 * dt, st.targetEdgeOffset);
                end

                stillPullingOver = (st.edgeOffset < 0.88 * st.targetEdgeOffset) && ~tooCloseToOtherCar;
                if rectDistAmb < 6.0 && ~stillPullingOver
                    st.speed = max(st.speed - 8.5 * dt, 0.0);
                elseif stillPullingOver
                    st.speed = 0.90;
                else
                    st.speed = max(st.speed - 4.5 * dt, 0.0);
                end

                if st.speed <= 0.05 && ~stillPullingOver
                    st.speed = 0.0;
                    st.stoppedForAmb = true;
                end
            else
                st.stoppedForAmb = false;
                st.targetEdgeOffset = 0.0;
                if ~tooCloseToOtherCar
                    st.edgeOffset = max(st.edgeOffset - 0.55 * dt, 0.0);
                    st.speed = min(st.speed + 2.2 * dt, st.cruiseSpeed);
                else
                    st.speed = 0.0;
                end
            end

            longShift = st.speed * dt * st.dir;
            baseNext = curPos + longShift;

            if strcmp(st.axis, 'X')
                rawY = st.laneCoord + st.rightNorm(2) * st.edgeOffset;
                if st.dir(1) >= 0
                    clampedY = min(max(rawY, 20.0 - laneWidth + 0.35 * act.Width), 20.0 - 0.35 * act.Width);
                else
                    clampedY = min(max(rawY, 20.0 + 0.35 * act.Width), 20.0 + laneWidth - 0.35 * act.Width);
                end
                newPos = [baseNext(1), clampedY];
            else
                rawX = st.laneCoord + st.rightNorm(1) * st.edgeOffset;
                if st.dir(2) >= 0
                    clampedX = min(max(rawX, 50.0 + 0.35 * act.Width), 50.0 + laneWidth - 0.35 * act.Width);
                else
                    clampedX = min(max(rawX, 50.0 - laneWidth + 0.35 * act.Width), 50.0 - 0.35 * act.Width);
                end
                newPos = [clampedX, baseNext(2)];
            end

            latDelta = norm(newPos - curPos) > 1e-4;
            if latDelta && st.speed > 0.15
                moveAng = atan2d(newPos(2) - curPos(2), newPos(1) - curPos(1));
                desiredYaw = wrapAngle180(0.55 * moveAng + 0.45 * st.baseYaw);
            else
                desiredYaw = st.baseYaw;
            end
            newYaw = smoothYawTo(act.Yaw, desiredYaw, 4.5 * dt);
        end

        act.Position = [newPos, 0];
        act.Yaw = newYaw;
        otherState(i) = st;
    end

    % 3. Prüfen, ob kreuzende Fahrzeuge noch ungebremst in den Weg fahren
    blockingCrossTraffic = false;
    for i = 1:nOther
        if strcmp(otherState(i).axis, 'Y')
            cPos = otherActors(i).Position(1:2);
            distToInter = norm(cPos - intersectionCenter);
            if distToInter < intersectionHalfBox && ~otherState(i).stoppedForAmb && otherState(i).speed > 0.4
                blockingCrossTraffic = true;
                break;
            end
        end
    end

    beforeIntersection = (p(1) < intersectionCenter(1) - 1.0);
    nearStopLine = (p(1) >= stopBeforeIntersectionX - 3.5) && beforeIntersection;
    inIntersectionZone = abs(p(1) - intersectionCenter(1)) < intersectionHalfBox && ...
                         abs(p(2) - intersectionCenter(2)) < intersectionHalfBox;

    if nearStopLine && blockingCrossTraffic
        canMove = false;
        statusMsg = 'Ampel ROT - Warte bis Querverkehr stoppt';
    else
        canMove = true;
        if inIntersectionZone
            statusMsg = 'Kreuzung - Tempo leicht reduziert, weites Links-Ausweichen';
        elseif beforeIntersection
            statusMsg = 'Ampel ROT - Zügige Anfahrt';
        else
            statusMsg = 'Kreuzung passiert - Zügige Fahrt zum Ziel';
        end
    end

    title(ax, sprintf('Ambulance APF | %s', statusMsg));

    % 4. APF-Kräfte: Ausweichabstand um +0.30 m erhöht
    Fatt = 2.2 * (goalPos - p);
    Frep = [0, 0];
    nearObstacle = false;
    minRectDist = inf;

    influenceDist = 15.3;
    hullSafetyMargin = 1.15; % +0.30 m mehr Abstand als vorher (0.85 + 0.30)

    for i = 1:nOther
        obsAct = otherActors(i);
        obsPos = obsAct.Position(1:2);
        rel = obsPos - p;
        if dot(rel, dirPrev) < -2.0
            continue;
        end

        [rectDist, closestOnObs] = obbDistance(p, egoL, egoW, egoYaw, ...
            obsPos, obsAct.Length, obsAct.Width, obsAct.Yaw);
        minRectDist = min(minRectDist, rectDist);

        if rectDist < influenceDist
            nearObstacle = true;
            awayVec = p - closestOnObs;
            if norm(awayVec) > 1e-6
                awayDir = awayVec / norm(awayVec);
            else
                awayDir = (p - obsPos) / max(norm(p - obsPos), 1e-6);
            end

            if steerSide == 0
                if (obsPos(2) - p(2)) > 2.2
                    steerSide = -1.0;
                else
                    steerSide = 1.0;
                end
            end

            perpDir = [-dirPrev(2), dirPrev(1)];
            avoidDir = 0.25 * awayDir + 0.75 * steerSide * perpDir;
            avoidDir = avoidDir / norm(avoidDir);

            dClear = max(rectDist - hullSafetyMargin + 0.85, 0.55);
            repMag = 36.0 * (1/dClear - 1/(influenceDist + 0.85)) * (1/dClear^1.15);
            repMag = min(max(repMag, 0.0), 130.0);
            Frep = Frep + repMag * avoidDir;
        end
    end

    if ~nearObstacle
        steerSide = 0;
        laneGain = 1.1;
    else
        laneGain = 0.10;
    end
    Flane = [0, -laneGain * (p(2) - mainEastRightY)];

    Ftotal = Fatt + Frep + Flane;

    if inIntersectionZone
        curSpeed = ambulanceIntersectionSpeed;
    else
        curSpeed = ambulanceCruiseSpeed;
    end

    if minRectDist < 1.9
        scaleFactor = max(0.45, minRectDist / 1.9);
        curSpeed = min(curSpeed, ambulanceIntersectionSpeed) * scaleFactor;
    end
    stepSize = curSpeed * dt;

    if canMove && norm(Ftotal) > 1e-8
        dir = Ftotal / norm(Ftotal);
        if nearObstacle
            alpha = 0.62;
        else
            alpha = 0.68;
        end
        dir = alpha * dirPrev + (1 - alpha) * dir;
        dir = dir / norm(dir);
        dirPrev = dir;

        pNew = p + stepSize * dir;
        pNew(1) = min(max(pNew(1), 0.0), goalPos(1));
        pNew(2) = min(max(pNew(2), 20.0 - laneWidth + 0.5 * egoW), 20.0 + 0.65 * laneWidth);

        egoVehicle.Position = [pNew, 0];
        egoVehicle.Yaw = atan2d(dir(2), dir(1));
        p = pNew;
    end

    pathHistory(end+1, :) = p; %#ok<AGROW>
    if isvalid(hPath)
        set(hPath, 'XData', pathHistory(:,1), 'YData', pathHistory(:,2));
    end

    pause(dt);
end

pathPose = [pathHistory, zeros(size(pathHistory,1), 1)];
disp('Simulation finished.');
end

function ang = wrapAngle180(ang)
% Wickelt einen Winkel in Grad auf [-180, 180]
ang = mod(ang + 180, 360) - 180;
end

function yawOut = smoothYawTo(curYaw, targetYaw, maxStepDeg)
% Bewegt curYaw sanft und winkelbegrenzt in Richtung targetYaw
diffDeg = wrapAngle180(targetYaw - curYaw);
stepDeg = max(min(diffDeg, maxStepDeg), -maxStepDeg);
yawOut = wrapAngle180(curYaw + stepDeg);
end

function [dist, closestPt] = obbDistance(posA, lenA, widA, yawDegA, posB, lenB, widB, yawDegB)
% Approximiert den minimalen Randabstand zwischen zwei Fahrzeug-Rechtecken
% mittels Abtastung der Perimeter-Punkte von Rechteck A gegen Rechteck B.
ptsA = sampleRectPerimeter(posA, lenA, widA, yawDegA, 7);

radB = deg2rad(yawDegB);
RB = [cos(radB), -sin(radB); sin(radB), cos(radB)];
halfLB = 0.5 * lenB;
halfWB = 0.5 * widB;

minDist = inf;
closestPt = posB;

for k = 1:size(ptsA, 1)
    pt = ptsA(k, :);
    localPt = (RB' * (pt - posB)')';
    clampedLocal = [min(max(localPt(1), -halfLB), halfLB), ...
                    min(max(localPt(2), -halfWB), halfWB)];
    clampedWorld = posB + (RB * clampedLocal')';
    d = norm(pt - clampedWorld);
    if d < minDist
        minDist = d;
        closestPt = clampedWorld;
    end
end

dist = minDist;
end

function pts = sampleRectPerimeter(center, len, wid, yawDeg, nPerSide)
% Erzeugt Punkte entlang des Umfangs eines orientierten Rechtecks
rad = deg2rad(yawDeg);
R = [cos(rad), -sin(rad); sin(rad), cos(rad)];
hL = 0.5 * len;
hW = 0.5 * wid;

s = linspace(-1, 1, nPerSide)';
front = [repmat(hL, nPerSide, 1), s * hW];
back  = [repmat(-hL, nPerSide, 1), s * hW];
left  = [s * hL, repmat(hW, nPerSide, 1)];
right = [s * hL, repmat(-hW, nPerSide, 1)];

localPts = [front; back; left; right];
pts = (R * localPts')' + center;
end