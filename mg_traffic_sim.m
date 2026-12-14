%% MANGALORE TRAFFIC SIMULATION, DAY 1  (SIMULATION ONLY)
% Real Mangalore road network (OpenStreetMap) + continuously generated random
% traffic (IDM car-following, left-hand driving) on a live map. Saves the
% trajectories for the ADAS / V2X layers that come next.
%
% Not modelled yet: traffic lights, right-of-way at junctions (vehicles pass
% through each other at crossings), lane changes, overtaking. Speed limits
% are assumed by road class, not surveyed. Fine for Day 1; the occluded
% intersection experiment on Day 2 is a scripted scenario, not this traffic.
%
% Needs: MATLAB (digraph), Mapping Toolbox (geoaxes). Internet for the OSM
% download (first run) and the basemap.

clear; clc; close all;
seed = 7;  batch = false;
if isappdata(0,'mgBatch'), batch = true;  seed = getappdata(0,'mgSeed'); end   % set by mg_batch
rng(seed);
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end

%% 1. Configuration
bbox  = [12.8594 74.8292 12.8866 74.8568];   % [S W N E] ~3x3 km, Mangalore centre. Adjust if needed.
N     = 400;      % vehicles on the road at any time (150 is too sparse for V2X/ADAS interactions)
dt    = 0.1;      % s
Tend  = 300;      % s of simulated time
logEvery  = 2;    % log every 0.2 s (matches the NITK package)
drawEvery = 3;    % redraw every 0.3 s
carLenW   = 1.5;  % lateral offset to the left of the centreline, m

lat0 = mean(bbox([1 3]));  lon0 = mean(bbox([2 4]));

%% 2. Road network
roadFile = fullfile(outDir,'mangalore_roads.osm');
if ~isfile(roadFile), mg_fetch_osm("roads", bbox, roadFile); end
net = mg_build_network(roadFile, lat0, lon0);
nNode = numel(net.X);

%% 3. Vehicles
% type 1 car, 2 two-wheeler, 3 bus/truck
p      = rand(N,1);
vtype  = 1 + (p > 0.65) + (p > 0.90);
vlen   = [4.2 1.9 9.0];   vlen  = vlen(vtype)';
vfac   = [1.0 1.0 0.7];   vfac  = vfac(vtype)' .* (0.85 + 0.3*rand(N,1));
route  = cell(N,1);       kk = ones(N,1);
s = zeros(N,1);  v = zeros(N,1);

for i = 1:N
    route{i} = newRoute(net, randi(nNode), 400);
    for tries = 1:20                                  % avoid spawning on top of someone
        e1 = route{i}(1);  s(i) = rand * net.len(e1);
        if ~any(arrayfun(@(j) route{j}(kk(j)) == e1 && abs(s(j)-s(i)) < 15, 1:i-1)), break; end
    end
    v(i) = 0.5 * min(net.vmax(e1), 8);
end
ce = arrayfun(@(i) route{i}(kk(i)), (1:N)');

% IDM parameters
aMax = 1.5; bComf = 2.0; Thead = 1.5; s0 = 2.0; bHard = 9.0;

%% 4. Live map
if ~batch
fig = figure('Name','Mangalore traffic (simulation)','Color','k','Position',[80 80 1100 800]);
ax  = geoaxes(fig);  hold(ax,'on');
try, geobasemap(ax,'streets-dark'); catch, geobasemap(ax,'darkwater'); end
[latE,lonE] = deal(nan(3*numel(net.eu),1));
latE(1:3:end) = lat0 + net.Y(net.eu)/110574;  latE(2:3:end) = lat0 + net.Y(net.ev)/110574;
lonE(1:3:end) = lon0 + net.X(net.eu)/(111320*cosd(lat0));  lonE(2:3:end) = lon0 + net.X(net.ev)/(111320*cosd(lat0));
geoplot(ax, latE, lonE, '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.5);
geolimits(ax, bbox([1 3]), bbox([2 4]));
[px,py,~] = vehPose(net, ce, s, carLenW);
hs = geoscatter(ax, lat0 + py/110574, lon0 + px/(111320*cosd(lat0)), 16, v, 'filled');
colormap(ax, turbo);  clim(ax,[0 15]);  cb = colorbar(ax); cb.Color = 'w'; cb.Label.String = 'speed (m/s)';
ttl = title(ax, '', 'Color', 'w');
end

%% 5. Run
nSteps = round(Tend/dt);
nLog   = floor(nSteps/logEvery);
Xlog = zeros(N,nLog,'single'); Ylog = Xlog; Vlog = Xlog; Hlog = Xlog;
tlog = zeros(1,nLog);  iLog = 0;
accel = zeros(N,1);
fprintf('Running %d vehicles for %.0f s...\n', N, Tend);
for step = 1:nSteps
    % --- IDM acceleration (all vehicles read the same state) ---
    ne = zeros(N,1);
    for i = 1:N
        if kk(i) < numel(route{i}), ne(i) = route{i}(kk(i)+1); end
    end
    for i = 1:N
        e = ce(i);
        v0 = vfac(i) * net.vmax(e);
        if ne(i) > 0 && (net.len(e) - s(i)) < 25
            d = net.hdg(ne(i)) - net.hdg(e);
            if abs(atan2(sin(d),cos(d))) > deg2rad(35), v0 = min(v0, 5); end   % slow for the turn
        end
        gap = inf;  vl = v(i);
        same = find(ce == e & s > s(i));
        if ~isempty(same)
            [sl,j] = min(s(same));  lead = same(j);
            gap = sl - s(i) - vlen(lead);  vl = v(lead);
        elseif ne(i) > 0
            nxt = find(ce == ne(i));
            if ~isempty(nxt)
                [sl,j] = min(s(nxt));  lead = nxt(j);
                gap = (net.len(e) - s(i)) + sl - vlen(lead);  vl = v(lead);
            end
        end
        a = aMax * (1 - (v(i)/v0)^4);
        if isfinite(gap)
            sstar = s0 + max(0, v(i)*Thead + v(i)*(v(i)-vl)/(2*sqrt(aMax*bComf)));
            a = a - aMax * (sstar / max(gap,0.1))^2;
        end
        accel(i) = min(aMax, max(-bHard, a));
    end
    % --- advance ---
    v = max(0, v + accel*dt);
    s = s + v*dt;
    for i = 1:N
        while s(i) > net.len(route{i}(kk(i)))
            s(i) = s(i) - net.len(route{i}(kk(i)));
            if kk(i) < numel(route{i})
                kk(i) = kk(i) + 1;
            else                                          % trip finished: new random trip from here
                route{i} = newRoute(net, net.ev(route{i}(kk(i))), 400);
                kk(i) = 1;
            end
        end
        ce(i) = route{i}(kk(i));
    end
    % --- log + draw ---
    if mod(step,logEvery) == 0 && iLog < nLog
        iLog = iLog + 1;
        [px,py,ph] = vehPose(net, ce, s, carLenW);
        Xlog(:,iLog) = px; Ylog(:,iLog) = py; Vlog(:,iLog) = v; Hlog(:,iLog) = ph;
        tlog(iLog) = step*dt;
    end
    if ~batch && mod(step,drawEvery) == 0
        if ~isvalid(hs), break; end
        [px,py] = vehPose(net, ce, s, carLenW);
        set(hs,'LatitudeData',lat0+py/110574,'LongitudeData',lon0+px/(111320*cosd(lat0)),'CData',v);
        ttl.String = sprintf('t = %5.1f s   mean speed %.1f m/s   stopped %d/%d', step*dt, mean(v), sum(v<0.5), N);
        drawnow limitrate;
    end
end

%% 6. Self-check, summary, save
Xlog = Xlog(:,1:iLog); Ylog = Ylog(:,1:iLog); Vlog = Vlog(:,1:iLog); Hlog = Hlog(:,1:iLog); tlog = tlog(1:iLog);
assert(all(isfinite(Xlog),'all') && all(isfinite(Vlog),'all'), 'Non-finite values in the log.');
fprintf('Done. Mean speed %.1f m/s, fraction of vehicle-time stopped %.1f%%\n', mean(Vlog,'all'), 100*mean(Vlog<0.5,'all'));
latlog = lat0 + Ylog/110574;  lonlog = lon0 + Xlog/(111320*cosd(lat0));
save(fullfile(outDir,'mangalore_traffic_log.mat'), 'tlog','Xlog','Ylog','Vlog','Hlog','latlog','lonlog','vtype','vlen','lat0','lon0','bbox');
fprintf('Saved mangalore_traffic_log.mat (%d vehicles x %d samples)\n', N, iLog);

%% Local functions
function e = newRoute(net, startNode, minLen)
% Random destination, shortest travel-time path; returns edge ids.
for tries = 1:50
    dest = randi(numel(net.X));
    if dest == startNode, continue; end
    pth = shortestpath(net.G, startNode, dest);
    if numel(pth) < 3, continue; end
    ed = findedge(net.G, pth(1:end-1), pth(2:end));
    if all(ed > 0) && sum(net.len(ed)) >= minLen, e = ed(:)'; return; end
end
error('Could not build a route; check the road network.');
end

function [x,y,h] = vehPose(net, ce, s, off)
% Position (m) and heading of vehicles; offset to the left of the centreline.
u = net.eu(ce);  w = net.ev(ce);  f = s ./ net.len(ce);
h = net.hdg(ce);
x = net.X(u) + (net.X(w)-net.X(u)).*f - off*sin(h);
y = net.Y(u) + (net.Y(w)-net.Y(u)).*f + off*cos(h);
end