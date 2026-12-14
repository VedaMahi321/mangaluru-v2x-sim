%% MANGALORE CONFLICT REPLAY IN 3-D SITE VIEWER  (SIMULATION ONLY)
% Picks one conflict from mangalore_traffic_log.mat, where a two-wheeler and another
% vehicle come within 3 m, chosen to DEMONSTRATE the mechanism (V2X warns >= 3 s before
% closest approach while the radar warns <= 1.5 s before or never). It is NOT a typical
% event: the statistics are in mg_batch_fusion2. Replays it on the real Mangaluru map
% with OSM buildings. An info window shows what each method knows at every moment:
%   radar : sees the target only inside 40 m and +/-60 deg; warns with the real gate
%           (range <= 15 m, closing >= 0.5 m/s)
%   V2X   : knows the target within 200 m; warns when the predicted closest approach
%           (constant velocity) is <= 2 m within 5 s
% ILLUSTRATIVE: noise-free positions, V2X link assumed up (no blockage test).
% Reuses the Site Viewer pattern from NITK_V2X_ISAC_SiteViewer_GUI.m
% (set Latitude/Longitude, clearMap, show, link). Needs Communications Toolbox.

clear; clc; close all;
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
X = double(L.Xlog);  Y = double(L.Ylog);  V = double(L.Vlog);  H = double(L.Hlog);
[N,K] = size(X);  dt = L.tlog(2) - L.tlog(1);
lat0 = L.lat0;  lon0 = L.lon0;
fc = 5.9e9;  speed = 1;                       % playback speed multiplier

[iE,iT,kc] = pickEvent(X,Y,V,H,L.vtype,dt);
ks = max(1,kc-40):min(K,kc+10);
fprintf('Replaying vehicle %d (ego two-wheeler) vs vehicle %d, closest approach at t = %.1f s\n', iE, iT, L.tlog(kc));

%% Scene
xy2lat = @(y) lat0 + y/110574;
xy2lon = @(x) lon0 + x/(111320*cosd(lat0));
la = xy2lat(Y(iE,kc));  lo = xy2lon(X(iE,kc));
bbox = [la-0.0025 lo-0.0027 la+0.0025 lo+0.0027];            % ~550 m box around the conflict
osmFile = fullfile(outDir,'event_area.osm');
if ~isfile(osmFile), mg_fetch_osm("buildings", bbox, osmFile, 1); end   % single tile: one valid XML document
try
    viewer = siteviewer('Name','Mangaluru conflict replay (simulation)','Basemap','satellite','Terrain','gmted2010', ...
        'Buildings',osmFile,'Position',[40 70 1120 800]);
catch ME
    warning('Satellite/terrain/buildings failed (%s). Trying without buildings.', ME.message);
    try
        viewer = siteviewer('Name','Mangaluru conflict replay (no buildings)','Basemap','satellite','Terrain','gmted2010','Position',[40 70 1120 800]);
    catch
        viewer = siteviewer('Name','Mangaluru conflict replay (offline)','Basemap','darkwater','Terrain','none');
    end
end

iconDir = fullfile(outDir,'..','NITK_V2X_ISAC_SiteViewer_Package','icons');
icon = @(f) ternary(isfile(fullfile(iconDir,f)), fullfile(iconDir,f), '');
egoIcon = icon('vehicle_03.png');  tgtIcon = icon('vehicle_06.png');  othIcon = icon('vehicle.png');

la1 = xy2lat(Y(iE,ks(1)));  lo1 = xy2lon(X(iE,ks(1)));
egoRx = rxsite('Name','Ego two-wheeler','Latitude',la1,'Longitude',lo1,'AntennaHeight',1.5);
tgtRx = rxsite('Name','Other vehicle','Latitude',la1,'Longitude',lo1,'AntennaHeight',1.5);
tgtTx = txsite('Name','Other vehicle TX','Latitude',la1,'Longitude',lo1,'AntennaHeight',1.5, ...
    'TransmitterFrequency',fc,'TransmitterPower',0.2);
d = hypot(X(:,kc)-X(iE,kc), Y(:,kc)-Y(iE,kc));  d([iE iT]) = inf;
[~,ord] = sort(d);  others = ord(1:min(6,nnz(isfinite(d))));
othRx = cell(numel(others),1);
for q = 1:numel(others)
    othRx{q} = rxsite('Name',sprintf('Vehicle %d',others(q)),'Latitude',la1,'Longitude',lo1,'AntennaHeight',1.5);
end

%% Info window
fig = figure('Name','Replay info','Position',[1180 200 420 420],'Color','w');
axis off;  ht = text(0.02,0.98,'','Units','normalized','VerticalAlignment','top','FontName','Consolas','FontSize',11);
firstR = NaN;  firstV = NaN;

%% Play
for kk = 1:numel(ks)
    k = ks(kk);
    egoRx.Latitude = xy2lat(Y(iE,k));  egoRx.Longitude = xy2lon(X(iE,k));
    tgtRx.Latitude = xy2lat(Y(iT,k));  tgtRx.Longitude = xy2lon(X(iT,k));
    tgtTx.Latitude = xy2lat(Y(iT,k));  tgtTx.Longitude = xy2lon(X(iT,k));
    for q = 1:numel(others)
        othRx{q}.Latitude = xy2lat(Y(others(q),k));  othRx{q}.Longitude = xy2lon(X(others(q),k));
    end

    [radarSees,radarWarn,v2xWarn,r,brg,clo] = warnState(X,Y,V,H,iE,iT,k);
    if radarWarn && isnan(firstR), firstR = k; end
    if v2xWarn   && isnan(firstV), firstV = k; end

    clearMap(viewer);
    ea = showArgs(egoIcon,[34 34]);  ta = showArgs(tgtIcon,[34 34]);  oa = showArgs(othIcon,[26 26]);
    show(egoRx,'Map',viewer,ea{:});
    show(tgtRx,'Map',viewer,ta{:});
    for q = 1:numel(others), show(othRx{q},'Map',viewer,oa{:}); end
    if r <= 200
        col = ternary(v2xWarn, [1.00 0.35 0.20], [0.10 0.65 1.00]);
        link(egoRx, tgtTx, 'freespace', 'Map', viewer, 'SuccessColor', col, 'FailColor', col);
    end
    ht.String = sprintf(['t = %5.1f s   (closest approach at %.1f s)\n\n' ...
        'range            %6.1f m\nbearing          %+6.1f deg\nclosing speed    %+6.1f m/s\n\n' ...
        'radar sees it    %s\nRADAR WARNING    %s\nV2X WARNING      %s\n\n' ...
        'first radar warning  %s\nfirst V2X warning    %s'], ...
        L.tlog(k), L.tlog(kc), r, brg, clo, yn(radarSees), yn(radarWarn), yn(v2xWarn), ...
        leadStr(firstR,kc,dt), leadStr(firstV,kc,dt));
    drawnow;  pause(dt/speed);
end
fprintf('Radar warning lead: %s | V2X warning lead: %s (before closest approach)\n', leadStr(firstR,kc,dt), leadStr(firstV,kc,dt));

%% Local functions
function [radarSees,radarWarn,v2xWarn,r,brg,clo] = warnState(X,Y,V,H,iE,iT,k)
% Noise-free state of the ego-target pair at sample k and what each method would do.
dx = X(iT,k)-X(iE,k);  dy = Y(iT,k)-Y(iE,k);  r = hypot(dx,dy);
c = cos(H(iE,k));  s = sin(H(iE,k));
brg = atan2d(-dx*s + dy*c, dx*c + dy*s);
dv = [V(iT,k)*cos(H(iT,k)) - V(iE,k)*cos(H(iE,k)), V(iT,k)*sin(H(iT,k)) - V(iE,k)*sin(H(iE,k))];
clo = -(dx*dv(1) + dy*dv(2))/max(r,1e-3);
radarSees = r <= 40 && abs(brg) <= 60;
radarWarn = radarSees && r <= 15 && clo >= 0.5;
v2xWarn = false;  vv = dv*dv';
if vv > 1e-3 && r <= 200
    tc = -([dx dy]*dv')/vv;
    v2xWarn = tc > 0 && tc <= 5 && norm([dx dy] + dv*tc) <= 2;
end
end

function [iOut,jOut,kcOut] = pickEvent(X,Y,V,H,vtype,dt)
% Two-wheeler conflict (centres < 3 m after a real approach) where V2X warns >= 3 s before
% closest approach and radar warns <= 1.5 s before (or never). If none, the largest V2X lead found.
bestLead = -inf;  pick = [];
for i = find(vtype(:)' == 2)
    D = hypot(X - X(i,:), Y - Y(i,:));  D(i,:) = inf;
    [dmin,kcAll] = min(D, [], 2);
    for j = find(dmin' <= 3 & kcAll' > 45)
        kc = kcAll(j);
        if D(j,kc-25) < 25 || V(i,kc-25) < 3, continue; end
        kR = NaN;  kV = NaN;
        for k = kc-40:kc
            [~,rw,vw] = warnState(X,Y,V,H,i,j,k);
            if rw && isnan(kR), kR = k; end
            if vw && isnan(kV), kV = k; end
        end
        if isnan(kV), continue; end
        lv = (kc-kV)*dt;  lr = (kc-kR)*dt;
        if lv > bestLead, bestLead = lv;  pick = [i j kc]; end
        if lv >= 3 && (isnan(lr) || lr <= 1.5)
            pick = [i j kc];  bestLead = lv;  break
        end
    end
    if bestLead >= 3 && ~isempty(pick) && (pick(1) == i), break; end
end
assert(~isempty(pick), 'No suitable conflict found in the traffic log; re-run mg_traffic_sim.');
fprintf('Event chosen for demonstration (V2X lead %.1f s); not a typical event.\n', bestLead);
iOut = pick(1);  jOut = pick(2);  kcOut = pick(3);
end

function a = showArgs(iconFile, sz)
a = {'IconSize',sz,'ShowAntennaHeight',false,'ClusterMarkers',false};
if ~isempty(iconFile), a = [{'Icon',iconFile}, a]; end
end

function out = ternary(cond,a,b)
if cond, out = a; else, out = b; end
end

function s = yn(tf)
s = ternary(tf,'YES','no');
end

function s = leadStr(kFirst,kc,dt)
if isnan(kFirst), s = 'none'; else, s = sprintf('%.1f s before', (kc-kFirst)*dt); end
end
