%% MANGALORE CONFLICT REPLAY, CUSTOM 3-D SCENE + MP4  (SIMULATION ONLY)
% Same event as mg_replay_siteviewer.m, drawn in our own 3-D scene (Site Viewer cannot load buildings):
% extruded OpenStreetMap buildings, real road geometry, vehicle boxes, radar field of view, V2X link,
% on-screen warning state and lead times. Writes Mangaluru_conflict_replay_3D.mp4 and a PNG of the
% closest-approach frame. ILLUSTRATIVE: noise-free positions, V2X link assumed up, building heights
% are OSM tags where present and a seeded random 6-14 m otherwise. NOT field data.
% Usage: mg_replay_3d            (full video)      mg_replay_3d(true)   (PNG only, quick check)
function mg_replay_3d(quick)
if nargin < 1, quick = false; end
outDir = fileparts(mfilename('fullpath'));
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
X = double(L.Xlog);  Y = double(L.Ylog);  V = double(L.Vlog);  H = double(L.Hlog);
[~,K] = size(X);  dt = L.tlog(2) - L.tlog(1);  lat0 = L.lat0;  lon0 = L.lon0;
[iE,iT,kc] = mg_pick_event(X,Y,V,H,L.vtype,dt);
ks = max(1,kc-40):min(K,kc+10);

%% Scene geometry from OSM (cached file; refetched if it does not cover this event)
half = 330;                                                        % scene half-size, metres
cx = X(iE,kc);  cy = Y(iE,kc);
bbox = [lat0+(cy-half)/110574, lon0+(cx-half)/(111320*cosd(lat0)), lat0+(cy+half)/110574, lon0+(cx+half)/(111320*cosd(lat0))];
osmFile = fullfile(outDir,'event_area3d.osm');
if ~isfile(osmFile) || ~covers(osmFile, bbox)
    mg_fetch_osm("all", bbox, osmFile, 1);
end
[bld, roads] = readOsm(osmFile, lat0, lon0);
fprintf('Scene: %d buildings, %d road segments\n', numel(bld), numel(roads));

%% Figure
W = 1280; Hh = 720;
fig = figure('Color',[0.04 0.06 0.10],'Position',[50 50 W Hh],'MenuBar','none','ToolBar','none','Resize','off');
ax = axes(fig,'Position',[0 0 1 1],'Color',[0.04 0.06 0.10]);  hold(ax,'on'); axis(ax,'equal'); axis(ax,'off');
set(ax,'Projection','perspective','Clipping','off');
xlim(ax,cx+[-half half]);  ylim(ax,cy+[-half half]);  zlim(ax,[0 80]);
patch(ax,'XData',cx+half*[-2 2 2 -2],'YData',cy+half*[-2 -2 2 2],'ZData',zeros(1,4),'FaceColor',[0.09 0.11 0.15],'EdgeColor','none');
drawRoads(ax, roads);  drawBuildings(ax, bld);
light(ax,'Position',[-0.5 -0.8 1],'Style','infinite','Color',[1 0.96 0.9]);
light(ax,'Position',[0.8 0.4 0.5],'Style','infinite','Color',[0.35 0.45 0.7]);
lighting(ax,'gouraud');  material(ax,'dull');

%% Vehicles
dEv = hypot(X(:,kc)-cx, Y(:,kc)-cy);
show = find(dEv < half*0.95);  show = unique([show(:); iE; iT])';
tr = gobjects(numel(show),1);
for q = 1:numel(show)
    i = show(q);  tr(q) = hgtransform('Parent',ax);
    [len,wid,hgt,col] = vehStyle(L.vtype(i), L.vlen(i), i == iE, i == iT);
    drawVehicle(tr(q), L.vtype(i), len, i == iE, col);
end
iEq = find(show == iE);  iTq = find(show == iT);
trE = hgtransform('Parent',ax);                                    % radar field of view, follows ego
a = linspace(-60,60,41)*pi/180;  fx = [0, 40*cos(a)];  fy = [0, 40*sin(a)];
cone = patch('Parent',trE,'XData',fx,'YData',fy,'ZData',0.15*ones(size(fx)),'FaceColor',[0.1 0.8 0.9],'FaceAlpha',0.16,'EdgeColor',[0.2 0.9 1],'EdgeAlpha',0.5);
trB = hgtransform('Parent',ax);                                    % orange beacon floating over the ego
patch('Parent',trB,'Faces',[1 2 3; 1 3 4; 1 4 5; 1 5 2; 2 3 4; 2 4 5],'Vertices',[0 0 3.8; -0.8 -0.8 5.4; 0.8 -0.8 5.4; 0.8 0.8 5.4; -0.8 0.8 5.4],'FaceColor',[1 0.55 0.1],'EdgeColor','none','FaceLighting','none');
kidsT = findobj(tr(iTq),'-property','FaceAlpha');                  % target turns see-through when the ego is inside it
link = plot3(ax,nan,nan,nan,'-','LineWidth',3,'Color',[0.2 0.8 1]);
ring = plot3(ax,nan,nan,nan,'-','LineWidth',2.5,'Color',[1 0.3 0.2]);

%% Precompute warning state per logged sample
nS = numel(ks);  rS = zeros(1,nS); radSees = false(1,nS); radW = false(1,nS); v2xW = false(1,nS);
for s = 1:nS
    [radSees(s),radW(s),v2xW(s),rS(s)] = mg_warn_state(X,Y,V,H,iE,iT,ks(s));
end
sR = find(radW,1);  sV = find(v2xW,1);  sC = find(ks == kc);
leadR = ternary(isempty(sR), NaN, (sC-sR)*dt);  leadV = ternary(isempty(sV), NaN, (sC-sV)*dt);

%% HUD
hud = axes(fig,'Position',[0 0 1 1],'Visible','off','HitTest','off');  xlim(hud,[0 1]);  ylim(hud,[0 1]);  hold(hud,'on');
fn = 'Segoe UI';
text(hud,0.025,0.94,'Mangaluru conflict replay','Color','w','FontSize',22,'FontWeight','bold','FontName',fn);
text(hud,0.025,0.895,'SIMULATION. Illustrative single event, noise-free positions, V2X link assumed up.','Color',[0.65 0.72 0.82],'FontSize',11,'FontName',fn);
slow = text(hud,0.5,0.94,'','Color',[1 0.78 0.35],'FontSize',16,'FontWeight','bold','FontName',fn,'HorizontalAlignment','center');
chipR = text(hud,0.025,0.80,'','Color','w','FontSize',16,'FontWeight','bold','FontName',fn,'BackgroundColor',[0.2 0.24 0.3],'Margin',8);
chipV = text(hud,0.025,0.73,'','Color','w','FontSize',16,'FontWeight','bold','FontName',fn,'BackgroundColor',[0.2 0.24 0.3],'Margin',8);
info = text(hud,0.025,0.64,'','Color',[0.85 0.9 0.96],'FontSize',13,'FontName',fn,'VerticalAlignment','top');
lead = text(hud,0.975,0.94,sprintf('V2X warns %s before\nRadar warns %s before', leadStr(leadV), leadStr(leadR)), ...
    'Color',[1 0.78 0.35],'FontSize',15,'FontWeight','bold','FontName',fn,'HorizontalAlignment','right','VerticalAlignment','top');
text(hud,0.975,0.06,'Warn rules: radar = real gate (15 m, 0.5 m/s, 40 m / +/-60 deg view). V2X = predicted closest approach <= 2 m within 5 s.', ...
    'Color',[0.55 0.62 0.72],'FontSize',9.5,'FontName',fn,'HorizontalAlignment','right');
patch(hud,[0.025 0.975 0.975 0.025],[0.025 0.025 0.04 0.04],[0.2 0.24 0.3],'EdgeColor','none');            % timeline
prog = patch(hud,[0.025 0.025 0.025 0.025],[0.025 0.025 0.04 0.04],[0.3 0.7 0.95],'EdgeColor','none');
xT = @(s) 0.025 + 0.95*(s-1)/(nS-1);
plot(hud,xT(sC)*[1 1],[0.02 0.045],'w-','LineWidth',2);  text(hud,xT(sC),0.012,'closest approach','Color','w','FontSize',9,'HorizontalAlignment','center','FontName',fn);
if ~isempty(sV), plot(hud,xT(sV)*[1 1],[0.02 0.045],'-','Color',[1 0.5 0.2],'LineWidth',3); end
if ~isempty(sR), plot(hud,xT(sR)*[1 1],[0.02 0.045],'-','Color',[1 0.25 0.25],'LineWidth',3); end

text(hud,0.025,0.10,'orange = ego two-wheeler    blue = conflicting vehicle    cone = radar field of view    arc = V2X link', ...
    'Color',[0.65 0.72 0.82],'FontSize',10.5,'FontName',fn);

%% Frames
sub = 8;  sv = 1;                                                    % playback position per frame, slowed to 0.2x around closest approach
while sv(end) < nS, sv(end+1) = min(nS, sv(end) + (1 - 0.8*exp(-((sv(end)-sC)/5)^2))/sub); end %#ok<AGROW>
nF = numel(sv);  camP = [];  camT = [];  nI = 90 * ~quick;                          % wide opening shot, 3 s
if ~quick
    vw = VideoWriter(fullfile(outDir,'Mangaluru_conflict_replay_3D.mp4'),'MPEG-4');  vw.FrameRate = 30;  vw.Quality = 95;  open(vw);
end
for f = 1:nF+nI
    fi = f - nI;  sF = sv(max(fi,1));  cw = exp(-((sF-sC)/5)^2);  s0 = min(floor(sF),nS-1);  al = sF - s0;  k0 = ks(s0);  k1 = ks(s0+1);
    P = @(i) [X(i,k0)+al*(X(i,k1)-X(i,k0)), Y(i,k0)+al*(Y(i,k1)-Y(i,k0)), H(i,k0)+al*angdiff(H(i,k0),H(i,k1))];
    for q = 1:numel(show), p = P(show(q)); tr(q).Matrix = makehgtform('translate',[p(1) p(2) 0],'zrotate',p(3)); end
    pe = P(iE);  pt = P(iT);  trE.Matrix = makehgtform('translate',[pe(1) pe(2) 0],'zrotate',pe(3));
    trB.Matrix = makehgtform('translate',[pe(1) pe(2) 0]);
    sn = round(sF);  sn = min(max(sn,1),nS);
    r = hypot(pt(1)-pe(1), pt(2)-pe(2));
    set(cone,'FaceAlpha',ternary(radSees(sn),0.22,0.08),'FaceColor',ternary(radW(sn),[1 0.3 0.25],[0.1 0.8 0.9]));
    if r <= 200
        t = linspace(0,1,24);  mx = (pe(1)+pt(1))/2;  my = (pe(2)+pt(2))/2;
        set(link,'XData',pe(1)+t*(pt(1)-pe(1)),'YData',pe(2)+t*(pt(2)-pe(2)),'ZData',2+min(r/6,14)*sin(pi*t), ...
            'Color',ternary(v2xW(sn),[1 0.5 0.2],[0.2 0.8 1]),'LineWidth',ternary(v2xW(sn),5,3));
    else, set(link,'XData',nan,'YData',nan,'ZData',nan);
    end
    set(kidsT,'FaceAlpha',ternary(r < 15,0.18,1));
    th = linspace(0,2*pi,40);  set(ring,'XData',pe(1)+3.5*cos(th),'YData',pe(2)+3.5*sin(th),'ZData',0.3*ones(size(th)));
    set(ring,'Visible',ternary(radW(sn) || v2xW(sn),'on','off'));
    % chase camera: behind and above the ego, aimed between ego and target, smoothed
    ct = 0.6*pe(1:2) + 0.4*pt(1:2);  dist = max(48, 1.1*r + 40) * (1 - 0.4*cw);  az = pe(3) + pi + 0.5*sin(0.5*sF/ (nS/10));
    tgt = [ct 1.5];  pos = [ct(1)+dist*cos(az)*0.8, ct(2)+dist*sin(az)*0.8, (0.62-0.15*cw)*dist+6];
    if f <= nI                                                      % orbit down from a wide aerial view
        w = (f-1)/nI;  w = w*w*(3-2*w);  azW = pe(3) + pi + 2.4*(1-w);
        camP = (1-w)*[cx+430*cos(azW), cy+430*sin(azW), 300] + w*pos;  camT = (1-w)*[cx cy 0] + w*tgt;
    elseif isempty(camP), camP = pos; camT = tgt; else, camP = 0.9*camP + 0.1*pos; camT = 0.9*camT + 0.1*tgt; end
    set(ax,'CameraPosition',camP,'CameraTarget',camT,'CameraUpVector',[0 0 1],'CameraViewAngle',36);
    set(chipR,'String',ternary(any(radW(1:sn)),'  RADAR WARNED  ','  radar: no warning yet  '),'BackgroundColor',ternary(any(radW(1:sn)),[0.8 0.15 0.15],[0.2 0.24 0.3]));
    set(chipV,'String',ternary(any(v2xW(1:sn)),'  V2X WARNED  ','  V2X: no warning yet  '),'BackgroundColor',ternary(any(v2xW(1:sn)),[0.9 0.45 0.1],[0.2 0.24 0.3]));
    set(info,'String',sprintf('t = %.1f s   (closest approach in %+.1f s)\nrange to other vehicle  %.0f m\nradar sees it  %s', ...
        L.tlog(ks(1)) + (sF-1)*dt, (sC-sF)*dt, r, ternary(radSees(sn),'yes','no')));
    set(slow,'String',ternary(cw > 0.35 && fi >= 1,'SLOW MOTION  0.2x',''));
    xp = xT(sF);  set(prog,'XData',[0.025 xp xp 0.025]);
    drawnow limitrate;
    if ~quick, writeVideo(vw, getframe(fig)); end
    if fi >= 1 && abs(sF - sC) < 0.5/sub + 1e-9
        exportgraphics(fig, fullfile(outDir,'Mangaluru_conflict_3D_closest.png'),'Resolution',150);
        if quick, break; end
    end
end
if ~quick, close(vw); end
fprintf('Done. Radar lead %s | V2X lead %s\n', leadStr(leadR), leadStr(leadV));
end

%% Local functions
function d = angdiff(a,b), d = mod(b-a+pi, 2*pi) - pi; end

function out = ternary(c,a,b), if c, out = a; else, out = b; end, end

function s = leadStr(v), if isnan(v), s = 'never'; else, s = sprintf('%.1f s', v); end, end

function ok = covers(osmFile, bbox)
fid = fopen(osmFile);  t = fread(fid,3000,'*char')';  fclose(fid);
tk = regexp(t,'"minlat":([\d.]+),"minlon":([\d.]+),"maxlat":([\d.]+),"maxlon":([\d.]+)','tokens','once');
tk = str2double(tk);  ok = numel(tk) == 4 && tk(1) <= bbox(1) && tk(2) <= bbox(2) && tk(3) >= bbox(3) && tk(4) >= bbox(4);
end

function [bld, roads] = readOsm(file, lat0, lon0)
J = jsondecode(fileread(file));  E = J.elements;
if isstruct(E), E = num2cell(E); end
nid = []; nx = []; ny = [];
for i = 1:numel(E)
    e = E{i};
    if strcmp(e.type,'node'), nid(end+1) = e.id; nx(end+1) = (e.lon-lon0)*111320*cosd(lat0); ny(end+1) = (e.lat-lat0)*110574; end %#ok<AGROW>
end
bld = struct('x',{},'y',{},'h',{});  roads = struct('x',{},'y',{},'w',{});
rng(7);
for i = 1:numel(E)
    e = E{i};
    if ~strcmp(e.type,'way') || ~isfield(e,'tags') || ~isfield(e,'nodes'), continue; end
    [tf,loc] = ismember(e.nodes(:), nid);  if ~all(tf), continue; end
    if isfield(e.tags,'building') && numel(loc) >= 4
        h = 6 + 8*rand;
        if isfield(e.tags,'building_levels'), h = 3.2*str2double(e.tags.building_levels); end
        if isfield(e.tags,'height'), hv = str2double(e.tags.height); if isfinite(hv), h = hv; end, end
        if ~isfinite(h) || h <= 0, h = 8; end
        bld(end+1) = struct('x',nx(loc),'y',ny(loc),'h',h); %#ok<AGROW>
    elseif isfield(e.tags,'highway')
        w = 6;
        switch e.tags.highway
            case {'trunk','primary'}, w = 11;  case 'secondary', w = 9;  case 'tertiary', w = 7.5;
            case {'footway','path','steps','cycleway'}, w = 2;
        end
        roads(end+1) = struct('x',nx(loc),'y',ny(loc),'w',w); %#ok<AGROW>
    end
end
end

function drawRoads(ax, roads)
F = zeros(0,4);  Vt = zeros(0,3);
for r = 1:numel(roads)
    x = roads(r).x(:);  y = roads(r).y(:);  hw = roads(r).w/2;
    for i = 1:numel(x)-1
        d = [x(i+1)-x(i), y(i+1)-y(i)];  n = hypot(d(1),d(2));  if n < 1e-6, continue; end
        nrm = hw*[-d(2) d(1)]/n;  b = size(Vt,1);
        Vt = [Vt; x(i)+nrm(1) y(i)+nrm(2) 0.04; x(i)-nrm(1) y(i)-nrm(2) 0.04; x(i+1)-nrm(1) y(i+1)-nrm(2) 0.04; x(i+1)+nrm(1) y(i+1)+nrm(2) 0.04]; %#ok<AGROW>
        F(end+1,:) = b + (1:4); %#ok<AGROW>
    end
end
patch(ax,'Faces',F,'Vertices',Vt,'FaceColor',[0.17 0.19 0.23],'EdgeColor','none','FaceLighting','none');
end

function drawBuildings(ax, bld)
FW = zeros(0,4);  VW = zeros(0,3);  CW = zeros(0,3);  FR = zeros(0,3);  VR = zeros(0,3);  CR = zeros(0,3);
for b = 1:numel(bld)
    x = bld(b).x(:);  y = bld(b).y(:);  h = bld(b).h;
    if x(1) == x(end) && y(1) == y(end), x(end) = []; y(end) = []; end
    if numel(x) < 3, continue; end
    shade = 0.78 + 0.22*mod(b*37,10)/10;  base = [0.26 0.31 0.42]*shade;
    for i = 1:numel(x)
        j = mod(i,numel(x)) + 1;  v0 = size(VW,1);
        VW = [VW; x(i) y(i) 0; x(j) y(j) 0; x(j) y(j) h; x(i) y(i) h]; %#ok<AGROW>
        FW(end+1,:) = v0 + (1:4); CW(end+1,:) = base; %#ok<AGROW>
    end
    ps = polyshape(x,y);
    if ps.NumRegions == 0, continue; end
    tri = triangulation(ps);  v0 = size(VR,1);
    VR = [VR; tri.Points, h*ones(size(tri.Points,1),1)]; %#ok<AGROW>
    FR = [FR; tri.ConnectivityList + v0]; CR = [CR; repmat(base*1.35,size(tri.ConnectivityList,1),1)]; %#ok<AGROW>
end
patch(ax,'Faces',FW,'Vertices',VW,'FaceVertexCData',CW,'FaceColor','flat','EdgeColor',[0.05 0.07 0.1],'EdgeAlpha',0.5);
patch(ax,'Faces',FR,'Vertices',VR,'FaceVertexCData',min(CR,1),'FaceColor','flat','EdgeColor','none');
end

function [len,wid,hgt,col] = vehStyle(vt, vlen, isEgo, isTgt)
switch vt
    case 2, len = 2.0; wid = 0.8; hgt = 1.4;  col = [0.75 0.78 0.85];
    case 3, len = vlen; wid = 2.5; hgt = 3.2; col = [0.2 0.65 0.6];
    otherwise, len = 4.3; wid = 1.8; hgt = 1.5; col = [0.62 0.68 0.78];
end
if isEgo, col = [1 0.55 0.1]; len = 2.4; wid = 1.0; hgt = 1.6; end
if isTgt, col = [0.2 0.55 1]; end
end

function drawVehicle(p, vt, len, isEgo, col)
dk = [0.05 0.05 0.06];  glass = [0.07 0.09 0.13];
addBox(p,-len/2-0.3,len/2+0.3,-0.9-0.2,0.9+0.2,0.06,0.07,[0.02 0.03 0.05]);                    % contact shadow
if isEgo || vt == 2                                                                              % two-wheeler + rider
    if isEgo, rid = [0.85 0.88 0.95];  hel = [1 0.55 0.1]; else, rid = [0.45 0.5 0.58]; hel = [0.85 0.85 0.9]; end
    addWheel(p,-0.72,0,0.33,0.14,dk);  addWheel(p,0.72,0,0.33,0.14,dk);
    addBox(p,-0.6,0.6,-0.1,0.1,0.35,0.65,[0.12 0.12 0.14]);
    addBox(p,-0.1,0.4,-0.17,0.17,0.65,0.92,col);                                                 % tank
    addBox(p,0.62,0.7,-0.06,0.06,0.4,1.05,[0.5 0.5 0.55]);                                       % fork
    addBox(p,0.55,0.65,-0.36,0.36,1.04,1.1,dk);                                                  % bars
    addBox(p,0.68,0.74,-0.08,0.08,0.78,0.92,[1 0.95 0.7]);                                       % headlight
    addBox(p,-0.5,-0.05,-0.2,0.2,0.75,1.4,rid);                                                  % torso
    addBox(p,-0.1,0.4,-0.2,0.2,0.62,0.85,rid);                                                   % legs
    addSphere(p,-0.15,0,1.6,0.21,hel);
elseif vt == 3                                                                                   % bus / truck
    addBox(p,-len/2,len/2,-1.25,1.25,0.4,3.2,col);
    addBox(p,-len/2+0.8,len/2-0.8,-1.255,1.255,1.8,2.7,glass);
    addBox(p,len/2-0.005,len/2+0.02,-1.1,1.1,1.7,2.8,glass);
    addBox(p,len/2-0.005,len/2+0.02,-1.0,-0.6,0.6,0.8,[1 0.95 0.7]);  addBox(p,len/2-0.005,len/2+0.02,0.6,1.0,0.6,0.8,[1 0.95 0.7]);
    addBox(p,-len/2-0.02,-len/2+0.005,-1.0,1.0,0.6,0.8,[0.9 0.1 0.1]);
    for xw = [-0.33 0.33]*len, for yw = [-1.1 1.1], addWheel(p,xw,yw,0.5,0.3,dk); end, end
else                                                                                             % car
    addBox(p,-len/2,len/2,-0.9,0.9,0.3,0.85,col);
    addFrustum(p,-1.3,0.9,-1.0,0.55,1.7,1.5,0.85,1.45,glass);
    addBox(p,-1.0,0.55,-0.72,0.72,1.45,1.5,col);                                                 % roof
    addBox(p,len/2-0.05,len/2+0.02,-0.8,-0.5,0.55,0.7,[1 0.95 0.7]);  addBox(p,len/2-0.05,len/2+0.02,0.5,0.8,0.55,0.7,[1 0.95 0.7]);
    addBox(p,-len/2-0.02,-len/2+0.05,-0.8,-0.5,0.55,0.7,[0.9 0.1 0.1]);  addBox(p,-len/2-0.02,-len/2+0.05,0.5,0.8,0.55,0.7,[0.9 0.1 0.1]);
    for xw = [-1.35 1.35], for yw = [-0.8 0.8], addWheel(p,xw,yw,0.32,0.22,dk); end, end
end
end

function addBox(p,x0,x1,y0,y1,z0,z1,col)
v = [x0 y0 z0; x1 y0 z0; x1 y1 z0; x0 y1 z0; x0 y0 z1; x1 y0 z1; x1 y1 z1; x0 y1 z1];
f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Parent',p,'Faces',f,'Vertices',v,'FaceColor',col,'EdgeColor','none','FaceLighting','flat');
end

function addFrustum(p,xb0,xb1,xt0,xt1,wb,wt,z0,z1,col)
v = [xb0 -wb/2 z0; xb1 -wb/2 z0; xb1 wb/2 z0; xb0 wb/2 z0; xt0 -wt/2 z1; xt1 -wt/2 z1; xt1 wt/2 z1; xt0 wt/2 z1];
f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Parent',p,'Faces',f,'Vertices',v,'FaceColor',col,'EdgeColor','none','FaceLighting','flat');
end

function addWheel(p,x,y,r,w,col)                                                                 % axis along y
[cx,cy,cz] = cylinder(r,14);
surf('Parent',p,'XData',x+cx,'YData',y+(cz-0.5)*w,'ZData',r+cy,'FaceColor',col,'EdgeColor','none','FaceLighting','gouraud');
th = linspace(0,2*pi,14);
for sgn = [-0.5 0.5], patch('Parent',p,'XData',x+r*cos(th),'YData',(y+sgn*w)*ones(size(th)),'ZData',r+r*sin(th),'FaceColor',col*1.6,'EdgeColor','none'); end
end

function addSphere(p,x,y,z,r,col)
[sx,sy,sz] = sphere(10);
surf('Parent',p,'XData',x+r*sx,'YData',y+r*sy,'ZData',z+r*sz,'FaceColor',col,'EdgeColor','none','FaceLighting','gouraud');
end
