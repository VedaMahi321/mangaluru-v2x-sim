%% MANGALORE RADAR + V2X FUSION v2  (SIMULATION ONLY)
% Improves mg_fusion_layer on its two stated weaknesses.
%
% 1. Weighted blend. The bias between a V2X report and the radar position of the
%    same vehicle is tracked per (ego, target) pair by a small Kalman filter: the bias
%    drifts slowly (AR(1), same correlation time as the GNSS error), the radar
%    measurement noise is anisotropic (range sigR, cross-range = range * azimuth
%    error). The filter gain IS the inverse-variance blend: with poor GNSS it leans
%    on the radar, with good GNSS it leans on V2X, so it never throws away the
%    better source. The corrected report is  V2X relative position - estimated bias.
% 2. Ego-level bias. Each ego's own GNSS error is common to every report it
%    receives. Every NEW radar-visible neighbour gives one (noisy) measurement of it
%    (the neighbour's own error is treated as measurement noise), tracked by a
%    per-ego filter. Reports the radar never saw are corrected with it, removing the
%    ego's half of the error. Switch off with useEgo = false (or mg_batch_fusion2).
% For each report the lowest-variance option is used: pair-level, ego-level or raw.
%
% Shortcuts (state them when quoting results): association is a position gate only
% (no vehicle IDs); ego heading is exact; each neighbour counts once for the ego
% filter (re-using the same neighbour would double-count its error); GNSS errors are
% independent between vehicles (no common-mode cancellation).
% ASSUMED values are marked. Needs mangalore_traffic_log.mat and mangalore_roads.osm.

clear; clc; close all;
seed = 41;  sigG = 1;  batch = false;  equipFrac = 1;  useEgo = true;
if isappdata(0,'mgBatch')                                    % set by mg_batch_fusion2
    batch = true;  seed = getappdata(0,'mgSeed') + 300;  sigG = getappdata(0,'mgSigG');
    if isappdata(0,'mgEquip'),  equipFrac = getappdata(0,'mgEquip'); end
    if isappdata(0,'mgUseEgo'), useEgo = logical(getappdata(0,'mgUseEgo')); end
end
rng(seed);
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
Xlog = double(L.Xlog); Ylog = double(L.Ylog); Vlog = double(L.Vlog); Hlog = double(L.Hlog);
[N,K] = size(Xlog);  dt = L.tlog(2) - L.tlog(1);
bg = mg_load_buildings(fullfile(outDir,'mangalore_roads.osm'), L.bbox, L.lat0, L.lon0, 2);

% --- radar (same as mg_fusion_layer) ---
rMax = 40; halfFov = 60; occDeg = 3; pdNear = 0.9; pdFarMin = 0.5;
sigR = 0.2; sigVc = 0.3; gateR = 15; gateV = 0.5;
sigAz = hypot(5.35, 3.42);                                    % REAL deg, radar-camera residual rms (upper bound)
% --- V2X link (ASSUMED) ---
P.f = 5.9e9; P.Pt = 23; P.G = 3; P.noise = -174 + 10*log10(10e6) + 9;
P.nlosBase = 15; P.nlosPerM = 0.5; P.nlosMax = 45;
P.snr50 = 4; P.slope = 1.2;
P.mode = 'logistic';                                          % or 'awgn' / 'fade': 802.11p link-level table (mg_wlan_per.m)
if isappdata(0,'mgPerMode'), P.mode = getappdata(0,'mgPerMode'); end
P.floor = endsWith(P.mode,'_floor');                           % '<mode>_floor': also apply TiHAN measured PER(distance) as a minimum
P.mode = erase(P.mode,'_floor');
if startsWith(P.mode,'cv2x'), P.tab = load(fullfile(outDir,'mg_cv2x_per.mat'));       % LTE-V2X PSSCH link table (mg_cv2x_per.m)
elseif ~strcmp(P.mode,'logistic'), P.tab = load(fullfile(outDir,'mg_wlan_per.mat')); end
if P.floor, P.fl = load(fullfile(outDir,'mg_tihan_per.mat')); end
P.msgEvery = 1;                                               % V2X message every msgEvery-th log sample (0.2 s each); sweep hook
if isappdata(0,'mgSweep')                                     % set by mg_batch_sweep: Pt (dBm), blk (blockage-loss scale), msgEvery
    Sw = getappdata(0,'mgSweep');
    if isfield(Sw,'Pt'), P.Pt = Sw.Pt; end
    if isfield(Sw,'blk'), P.nlosBase = P.nlosBase*Sw.blk; P.nlosPerM = P.nlosPerM*Sw.blk; P.nlosMax = P.nlosMax*Sw.blk; end
    if isfield(Sw,'msgEvery'), P.msgEvery = Sw.msgEvery; end
end
Rv2x = 200;  sigVm = 0.3;
% --- MAC layer: half-duplex + resource collisions (ASSUMED, approximates LTE-V2X mode 4 / SPS; see MAC notes below) ---
% Off by default so earlier results reproduce. Switch on with setappdata(0,'mgMac',true).
% Model: every equipped vehicle holds one (subframe, subchannel) resource of a Ns x Nc grid; Ns = message period in ms
% (dt*msgEvery s). It keeps the resource for RC = 5..15 periods, then reselects at random among the 20% lowest-energy
% resources it senses (neighbours heard above Psen). A message is lost if (a) receiver transmits in the same subframe
% (half-duplex, probability 1/Ns, same as Gonzalez-Martin 2019 eq. 7), or (b) another equipped vehicle holds the same
% subframe+subchannel and the SINR table (not the SNR table) gives the loss. Not modelled: PSCCH overhead, partial
% subchannel overlap, sensing window dynamics (the current occupancy is used), SPS keep-probability, packet-size
% variation, inter-channel leakage, sensing gaps while transmitting. The measured TiHAN floor already contains real
% collisions, so do NOT combine MAC with the *_floor modes (double counting).
P.mac = isappdata(0,'mgMac') && logical(getappdata(0,'mgMac'));
P.Nc = 5;  P.Ns = max(2, round(1000*dt*P.msgEvery));  P.Psen = -90.5;  P.senseR = 500;  P.topFrac = 0.2;
P.senseBldg = ~isappdata(0,'mgMacNoBldg');  P.blind = isappdata(0,'mgMacBlind') && logical(getappdata(0,'mgMacBlind'));
if isappdata(0,'mgMacNc'), P.Nc = getappdata(0,'mgMacNc'); end   % load sweep: fewer subchannels = same load as a denser city
if P.mac
    assert(~P.floor, 'MAC model and the measured floor both include collisions: use a mode without _floor.');
    assert(startsWith(P.mode,'cv2x'), 'MAC model needs the C-V2X (SINR) link table.');
end
binE = [0 25 50 100 150 200.001];  lk = zeros(4,numel(binE)-1);   % rows: ok, half-duplex, collision, noise/propagation
tWarn = 5;  dList = [1 2 3 4 6 8];  nd = numel(dList);
tauG = 60;  sigW = 0.5;
aG = exp(-dt/tauG);  gx = zeros(N,K);  gy = zeros(N,K);
gx(:,1) = sigG*randn(N,1);  gy(:,1) = sigG*randn(N,1);
for kk = 2:K
    gx(:,kk) = aG*gx(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
    gy(:,kk) = aG*gy(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
end
egos = find(L.vtype(:)' == 2);  E = numel(egos);
assert(E > 0, 'No two-wheelers in the traffic log.');
equip = rand(N,1) < equipFrac;  equip(egos) = true;
% Density sweep: mgPhantom = m adds round(m*N) background V2X transmitters (density x(1+m)). Each copies a real vehicle's
% trajectory shifted by a fixed random offset (+/-400 m, clamped to the map). They hold resources, are sensed and interfere,
% but are never ego vehicles, targets or warning candidates. ASSUMED: they ignore the road network and can sit inside buildings.
NP = 0;  Xph = zeros(0,K);  Yph = zeros(0,K);
if isappdata(0,'mgPhantom') && getappdata(0,'mgPhantom') > 0
    NP = round(getappdata(0,'mgPhantom')*N);  src = randi(N,NP,1);
    Xph = min(max(Xlog(src,:) + 800*(rand(NP,1)-0.5), min(Xlog(:))), max(Xlog(:)));
    Yph = min(max(Ylog(src,:) + 800*(rand(NP,1)-0.5), min(Ylog(:))), max(Ylog(:)));
end
equipA = [equip; true(NP,1)];
if P.mac
    slot = randi(P.Ns,N+NP,1);  chn = randi(P.Nc,N+NP,1);  rcnt = zeros(N+NP,1);
    [slot,chn,rcnt] = macUpdate(slot,chn,rcnt,equipA,[Xlog(:,1);Xph(:,1)],[Ylog(:,1);Yph(:,1)],P,bg,dt);
    rcnt = 15*rand(N+NP,1);                                     % desynchronise reselection times
else
    slot = zeros(N,1);  chn = slot;  rcnt = slot;
end
gateAssoc = 8;                    % m, max |V2X relative - radar relative| to accept an association
Pinf = 2*sigG^2;                  % variance of the relative GNSS error of a pair (per axis), known to the system
dConf = 3;  W = 40;

fprintf('%d ego two-wheelers, %d vehicles, %d samples, GNSS %.1f m, penetration %.0f%%, ego-level bias %s\n', ...
    E, N, K, sigG, 100*equipFrac, string(useEgo));

act = zeros(N,E);  k0 = zeros(N,E);  fR = nan(N,E);  fV = nan(N,E,nd);  fF = nan(N,E,nd);
% pair bias filter state
bx = zeros(N,E);  by = zeros(N,E);  Pxx = zeros(N,E);  Pxy = zeros(N,E);  Pyy = zeros(N,E);  kb = zeros(N,E);
% ego bias filter state (per axis)
ex = zeros(1,E);  ey = zeros(1,E);  Pex = sigG^2*ones(1,E);  Pey = Pex;  kE = ones(1,E);  nEgo = zeros(1,E);

evs = {};  faR = 0;  faV = zeros(1,nd);  faF = zeros(1,nd);  faC = zeros(1,nd);
sse = zeros(2,4);  cnt = zeros(1,4);   % raw/fused position error by class: 1 radar-visible, 2 pair-corrected, 3 ego-corrected, 4 raw
for k = 1:K
    Xa = [Xlog(:,k); Xph(:,k)];  Ya = [Ylog(:,k); Yph(:,k)];
    if P.mac, [slot,chn,rcnt] = macUpdate(slot,chn,rcnt,equipA,Xa,Ya,P,bg,dt); end
    kw = k:min(K,k+W);
    vx = Vlog(:,k).*cos(Hlog(:,k));  vy = Vlog(:,k).*sin(Hlog(:,k));
    for ie = 1:E
        i  = egos(ie);
        dx = Xlog(:,k) - Xlog(i,k);  dy = Ylog(:,k) - Ylog(i,k);  r = hypot(dx,dy);
        cand = find(r > 0.5 & r <= Rv2x);
        if isempty(cand), continue; end
        nc = numel(cand);  rc = r(cand);
        c = cos(Hlog(i,k));  s = sin(Hlog(i,k));
        brg = atan2d(-dx(cand)*s + dy(cand)*c, dx(cand)*c + dy(cand)*s);
        clo = -((vx(cand)-vx(i)).*dx(cand) + (vy(cand)-vy(i)).*dy(cand)) ./ rc;

        [md,ia] = min(hypot(Xlog(cand,kw)-Xlog(i,kw), Ylog(cand,kw)-Ylog(i,kw)), [], 2);
        conf = md <= dConf & rc >= 8 & clo >= 0.5;

        % radar
        inFov = rc <= rMax & abs(brg) <= halfFov;
        hidden = false(nc,1);  idx = find(inFov);
        if numel(idx) > 1
            b = brg(idx);  rr = rc(idx);
            hidden(idx) = any(abs(b-b') < occDeg & rr' < rr, 2);
        end
        pd  = max(pdFarMin, pdNear - (pdNear-pdFarMin)*max(0, rc-20)/20);
        det = inFov & ~hidden & rand(nc,1) < pd;
        rMq = rc + sigR*randn(nc,1);  aMq = brg + sigAz*randn(nc,1);  cMq = clo + sigVc*randn(nc,1);
        wR  = det & rMq <= gateR & cMq >= gateV;

        % V2X, raw and fused
        dc = inf(nc,1);  dcF = inf(nc,1);
        pim = [Xlog(i,k)+gx(i,k) Ylog(i,k)+gy(i,k)] + sigW*randn(1,2);
        for q = 1:nc
            j = cand(q);
            if ~equip(j), continue; end
            pen = bldPenetration(bg, Xlog(i,k), Ylog(i,k), Xlog(j,k), Ylog(j,k));
            if mod(k-1,P.msgEvery) ~= 0, continue; end
            [okRx, code] = v2xRx(rc(q), pen, P, i, j, Xa, Ya, bg, slot, chn, equipA);
            ib = find(rc(q) < binE(2:end), 1);  lk(code+1,ib) = lk(code+1,ib) + 1;
            if ~okRx, continue; end
            dr = [Xlog(j,k)+gx(j,k) Ylog(j,k)+gy(j,k)] + sigW*randn(1,2) - pim;

            % predicted pair bias (decays toward zero while the pair is unobserved)
            if kb(j,ie) > 0
                f = aG^(k - kb(j,ie));
                bp = f*[bx(j,ie) by(j,ie)];
                Pp = f^2*[Pxx(j,ie) Pxy(j,ie); Pxy(j,ie) Pyy(j,ie)] + (1-f^2)*Pinf*eye(2);
            else
                bp = [0 0];  Pp = Pinf*eye(2);
            end
            drF = dr;  cls = 4;

            if det(q)
                fw = rMq(q)*cosd(aMq(q));  lf = rMq(q)*sind(aMq(q));
                drR = [fw*c - lf*s, fw*s + lf*c];                      % radar relative position, world frame
                if norm(dr - drR) <= gateAssoc
                    th  = Hlog(i,k) + deg2rad(aMq(q));                 % radar line-of-sight direction, world frame
                    Rot = [cos(th) -sin(th); sin(th) cos(th)];
                    Rm  = Rot*diag([sigR^2, (rMq(q)*deg2rad(sigAz))^2])*Rot' + 2*sigW^2*eye(2);
                    z   = (dr - drR)';                                 % = pair bias + noise
                    Kg  = Pp/(Pp + Rm);
                    bn  = bp' + Kg*(z - bp');
                    Pn  = (eye(2) - Kg)*Pp;
                    isNew = kb(j,ie) == 0 || (k - kb(j,ie))*dt > tauG;
                    bx(j,ie) = bn(1);  by(j,ie) = bn(2);  Pxx(j,ie) = Pn(1,1);  Pxy(j,ie) = Pn(1,2);  Pyy(j,ie) = Pn(2,2);  kb(j,ie) = k;
                    if useEgo && isNew                                  % one measurement of the ego's own error per new neighbour
                        fe = aG^(k - kE(ie));
                        ee = fe*[ex(ie) ey(ie)];  Pe = fe^2*[Pex(ie) Pey(ie)] + (1-fe^2)*sigG^2;
                        m  = -z';  Rme = sigG^2 + [Rm(1,1) Rm(2,2)];
                        Ke = Pe./(Pe + Rme);
                        ee = ee + Ke.*(m - ee);  Pe = (1 - Ke).*Pe;
                        ex(ie) = ee(1);  ey(ie) = ee(2);  Pex(ie) = Pe(1);  Pey(ie) = Pe(2);  kE(ie) = k;  nEgo(ie) = nEgo(ie) + 1;
                    end
                    drF = dr - bn';  cls = 1;
                end
            end
            if cls ~= 1                                                % radar did not help this report: best of pair / ego / raw
                vPair = trace(Pp)/2;
                vEgo = Inf;
                if useEgo && nEgo(ie) > 0
                    fe = aG^(k - kE(ie));
                    ee = fe*[ex(ie) ey(ie)];  Pe = fe^2*[Pex(ie) Pey(ie)] + (1-fe^2)*sigG^2;
                    vEgo = sigG^2 + mean(Pe);
                end
                if kb(j,ie) > 0 && vPair < vEgo && vPair < Pinf
                    drF = dr - bp;  cls = 2;
                elseif vEgo < Pinf
                    drF = dr + ee;  cls = 3;
                end
            end
            tr = [dx(j) dy(j)];
            sse(1,cls) = sse(1,cls) + norm(dr-tr)^2;  sse(2,cls) = sse(2,cls) + norm(drF-tr)^2;  cnt(cls) = cnt(cls) + 1;
            dv = [vx(j)-vx(i) vy(j)-vy(i)] + sigVm*randn(1,2);
            vv = dv*dv';
            if vv < 1e-3, continue; end
            dc(q)  = cpaDist(dr,  dv, vv, tWarn);
            dcF(q) = cpaDist(drF, dv, vv, tWarn);
        end
        wV = dc <= dList;  wF = dcF <= dList;

        if ~any(conf)
            faR = faR + any(wR);  faV = faV + any(wV,1);  faF = faF + any(wF,1);  faC = faC + any(wR | wF, 1);
        end

        for q = find(conf & act(cand,ie) == 0)'
            j = cand(q);  act(j,ie) = k + ia(q) - 1;  k0(j,ie) = k;  fR(j,ie) = NaN;  fV(j,ie,:) = NaN;  fF(j,ie,:) = NaN;
        end
        for q = find(act(cand,ie) > 0)'
            j = cand(q);
            if wR(q) && isnan(fR(j,ie)), fR(j,ie) = k; end
            fv = reshape(fV(j,ie,:),1,[]);  fv(wV(q,:) & isnan(fv)) = k;  fV(j,ie,:) = fv;
            ff = reshape(fF(j,ie,:),1,[]);  ff(wF(q,:) & isnan(ff)) = k;  fF(j,ie,:) = ff;
        end
        for j = find(act(:,ie) > 0 & act(:,ie) <= k)'
            evs{end+1,1} = [i j k0(j,ie) act(j,ie) fR(j,ie) reshape(fV(j,ie,:),1,[]) reshape(fF(j,ie,:),1,[])]; %#ok<AGROW>
            act(j,ie) = 0;
        end
    end
end

%% Results
ev = vertcat(evs{:});
assert(~isempty(ev), 'No conflict events found: re-run mg_traffic_sim with a larger N.');
nEv = size(ev,1);  hours = E*K*dt/3600;
lead = @(rows,f) (ev(rows,4) - f) * dt;
wr = ~isnan(ev(:,5));
fprintf('\nTrue conflict events: %d (%d ego vehicles, %.2f ego-hours)\n', nEv, E, hours);
fprintf('Radar (real gate): recall %5.1f%%  median lead %.1f s  false-warning samples %.0f /ego-hour\n', ...
    100*mean(wr), median(lead(wr,ev(wr,5))), faR/hours);
rmseRaw = sqrt(sse(1,:)./max(cnt,1));  rmseFus = sqrt(sse(2,:)./max(cnt,1));
fprintf('\nRelative-position RMSE of received V2X reports (m), by how the fusion treated them:\n');
names = {'radar-visible (Kalman blend)','radar not visible, pair bias','radar not visible, ego bias','no correction possible'};
for q = 1:4
    fprintf('  %-32s %5.1f%% of reports   raw %5.2f   fused %5.2f\n', names{q}, 100*cnt(q)/sum(cnt), rmseRaw(q), rmseFus(q));
end
fprintf('  ALL reports: raw %.2f   fused %.2f\n', sqrt(sum(sse(1,:))/sum(cnt)), sqrt(sum(sse(2,:))/sum(cnt)));
fprintf('\n d(m) |  raw V2X: rec  lead  FA | fused V2X: rec  lead  FA | radar+fused: rec  lead  FA\n');
recV = zeros(1,nd); ldV = recV; recF = recV; ldF = recV; recC = recV; ldC = recV;
for t = 1:nd
    fv = ev(:,5+t);  wv = ~isnan(fv);
    ffu = ev(:,5+nd+t);  wf = ~isnan(ffu);  wc = wr | wf;
    fc = min([ev(:,5) ffu], [], 2, 'omitnan');
    recV(t) = 100*mean(wv);  ldV(t) = median(lead(wv,fv(wv)));
    recF(t) = 100*mean(wf);  ldF(t) = median(lead(wf,ffu(wf)));
    recC(t) = 100*mean(wc);  ldC(t) = median(lead(wc,fc(wc)));
    fprintf(' %4.1f | %14.1f%% %5.1f %5.0f | %12.1f%% %5.1f %5.0f | %14.1f%% %5.1f %5.0f\n', dList(t), ...
        recV(t), ldV(t), faV(t)/hours, recF(t), ldF(t), faF(t)/hours, recC(t), ldC(t), faC(t)/hours);
end
fprintf('\nV2X message outcomes by distance (MAC %s; %d subframes x %d subchannels):\n', string(P.mac), P.Ns, P.Nc);
fprintf('  dist(m)     n   received  half-duplex  collision  noise/prop\n');
for b = 1:numel(binE)-1
    n_ = sum(lk(:,b));
    if n_ > 0, fprintf('  %3d-%3d %7d   %6.1f%%    %6.2f%%    %6.2f%%    %6.1f%%\n', binE(b), min(200,binE(b+1)), n_, 100*lk(:,b)'/n_); end
end
fprintf('\nAll sensor, link, GNSS and fusion values are ASSUMED; trends only, not field results.\n');

if ~batch
    figure('Name','Radar + V2X fusion v2 (simulation)');
    subplot(1,2,1); hold on;
    plot(faV/hours, recV, 'o-', 'LineWidth', 1.5);  plot(faF/hours, recF, 'd-', 'LineWidth', 1.5);
    plot(faC/hours, recC, 's-', 'LineWidth', 1.5);  plot(faR/hours, 100*mean(wr), 'k*', 'MarkerSize', 12);
    xlabel('false-warning samples per ego-hour'); ylabel('% of conflict events warned'); grid on;
    legend('raw V2X','fused V2X','radar + fused V2X','radar alone','Location','southeast'); title(sprintf('GNSS %.1f m, ego bias %s', sigG, string(useEgo)));
    subplot(1,2,2); hold on;
    plot(faV/hours, ldV, 'o-', 'LineWidth', 1.5);  plot(faF/hours, ldF, 'd-', 'LineWidth', 1.5);
    plot(faC/hours, ldC, 's-', 'LineWidth', 1.5);  plot(faR/hours, median(lead(wr,ev(wr,5))), 'k*', 'MarkerSize', 12);
    xlabel('false-warning samples per ego-hour'); ylabel('median warning lead (s)'); grid on; title('Lead time');
end
if batch
    setappdata(0,'mgResult', struct('nEv',nEv,'hours',hours,'dList',dList,'sigG',sigG,'equipFrac',equipFrac,'useEgo',useEgo, ...
        'recR',100*mean(wr),'ldR',median(lead(wr,ev(wr,5))),'faR',faR/hours, ...
        'recV',recV,'ldV',ldV,'faV',faV/hours,'recF',recF,'ldF',ldF,'faF',faF/hours, ...
        'recC',recC,'ldC',ldC,'faC',faC/hours,'sse',sse,'cnt',cnt,'lk',lk,'binE',binE,'mac',P.mac));
end
save(fullfile(outDir,sprintf('mangalore_fusion2_log_gnss%.1f_ego%d.mat', sigG, useEgo)), 'ev','faR','faV','faF','faC','hours','dt','dList','sigG','sse','cnt');

%% Local functions
function d = cpaDist(dr, dv, vv, tWarn)
tc = -(dr*dv')/vv;
if tc <= 0 || tc > tWarn, d = inf; else, d = norm(dr + dv*tc); end
end

function per = perOf(snr, d, P)
switch P.mode
    case 'logistic', per = 1/(1 + exp((snr - P.snr50)/P.slope));
    case 'awgn',     per = interp1(P.tab.snr, P.tab.perA, snr, 'linear', ternary(snr < 0, 1, P.tab.perA(end)));
    case 'fade',     per = interp1(P.tab.snr, P.tab.perF, snr, 'linear', ternary(snr < 0, 1, P.tab.perF(end)));
    case 'cv2x_awgn', per = interp1(P.tab.snr, P.tab.perA, snr, 'linear', ternary(snr < 0, 1, P.tab.perA(end)));
    case 'cv2x_fade', per = interp1(P.tab.snr, P.tab.perF, snr, 'linear', ternary(snr < 0, 1, P.tab.perF(end)));
end
if P.floor, per = max(per, interp1(P.fl.mid, P.fl.per, d, 'linear', 'extrap')); end
end

function pr = rxPowerDbm(d, pen, P)
% received power (dBm) with free-space loss, building penetration loss and log-normal shadowing (one draw)
fspl = 20*log10(4*pi*max(d,1)*P.f/3e8);
nl   = min(P.nlosMax, (pen > 0)*P.nlosBase + P.nlosPerM*pen);
sh   = (3 + 3*(pen > 0)) * randn;
pr   = P.Pt + 2*P.G - fspl - nl + sh;
end

function [ok, code] = v2xRx(d, pen, P, i, j, X, Y, bg, slot, chn, equip)
% code: 0 received, 1 lost to half-duplex, 2 lost to a same-resource collision, 3 lost to noise/propagation
pr   = rxPowerDbm(d, pen, P);
snr  = pr - P.noise;
u    = rand;                                                % table is flat above 16 dB (fading floor kept, conservative)
per0 = perOf(snr, d, P);
code = 0;
if ~P.mac
    ok = u > per0;  code = 3*(~ok);  return
end
if slot(i) == slot(j), ok = false;  code = 1;  return, end   % receiver is transmitting in that subframe
m = find(equip(:) & slot(:) == slot(j) & chn(:) == chn(j));  m = m(m ~= i & m ~= j);  m = m(:)';
Itot = 10^(P.noise/10);
for q = m
    dm = hypot(X(q)-X(i), Y(q)-Y(i));
    Itot = Itot + 10^(rxPowerDbm(dm, bldPenetration(bg, X(i), Y(i), X(q), Y(q)), P)/10);
end
sinr = pr - 10*log10(Itot);
ok   = u > perOf(sinr, d, P);
if ~ok, code = 3 - (u > per0); end                          % passes without interferers (u > per0) -> collision (2), else noise/propagation (3)
end

function [slot, chn, cnt] = macUpdate(slot, chn, cnt, equip, X, Y, P, bg, dt)
% Age every held resource; vehicles whose counter ran out reselect among the lowest-energy resources they sense.
cnt = cnt - dt/(P.Ns/1000);                                 % periods elapsed in dt (period = Ns ms)
re = find(equip & cnt <= 0);
re = re(randperm(numel(re)));
for v = re'
    dxy = hypot(X - X(v), Y - Y(v));
    nb = find(equip & dxy > 0 & dxy <= P.senseR);
    E = zeros(P.Ns, P.Nc);
    if ~isempty(nb)
        pw = zeros(numel(nb),1);
        for t = 1:numel(nb)
            pen = 0;
            if P.senseBldg, pen = bldPenetration(bg, X(v), Y(v), X(nb(t)), Y(nb(t))); end
            pw(t) = rxPowerDbm(dxy(nb(t)), pen, P);
        end
        h = pw > P.Psen;                                    % only neighbours heard above the sensing threshold
        if any(h)
            E = accumarray([slot(nb(h)) chn(nb(h))], 10.^(pw(h)/10), [P.Ns P.Nc]);
        end
    end
    if P.blind, E(slot(v),:) = Inf; end                     % half-duplex sensing blindness: the vehicle transmits in its own subframe, so it
                                                            % cannot observe that subframe and excludes it (3GPP Mode 4 excludes unmonitored subframes; clause not re-read)
    [~, ord] = sort(E(:) + 1e-18*rand(P.Ns*P.Nc,1));        % random tie-break among empty resources
    pick = ord(randi(max(1, ceil(P.topFrac*P.Ns*P.Nc))));
    [slot(v), chn(v)] = ind2sub([P.Ns P.Nc], pick);
    cnt(v) = randi([5 15]);
end
end

function o = ternary(c,a,b)
if c, o = a; else, o = b; end
end

function pen = bldPenetration(bg, x1, y1, x2, y2)
d = hypot(x2-x1, y2-y1);
n = max(2, ceil(d/bg.res));
t = linspace(0,1,n);
c = floor((x1 + (x2-x1)*t - bg.x0)/bg.res) + 1;
r = floor((y1 + (y2-y1)*t - bg.y0)/bg.res) + 1;
ok = c >= 1 & c <= bg.nx & r >= 1 & r <= bg.ny;
hit = false(1,n);
hit(ok) = bg.grid(sub2ind([bg.ny bg.nx], r(ok), c(ok)));
pen = sum(hit)*d/n;
end
