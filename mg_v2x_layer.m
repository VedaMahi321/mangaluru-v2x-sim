%% MANGALORE V2X LAYER, DAY 2  (SIMULATION ONLY)
% Question: how much earlier / how much more often does a two-wheeler get
% warned of an approaching conflict when it also receives 5.9 GHz V2X safety
% messages from nearby vehicles, compared with its forward radar alone, AT A
% COMPARABLE FALSE-WARNING RATE?
%
% Radar: same model as mg_adas_layer (40 m, +/-60 deg, occlusion, real gate).
% V2X : each vehicle broadcasts position/velocity every 0.2 s; reception goes
%       through a path-loss + building-blockage link model; the ego predicts the
%       closest approach (CPA) from the GNSS-noisy reported state and warns when
%       the predicted CPA <= d metres within 5 s. d is SWEPT (dList) because a
%       single threshold cannot be compared fairly with radar.
% Truth conflict: in the simulated trajectories, centre-to-centre distance falls
% below dConf within the next 8 s while the pair is approaching. This traffic has
% no right-of-way, so crossing vehicles do pass through each other: these are
% "conflicts" for testing the warning logic, not crashes.
%
% Change sigG (GNSS error, m) and re-run to see how positioning accuracy limits V2X.
% ASSUMED (not measured): everything in the P struct and sensor block below.
% Link-level curve is a logistic stand-in, not a 3GPP/ITS-G5 PHY result.
% Needs mangalore_traffic_log.mat (run mg_traffic_sim first) and mangalore_roads.osm.

clear; clc; close all;
seed = 21;  sigG = 1;  batch = false;            % sigG: ASSUMED GNSS error, m (try 3, 1, 0.3)
if isappdata(0,'mgBatch')                         % set by mg_batch
    batch = true;  seed = getappdata(0,'mgSeed') + 100;  sigG = getappdata(0,'mgSigG');
end
rng(seed);
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
Xlog = double(L.Xlog); Ylog = double(L.Ylog); Vlog = double(L.Vlog); Hlog = double(L.Hlog);
[N,K] = size(Xlog);  dt = L.tlog(2) - L.tlog(1);
bg = mg_load_buildings(fullfile(outDir,'mangalore_roads.osm'), L.bbox, L.lat0, L.lon0, 2);

% --- radar (same as mg_adas_layer) ---
rMax = 40; halfFov = 60; occDeg = 3; pdNear = 0.9; pdFarMin = 0.5;
sigR = 0.2; sigVc = 0.3; gateR = 15; gateV = 0.5;
% --- V2X link (ASSUMED) ---
P.f = 5.9e9; P.Pt = 23; P.G = 3; P.noise = -174 + 10*log10(10e6) + 9;   % dBm, dBi, dBm
P.nlosBase = 15; P.nlosPerM = 0.5; P.nlosMax = 45;                      % dB blockage by buildings
P.snr50 = 4; P.slope = 1.2;                                            % packet error logistic
Rv2x = 200;  sigVm = 0.3;                                              % m, velocity noise m/s
% (sigG is set at the top of this file)                                                            % ASSUMED GNSS error, m (try 1 and 0.3)
tWarn = 5;  dList = [1 2 3 4 6 8];  nd = numel(dList);                 % V2X warns if CPA <= d within 5 s
tauG = 60;  sigW = 0.5;                                                % ASSUMED GNSS error correlation time (s), white part (m)
aG = exp(-dt/tauG);  gx = zeros(N,K);  gy = zeros(N,K);               % slow per-vehicle GNSS error, AR(1)
gx(:,1) = sigG*randn(N,1);  gy(:,1) = sigG*randn(N,1);
for kk = 2:K
    gx(:,kk) = aG*gx(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
    gy(:,kk) = aG*gy(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
end
% --- truth ---
dConf = 3;  W = 40;                                                     % m, look-ahead samples (8 s)

egos = find(L.vtype(:)' == 2);  E = numel(egos);
assert(E > 0, 'No two-wheelers in the traffic log.');
fprintf('%d ego two-wheelers, %d vehicles, %d samples, GNSS sigma %.1f m\n', E, N, K, sigG);

act = zeros(N,E);  k0 = zeros(N,E);  fR = nan(N,E);  fV = nan(N,E,nd);
evs = {};  faR = 0;  faV = zeros(1,nd);  faC = zeros(1,nd);
for k = 1:K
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

        % truth conflict from the simulated future
        [md,ia] = min(hypot(Xlog(cand,kw)-Xlog(i,kw), Ylog(cand,kw)-Ylog(i,kw)), [], 2);
        conf = md <= dConf & rc >= 8 & clo >= 0.5;

        % radar-only warning
        inFov = rc <= rMax & abs(brg) <= halfFov;
        hidden = false(nc,1);  idx = find(inFov);
        if numel(idx) > 1
            b = brg(idx);  rr = rc(idx);
            hidden(idx) = any(abs(b-b') < occDeg & rr' < rr, 2);
        end
        pd = max(pdFarMin, pdNear - (pdNear-pdFarMin)*max(0, rc-20)/20);
        det = inFov & ~hidden & rand(nc,1) < pd;
        wR = det & (rc + sigR*randn(nc,1)) <= gateR & (clo + sigVc*randn(nc,1)) >= gateV;

        % V2X: predicted closest approach from received messages, one flag per threshold
        dc = inf(nc,1);
        pim = [Xlog(i,k)+gx(i,k) Ylog(i,k)+gy(i,k)] + sigW*randn(1,2);
        for q = 1:nc
            j = cand(q);
            pen = bldPenetration(bg, Xlog(i,k), Ylog(i,k), Xlog(j,k), Ylog(j,k));
            if ~v2xRx(rc(q), pen, P), continue; end
            dr = [Xlog(j,k)+gx(j,k) Ylog(j,k)+gy(j,k)] + sigW*randn(1,2) - pim;
            dv = [vx(j)-vx(i) vy(j)-vy(i)] + sigVm*randn(1,2);
            vv = dv*dv';
            if vv < 1e-3, continue; end
            tc = -(dr*dv')/vv;
            if tc <= 0 || tc > tWarn, continue; end
            dc(q) = norm(dr + dv*tc);
        end
        wV = dc <= dList;                          % nc x nd

        % sample-level false warnings (warning while this ego has no true conflict)
        if ~any(conf)
            faR = faR + any(wR);  faV = faV + any(wV,1);  faC = faC + any(wR | wV, 1);
        end

        % event tracking: first warning time per conflicting pair
        for q = find(conf & act(cand,ie) == 0)'
            j = cand(q);  act(j,ie) = k + ia(q) - 1;  k0(j,ie) = k;  fR(j,ie) = NaN;  fV(j,ie,:) = NaN;
        end
        for q = find(act(cand,ie) > 0)'
            j = cand(q);
            if wR(q) && isnan(fR(j,ie)), fR(j,ie) = k; end
            fv = reshape(fV(j,ie,:), 1, []);
            fv(wV(q,:) & isnan(fv)) = k;
            fV(j,ie,:) = fv;
        end
        for j = find(act(:,ie) > 0 & act(:,ie) <= k)'
            evs{end+1,1} = [i j k0(j,ie) act(j,ie) fR(j,ie) reshape(fV(j,ie,:),1,[])]; %#ok<AGROW>
            act(j,ie) = 0;
        end
    end
end

%% Results
ev = vertcat(evs{:});
assert(~isempty(ev), 'No conflict events found: re-run mg_traffic_sim with a larger N.');
nEv = size(ev,1);  hours = E*K*dt/3600;
lead = @(rows,f) (ev(rows,4) - f) * dt;          % seconds before closest approach
wr = ~isnan(ev(:,5));
fprintf('\nTrue conflict events: %d (%d ego vehicles, %.2f ego-hours)\n', nEv, E, hours);
fprintf('Radar (real gate)        : recall %5.1f%%  median lead %.1f s  false-warning samples %.0f /ego-hour\n', ...
    100*mean(wr), median(lead(wr,ev(wr,5))), faR/hours);
fprintf('\n d(m) | V2X recall  lead(s)  FA/ego-h | radar+V2X recall  lead(s)  FA/ego-h\n');
recV = zeros(1,nd); ldV = recV; recC = recV; ldC = recV;
for t = 1:nd
    fv = ev(:,5+t);  wv = ~isnan(fv);  wc = wr | wv;
    fc = min([ev(:,5) fv], [], 2, 'omitnan');
    recV(t) = 100*mean(wv);  ldV(t) = median(lead(wv,fv(wv)));
    recC(t) = 100*mean(wc);  ldC(t) = median(lead(wc,fc(wc)));
    fprintf(' %4.1f | %9.1f%%  %6.1f  %8.0f | %14.1f%%  %6.1f  %8.0f\n', dList(t), recV(t), ldV(t), faV(t)/hours, recC(t), ldC(t), faC(t)/hours);
end
fprintf('\nAll sensor, link and GNSS parameters are ASSUMED; trends only, not field results.\n');

if ~batch
figure('Name','V2X layer (simulation)');
subplot(1,2,1); hold on;
plot(faV/hours, recV, 'o-', 'LineWidth', 1.5);  plot(faC/hours, recC, 's-', 'LineWidth', 1.5);
plot(faR/hours, 100*mean(wr), 'k*', 'MarkerSize', 12);
xlabel('false-warning samples per ego-hour'); ylabel('% of conflict events warned');
legend('V2X (threshold sweep)','Radar + V2X','Radar alone'); grid on; title(sprintf('Recall vs false warnings, GNSS %.1f m', sigG));
subplot(1,2,2); hold on;
plot(faV/hours, ldV, 'o-', 'LineWidth', 1.5);  plot(faC/hours, ldC, 's-', 'LineWidth', 1.5);
plot(faR/hours, median(lead(wr,ev(wr,5))), 'k*', 'MarkerSize', 12);
xlabel('false-warning samples per ego-hour'); ylabel('median warning lead (s)'); grid on; title('Lead time (assumed parameters)');
end

if batch
    setappdata(0,'mgResult', struct('nEv',nEv,'hours',hours,'dList',dList,'sigG',sigG, ...
        'recR',100*mean(wr),'ldR',median(lead(wr,ev(wr,5))),'faR',faR/hours, ...
        'recV',recV,'ldV',ldV,'faV',faV/hours,'recC',recC,'ldC',ldC,'faC',faC/hours));
end

save(fullfile(outDir,sprintf('mangalore_v2x_log_gnss%.1f.mat', sigG)), 'ev','faR','faV','faC','hours','dt','dList','sigG');

%% Local functions
function ok = v2xRx(d, pen, P)
% One safety-message reception draw: path loss + building blockage + shadowing -> SNR -> packet error.
fspl = 20*log10(4*pi*max(d,1)*P.f/3e8);
nl   = min(P.nlosMax, (pen > 0)*P.nlosBase + P.nlosPerM*pen);
sh   = (3 + 3*(pen > 0)) * randn;
snr  = P.Pt + 2*P.G - fspl - nl + sh - P.noise;
ok   = rand > 1/(1 + exp((snr - P.snr50)/P.slope));
end

function pen = bldPenetration(bg, x1, y1, x2, y2)
% Metres of the straight line between two points that lie inside building footprints.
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
