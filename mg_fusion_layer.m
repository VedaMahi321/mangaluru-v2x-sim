%% MANGALORE RADAR + V2X FUSION LAYER  (SIMULATION ONLY)
% Idea: GNSS error drifts slowly, so a V2X report's position error is a persistent
% bias. Whenever the ego's radar also sees the reporting vehicle, the difference
% (V2X relative position - radar relative position) measures that bias for this
% pair. Fusion then
%   1. uses the radar relative position (accurate at short range) with the V2X
%      velocity when the target is radar-visible,
%   2. subtracts the learned bias from V2X reports when the target is outside the
%      radar field of view / occluded (bias is trusted for tBias seconds),
%   3. falls back to the raw V2X report otherwise.
% Compared with: radar alone (real gate), raw V2X, fused V2X, radar OR fused V2X.
%
% Shortcuts (state them when quoting results): radar-to-V2X association uses only a
% position gate (no ID, so mis-association with a nearby vehicle is not modelled);
% ego heading is known exactly; GNSS errors are independent between vehicles (no
% common-mode cancellation); all vehicles are equipped unless equipFrac < 1.
% ASSUMED values are marked. Needs mangalore_traffic_log.mat and mangalore_roads.osm.

clear; clc; close all;
seed = 31;  sigG = 1;  batch = false;  equipFrac = 1;       % sigG: ASSUMED GNSS error (m); equipFrac: ASSUMED V2X penetration
if isappdata(0,'mgBatch')                                    % set by mg_batch_fusion
    batch = true;  seed = getappdata(0,'mgSeed') + 200;  sigG = getappdata(0,'mgSigG');
    if isappdata(0,'mgEquip'), equipFrac = getappdata(0,'mgEquip'); end
end
rng(seed);
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
Xlog = double(L.Xlog); Ylog = double(L.Ylog); Vlog = double(L.Vlog); Hlog = double(L.Hlog);
[N,K] = size(Xlog);  dt = L.tlog(2) - L.tlog(1);
bg = mg_load_buildings(fullfile(outDir,'mangalore_roads.osm'), L.bbox, L.lat0, L.lon0, 2);

% --- radar (same as mg_v2x_layer) ---
rMax = 40; halfFov = 60; occDeg = 3; pdNear = 0.9; pdFarMin = 0.5;
sigR = 0.2; sigVc = 0.3; gateR = 15; gateV = 0.5;
sigAz = hypot(5.35, 3.42);                                    % REAL deg, radar-camera residual rms (upper bound)
% --- V2X link (ASSUMED) ---
P.f = 5.9e9; P.Pt = 23; P.G = 3; P.noise = -174 + 10*log10(10e6) + 9;
P.nlosBase = 15; P.nlosPerM = 0.5; P.nlosMax = 45;
P.snr50 = 4; P.slope = 1.2;
Rv2x = 200;  sigVm = 0.3;
tWarn = 5;  dList = [1 2 3 4 6 8];  nd = numel(dList);
tauG = 60;  sigW = 0.5;
aG = exp(-dt/tauG);  gx = zeros(N,K);  gy = zeros(N,K);
gx(:,1) = sigG*randn(N,1);  gy(:,1) = sigG*randn(N,1);
for kk = 2:K
    gx(:,kk) = aG*gx(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
    gy(:,kk) = aG*gy(:,kk-1) + sqrt(1-aG^2)*sigG*randn(N,1);
end
% --- fusion (ASSUMED tuning) ---
gateAssoc = 8;      % m, max |V2X relative - radar relative| to accept an association
alphaB    = 0.3;    % bias smoothing
tBias     = 30;     % s, how long a learned bias is trusted after the radar last saw the target
% --- truth ---
dConf = 3;  W = 40;

egos = find(L.vtype(:)' == 2);  E = numel(egos);
assert(E > 0, 'No two-wheelers in the traffic log.');
equip = rand(N,1) < equipFrac;  equip(egos) = true;
fprintf('%d ego two-wheelers, %d vehicles, %d samples, GNSS %.1f m, V2X penetration %.0f%%\n', E, N, K, sigG, 100*equipFrac);

act = zeros(N,E);  k0 = zeros(N,E);  fR = nan(N,E);  fV = nan(N,E,nd);  fF = nan(N,E,nd);
bH = zeros(N,E,2);  kBias = zeros(N,E);
evs = {};  faR = 0;  faV = zeros(1,nd);  faF = zeros(1,nd);  faC = zeros(1,nd);
sse = zeros(2,3);  cnt = zeros(1,3);          % position error stats: raw/fused x {radar-assoc, bias-corrected, raw fallback}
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

        % V2X, raw and radar-fused
        dc = inf(nc,1);  dcF = inf(nc,1);
        pim = [Xlog(i,k)+gx(i,k) Ylog(i,k)+gy(i,k)] + sigW*randn(1,2);
        for q = 1:nc
            j = cand(q);
            if ~equip(j), continue; end
            pen = bldPenetration(bg, Xlog(i,k), Ylog(i,k), Xlog(j,k), Ylog(j,k));
            if ~v2xRx(rc(q), pen, P), continue; end
            dr  = [Xlog(j,k)+gx(j,k) Ylog(j,k)+gy(j,k)] + sigW*randn(1,2) - pim;
            drF = dr;  cls = 3;
            if det(q)
                fw = rMq(q)*cosd(aMq(q));  lf = rMq(q)*sind(aMq(q));
                drR = [fw*c - lf*s, fw*s + lf*c];                     % radar relative position, world frame
                if norm(dr - drR) <= gateAssoc
                    innov = dr - drR;
                    if kBias(j,ie) > 0
                        bH(j,ie,:) = (1-alphaB)*reshape(bH(j,ie,:),1,2) + alphaB*innov;
                    else
                        bH(j,ie,:) = innov;
                    end
                    kBias(j,ie) = k;
                    drF = drR;  cls = 1;
                end
            elseif kBias(j,ie) > 0 && (k - kBias(j,ie))*dt <= tBias
                drF = dr - reshape(bH(j,ie,:),1,2);  cls = 2;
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
names = {'radar-visible (radar position used)','radar not visible, bias corrected','raw fallback'};
for q = 1:3
    fprintf('  %-38s n=%7d   raw %5.2f   fused %5.2f\n', names{q}, cnt(q), rmseRaw(q), rmseFus(q));
end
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
fprintf('\nAll sensor, link, GNSS and fusion-tuning values are ASSUMED; trends only, not field results.\n');

if ~batch
    figure('Name','Radar + V2X fusion (simulation)');
    subplot(1,2,1); hold on;
    plot(faV/hours, recV, 'o-', 'LineWidth', 1.5);  plot(faF/hours, recF, 'd-', 'LineWidth', 1.5);
    plot(faC/hours, recC, 's-', 'LineWidth', 1.5);  plot(faR/hours, 100*mean(wr), 'k*', 'MarkerSize', 12);
    xlabel('false-warning samples per ego-hour'); ylabel('% of conflict events warned'); grid on;
    legend('raw V2X','fused V2X','radar + fused V2X','radar alone','Location','southeast'); title(sprintf('GNSS %.1f m', sigG));
    subplot(1,2,2); hold on;
    plot(faV/hours, ldV, 'o-', 'LineWidth', 1.5);  plot(faF/hours, ldF, 'd-', 'LineWidth', 1.5);
    plot(faC/hours, ldC, 's-', 'LineWidth', 1.5);  plot(faR/hours, median(lead(wr,ev(wr,5))), 'k*', 'MarkerSize', 12);
    xlabel('false-warning samples per ego-hour'); ylabel('median warning lead (s)'); grid on; title('Lead time');
end
if batch
    setappdata(0,'mgResult', struct('nEv',nEv,'hours',hours,'dList',dList,'sigG',sigG,'equipFrac',equipFrac, ...
        'recR',100*mean(wr),'ldR',median(lead(wr,ev(wr,5))),'faR',faR/hours, ...
        'recV',recV,'ldV',ldV,'faV',faV/hours,'recF',recF,'ldF',ldF,'faF',faF/hours, ...
        'recC',recC,'ldC',ldC,'faC',faC/hours,'sse',sse,'cnt',cnt));
end
save(fullfile(outDir,sprintf('mangalore_fusion_log_gnss%.1f.mat', sigG)), 'ev','faR','faV','faF','faC','hours','dt','dList','sigG','sse','cnt');

%% Local functions
function d = cpaDist(dr, dv, vv, tWarn)
% Predicted closest-approach distance if it happens within tWarn seconds, else inf.
tc = -(dr*dv')/vv;
if tc <= 0 || tc > tWarn, d = inf; else, d = norm(dr + dv*tc); end
end

function ok = v2xRx(d, pen, P)
fspl = 20*log10(4*pi*max(d,1)*P.f/3e8);
nl   = min(P.nlosMax, (pen > 0)*P.nlosBase + P.nlosPerM*pen);
sh   = (3 + 3*(pen > 0)) * randn;
snr  = P.Pt + 2*P.G - fspl - nl + sh - P.noise;
ok   = rand > 1/(1 + exp((snr - P.snr50)/P.slope));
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
