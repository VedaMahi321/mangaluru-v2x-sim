%% MANGALORE ADAS LAYER, DAY 1b  (SIMULATION ONLY)
% Runs on mangalore_traffic_log.mat from mg_traffic_sim. Every two-wheeler in
% the traffic is treated as an ego vehicle carrying the real sensor set:
% forward radar (model calibrated to the IWR1843 night logs) + camera, with
% the same range/closing-speed warning gate and radar-camera angle gate as
% the real dashboard. Warning only, no braking: this is Level 0.
%
% Parameter provenance (do not quote ASSUMED values as measured):
%   REAL     radar_profile.cfg / config.py / session_20260831_*.jsonl
%   ASSUMED  placeholder, not measured; change and re-run
%
% "Hazard" here is a threshold condition (target inside the warning range and
% closing), not a collision: this traffic has no junction conflicts yet. So the
% recall numbers measure the sensor chain against the gate, not crash avoidance.

clear; clc; close all; rng(11);
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir = pwd; end
L = load(fullfile(outDir,'mangalore_traffic_log.mat'));
Xlog = double(L.Xlog); Ylog = double(L.Ylog); Vlog = double(L.Vlog); Hlog = double(L.Hlog);
[N,K] = size(Xlog);

%% Sensor and gate parameters
rMax       = 40;        % REAL  m   cfarFovCfg -1 0 0 40
halfFovRad = 60;        % ASSUMED deg, usable radar half field of view (config allows +/-90)
sigAz      = hypot(5.35, 3.42);   % REAL deg, rms of 446 night radar-camera angle residuals (upper bound)
sigR       = 0.2;       % ASSUMED m
sigVc      = 0.3;       % ASSUMED m/s
pdNear     = 0.9;       % ASSUMED radar detection prob up to 20 m
pdFarMin   = 0.5;       % ASSUMED radar detection prob at 40 m
occDeg     = 3;         % ASSUMED a nearer target within this bearing hides a farther one
camHalfFov = 35;        % REAL deg (C920 70 deg HFOV)
camRange   = 35;        % ASSUMED m
camPd      = 0.8;       % ASSUMED (night)
camSig     = 2;         % ASSUMED deg camera bearing noise
gateAngle  = 12;        % REAL deg FUSION_ANGLE_TOLERANCE_DEG
gateR      = 15;        % REAL m  ADAS_WARNING_RANGE_M
gateV      = 0.5;       % REAL m/s ADAS_CLOSING_MPS

egos = find(L.vtype(:)' == 2);           % two-wheelers
E = numel(egos);
assert(E > 0, 'No two-wheelers in the traffic log.');
fprintf('%d ego two-wheelers, %d samples (%.0f s)\n', E, K, L.tlog(end));

%% Run
haz = false(E,K); warnR = haz; warnF = haz; nTgt = zeros(E,K);
for k = 1:K
    vx = Vlog(:,k).*cos(Hlog(:,k));  vy = Vlog(:,k).*sin(Hlog(:,k));
    for ie = 1:E
        i  = egos(ie);
        dx = Xlog(:,k) - Xlog(i,k);  dy = Ylog(:,k) - Ylog(i,k);
        r  = hypot(dx,dy);
        c  = cos(Hlog(i,k));  s = sin(Hlog(i,k));
        brg = atan2d(-dx*s + dy*c, dx*c + dy*s);
        cand = find(r > 0.5 & r <= rMax & abs(brg) <= halfFovRad);
        if isempty(cand), continue; end
        rc = r(cand);  bc = brg(cand);
        clo = -((vx(cand)-vx(i)).*dx(cand) + (vy(cand)-vy(i)).*dy(cand)) ./ rc;   % >0 approaching
        nTgt(ie,k) = numel(cand);
        haz(ie,k) = any(rc <= gateR & clo >= gateV);

        hidden = any(abs(bc - bc') < occDeg & rc' < rc, 2);
        pd  = max(pdFarMin, pdNear - (pdNear-pdFarMin)*max(0, rc-20)/20);
        det = ~hidden & rand(numel(cand),1) < pd;
        rM  = rc + sigR*randn(size(rc));
        cM  = clo + sigVc*randn(size(rc));
        aM  = bc + sigAz*randn(size(rc));
        rd  = det & rM <= gateR & cM >= gateV;                     % radar-only warning
        warnR(ie,k) = any(rd);

        camDet = ~hidden & abs(bc) <= camHalfFov & rc <= camRange & rand(numel(cand),1) < camPd;
        camB   = bc + camSig*randn(size(rc));
        fused  = rd & camDet & abs(aM - camB) <= gateAngle;        % radar confirmed by camera
        warnF(ie,k) = any(fused);
    end
end

%% Results
nH = nnz(haz);
rec = @(w) nnz(w & haz) / max(nH,1);
fa  = @(w) nnz(w & ~haz) / max(nnz(w),1);
fprintf('\nEgo-sample hazard condition: %.2f%% of %d samples (%d)\n', 100*nH/numel(haz), numel(haz), nH);
fprintf('Radar-only warning : recall %.1f%%, false-warning share %.1f%%\n', 100*rec(warnR), 100*fa(warnR));
fprintf('Radar+camera fused : recall %.1f%%, false-warning share %.1f%%\n', 100*rec(warnF), 100*fa(warnF));
fprintf('Mean targets inside radar FOV/range: %.2f\n', mean(nTgt(:)));
fprintf('Note: assumed Pd/noise values drive these numbers; they are not field results.\n');

figure('Name','ADAS layer (simulation)');
bar([rec(warnR) rec(warnF); fa(warnR) fa(warnF)]*100);
set(gca,'XTickLabel',{'Recall of hazard','False-warning share'}); ylabel('%');
legend('Radar only','Radar + camera'); title('Simulated ADAS chain vs gate (assumed sensor parameters)'); grid on;

assert(all(isfinite([rec(warnR) rec(warnF)])), 'Non-finite metric.');
save(fullfile(outDir,'mangalore_adas_log.mat'), 'egos','haz','warnR','warnF','nTgt');
