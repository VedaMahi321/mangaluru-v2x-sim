%% ASSUMPTION SWEEPS (one at a time around the baseline)  (SIMULATION ONLY)
% Baseline: C-V2X fading link + TiHAN measured floor, GNSS 3 m, Pt 23 dBm, blockage x1, message every 0.2 s.
% Seeds come from env SWEEP_SEEDS (e.g. "1 2"); output mg_sweep_<tag>.mat.  Each worker runs in its own folder copy.
seeds = str2num(getenv('SWEEP_SEEDS'));  tag = getenv('SWEEP_TAG');   %#ok<ST2NM>
cfg = struct('name',{},'sig',{},'Pt',{},'blk',{},'msg',{});
add = @(n,sg,pt,bl,ms) struct('name',n,'sig',sg,'Pt',pt,'blk',bl,'msg',ms);
cfg(end+1) = add('baseline',3,23,1,1);
cfg(end+1) = add('Pt 20 dBm',3,20,1,1);   cfg(end+1) = add('Pt 17 dBm',3,17,1,1);
cfg(end+1) = add('blockage x0.5',3,23,0.5,1);  cfg(end+1) = add('blockage x1.5',3,23,1.5,1);  cfg(end+1) = add('blockage x2',3,23,2,1);
cfg(end+1) = add('GNSS 1 m',1,23,1,1);  cfg(end+1) = add('GNSS 5 m',5,23,1,1);  cfg(end+1) = add('GNSS 8 m',8,23,1,1);
cfg(end+1) = add('msg 2.5 Hz',3,23,1,2);   cfg(end+1) = add('msg 1 Hz',3,23,1,5);
cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);  setappdata(0,'mgPerMode','cv2x_fade_floor');
cleanup = onCleanup(@() cleanSweep());
R = cell(numel(seeds), numel(cfg));  t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    for c = 1:numel(cfg)
        setappdata(0,'mgSigG',cfg(c).sig);
        setappdata(0,'mgSweep',struct('Pt',cfg(c).Pt,'blk',cfg(c).blk,'msgEvery',cfg(c).msg));
        runIsolated('mg_fusion2_layer');
        R{s,c} = getappdata(0,'mgResult');
        fprintf('seed %d, %s done (%.1f min)\n', seeds(s), cfg(c).name, toc(t0)/60);
        save(sprintf('mg_sweep_%s.mat',tag),'R','seeds','cfg');
    end
end
function runIsolated(name)
eval(name);
end
function cleanSweep()
for nm = ["mgBatch","mgEquip","mgUseEgo","mgPerMode","mgSweep"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
