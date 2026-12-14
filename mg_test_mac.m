%% One-seed check of the MAC layer (half-duplex + collisions): MAC off vs on, same traffic.  (SIMULATION ONLY)
function mg_test_mac(seed, bldg, macOnly)
if nargin < 1, seed = 1; end
if nargin < 2, bldg = true; end
if nargin < 3, macOnly = false; end
cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);  setappdata(0,'mgSigG',3);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);
setappdata(0,'mgSeed',seed);
if ~bldg, setappdata(0,'mgMacNoBldg',true); end
runIsolated('mg_traffic_sim');
setappdata(0,'mgPerMode','cv2x_fade');
for cfg = [0 5; 1 5; 1 2; 1 1]'
    mac = cfg(1);  if macOnly && mac == 0, continue, end
    setappdata(0,'mgMac',logical(mac));  setappdata(0,'mgMacNc',cfg(2));  t0 = tic;
    runIsolated('mg_fusion2_layer');
    R = getappdata(0,'mgResult');
    ix = find(R.dList == 2);
    fprintf('### MAC %d Nc %d: events %d | radar recall %.1f | fused V2X recall %.1f lead %.2f FA %.0f | raw V2X recall %.1f | %.1f min\n', ...
        mac, cfg(2), R.nEv, R.recR, R.recF(ix), R.ldF(ix), R.faF(ix), R.recV(ix), toc(t0)/60);
    save(sprintf('mg_test_mac_seed%d_mac%d_Nc%d.mat', seed, mac, cfg(2)), 'R');
end
end

function runIsolated(name)
eval(name);
end
