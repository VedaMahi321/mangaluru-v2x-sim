%% One-seed density check: phantom multiplier m (density x(1+m)), MAC on, sensing blindness on, 5 subchannels. (SIMULATION ONLY)
function mg_test_density(seed, mult)
cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);  setappdata(0,'mgSigG',3);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);
setappdata(0,'mgSeed',seed);  runIsolated('mg_traffic_sim');
setappdata(0,'mgPerMode','cv2x_fade');  setappdata(0,'mgMac',true);  setappdata(0,'mgMacNc',5);  setappdata(0,'mgMacBlind',true);
setappdata(0,'mgPhantom',mult);  t0 = tic;
runIsolated('mg_fusion2_layer');
R = getappdata(0,'mgResult');  ix = find(R.dList == 2);
fprintf('### phantom x%g: events %d | radar %.1f | fused V2X recall %.1f lead %.2f | %.1f min\n', mult, R.nEv, R.recR, R.recF(ix), R.ldF(ix), toc(t0)/60);
disp(round(1000*R.lk./sum(R.lk,1))/10);
end
function runIsolated(name), eval(name); end
