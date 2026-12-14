%% LTE-V2X (C-V2X PC5) PSSCH PACKET ERROR RATE vs SNR  (SIMULATION, LTE Toolbox)
% Link-level counterpart of mg_wlan_per.m for India's chosen technology (3GPP Rel-14 LTE-V2X sidelink).
% One safety message, single transmission (no blind retransmission, so this is conservative):
%   SidelinkMode V2X, normal CP, 10 MHz carrier (NSLRB 50), PSSCH on 10 PRB, QPSK,
%   transport block 1520 bits (190 bytes), SL-SCH turbo coding, 4 DM-RS symbols per subframe.
% SNR axis = total received signal power over NOISE IN A 10 MHz BANDWIDTH, the same definition the
% V2X layer uses (P.noise) and the same axis as mg_wlan_per.m. The PSSCH occupies only 10 of 50 PRB, so
% its in-band SNR is about 7 dB higher; that follows from the noise bandwidth conversion below.
% Channels: AWGN, and the same ASSUMED 3-tap Rayleigh V2V profile as mg_wlan_per.m (300 Hz Doppler).
% Output: mg_cv2x_per.mat (snr, perA, perF, nPkt). Self-check at the end.
function mg_cv2x_per(nPkt, snr)
if nargin < 1, nPkt = 1000; end
if nargin < 2, snr = -10:1:8; end
rng(1);
ue = struct('SidelinkMode','V2X','NSLRB',50,'CyclicPrefixSL','Normal','Modulation','QPSK', ...
    'PRBSet',(20:29)','NXID',1234,'NSubframePSSCH',0,'RV',0,'NTurboDecIts',8);
[ind, info] = ltePSSCHIndices(ue);
G = info.G;  tbs = 1520;
drsInd = ltePSSCHDRSIndices(ue);  drs = ltePSSCHDRS(ue);
[~, winfo] = lteSLSCFDMAModulate(ue, lteSLResourceGrid(ue));
fs = winfo.SamplingRate;
bwCorr = 10*log10(fs/10e6);                      % noise bandwidth of the sampled signal vs the 10 MHz reference
cec = struct('FreqWindow',13,'TimeWindow',1,'InterpType','cubic','PilotAverage','UserDefined');
perA = zeros(size(snr));  perF = zeros(size(snr));
parfor i = 1:numel(snr)
    ch = comm.RayleighChannel('SampleRate',fs,'PathDelays',[0 100 200]*1e-9, ...
        'AveragePathGains',[0 -3 -6],'MaximumDopplerShift',300,'PathGainsOutputPort',false);
    eA = 0;  eF = 0;
    for p = 1:nPkt
        bits = randi([0 1], tbs, 1, 'int8');
        cw = lteSLSCH(ue, G, double(bits));
        grid = lteSLResourceGrid(ue);
        grid(ind) = ltePSSCH(ue, cw);
        grid(drsInd) = drs;
        tx = lteSLSCFDMAModulate(ue, grid);
        tx = [tx; zeros(40,1)];
        sp = mean(abs(tx).^2);  nv = sp/10^((snr(i) - bwCorr)/10);
        rxA = tx + sqrt(nv/2)*(randn(size(tx)) + 1i*randn(size(tx)));
        reset(ch);  rxF = ch(tx);  rxF = rxF*sqrt(sp/mean(abs(rxF).^2));
        rxF = rxF + sqrt(nv/2)*(randn(size(tx)) + 1i*randn(size(tx)));
        eA = eA + ~rxOK(rxA, ue, ind, cec, bits, tbs);
        eF = eF + ~rxOK(rxF, ue, ind, cec, bits, tbs);
    end
    perA(i) = eA/nPkt;  perF(i) = eF/nPkt;
    fprintf('SNR(10 MHz) %3d dB: PER AWGN %.3f | fading %.3f\n', snr(i), perA(i), perF(i));
end
save(fullfile(fileparts(mfilename('fullpath')),'mg_cv2x_per.mat'),'snr','perA','perF','nPkt','tbs','bwCorr');
assert(perA(1) > 0.9 && perA(end) < 0.05, 'AWGN curve not sane');
assert(mean(perF) >= mean(perA), 'fading better than AWGN: receiver/channel bug');
disp('mg_cv2x_per self-check passed.');
end

function ok = rxOK(rx, ue, ind, cec, bits, tbs)
rxg = lteSLSCFDMADemodulate(ue, rx(1:end-40));
[hest, nest] = lteSLChannelEstimatePSSCH(ue, cec, rxg);
eq = lteEqualizeMMSE(rxg(ind), hest(ind), nest);
cw = ltePSSCHDecode(ue, eq);
[out, crc] = lteSLSCHDecode(ue, tbs, cw);
ok = (crc == 0) && isequal(int8(out), bits);
end
