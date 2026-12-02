%% CMAP.m
% Live EMG + Digitimer-triggered CMAP viewer/recorder via Novecento+ (direct TCP)
% Same communication as experiment_novecento_autodetect.m (15-byte ConfString,
% auto-detected BIO64HD grids, 16-ch rear AUX block, accessory channels).
%
% WORKFLOW
%   1. Run script. Live EMG scrolls in the bottom panel.
%   2. Press RECORD (key R). Continuous EMG + AUX + 8 kHz trigger trace are saved.
%   3. Fire the Digitimer. The rising edge on the Novecento+ TRIGGER BNC is read
%      (ACC2 bit0, 8 kHz). When pre+post ms of data have arrived, the CMAP panel
%      FREEZES on a 120 ms window (pre_ms before -> post_ms after the trigger).
%   4. Fire again -> the panel is replaced by the new window (redo).
%   5. Press RECORD again (R) to stop + save a .mat file.
%
% KEYS / BUTTONS:  R = record/stop+save   T = software test trigger (not logged)
%                  C = clear CMAP panel   Q = quit (saves if recording)
%
% WIRING: Digitimer TRIGGER OUT -> Novecento+ rear panel TRIGGER BNC (0-5 V TTL,
%         logic 1 > 2 V, do not exceed 5.5 V). Alternative: trig_source = 'aux'
%         and connect to an AUX BNC (sampled at EMG rate only -> coarser).
%
% Requires CRC8.m on the MATLAB path (same as the other Novecento scripts).
%
% Claude Dec 2026

close all; clear; clc;

%% ========================= USER SETTINGS =================================
datapath = 'C:\Users\masgh\The University of Nottingham\Mathew Piasecki (staff) - ePhys Lab\Michael\';

subject   = 'sub01';
study     = 'NOVE';
muscle    = 'TA';
condition = 'cmap';

% ---- trigger ----
trig_source    = 'bnc';   % 'bnc' = Novecento+ TRIGGER BNC (ACC2 bit0, 8 kHz) | 'aux' = AUX/EXT channel
trig_edge      = 'rising';% 'rising' | 'falling'
trig_dead_ms   = 20;      % ignore further edges for this long after a trigger (bounce guard)
aux_trig_row   = 1;       % 'aux' mode only: row in rear block (1-4 AUX1-4, 5-6 load cells, 7-16 EXT1-10)
aux_trig_step  = 10000;   % 'aux' mode only: jump in raw counts per sample that counts as an edge

% ---- CMAP window ----
pre_ms          = 10;     % ms shown BEFORE trigger (baseline)
post_ms         = 110;    % ms shown AFTER trigger  (pre+post = 120 ms)
metric_start_ms = 3;      % P2P is measured from here (skips stimulus artefact)

% ---- display ----
live_mode    = 'single';  % live strip, one trace per grid:  'single' = one channel per grid | 'mean' = mean of all 64 channels per grid
live_chan_in_grid = 1;    % 'single' mode: which channel (1-64) of each grid to show
liveSec      = 3;         % seconds of live strip
ringSec      = 3;         % seconds of EMG kept in memory for cutting windows

% ---- Novecento+ connection / protocol (same as autodetect) ----
WiFi     = 0;
IP_USB   = '169.254.1.10';
IP_WiFi  = '192.168.1.1';
TCPPort  = 23456;

BIO64HD_CODE = 5;
sampSel      = 2;                 % rate for grids AND rear AUX: 1=500, 2=2000, 3=4000, 4=8000 Hz
AuxFsampCode = [0 16 32 48];
FsampVal     = [500 2000 4000 8000];
FSelAux      = sampSel;
GridFsampSel = sampSel - 1;       % INx_CONF FSAMP code: 0=500 1=2000 2=4000 3=8000
sampFreq     = FsampVal(sampSel);

blockPeriods500 = 13;                       % 500 Hz base periods per read (13 -> 26 ms)
mult            = sampFreq/500;
accMult         = 8000/500;                 % accessory samples per base period (16, 8 kHz fixed)
decim           = accMult/mult;             % 8 kHz samples per EMG sample
blockSamples    = mult * blockPeriods500;   % EMG samples per read

n_bio_per_grid = 64;
ConvFact = 0.0002861;                       % mV per count (same as autodetect)

IN_Active = zeros(10,1); Mode = zeros(10,1); Gain = zeros(10,1);
HPF = zeros(10,1); HRES = zeros(10,1); Fsamp = zeros(10,1);

%% ========================= CONNECT =======================================
if WiFi == 1
    tcpSocket = tcpclient(IP_WiFi, TCPPort);
else
    tcpSocket = tcpclient(IP_USB, TCPPort);
end
tcpSocket.ByteOrder = "little-endian";
tcpSocket.Timeout = 100;
disp('Connected to Novecento+');
pause(1);
flush(tcpSocket);

GetSetCmd = zeros(1,2);
GetSetCmd(1) = 1;
GetSetCmd(2) = CRC8(GetSetCmd,1);

maxRetries = 5;
for attempt = 1:maxRetries
    flush(tcpSocket);
    write(tcpSocket, GetSetCmd, 'uint8');
    while tcpSocket.NumBytesAvailable < 20
        pause(0.01);
    end
    Settings = read(tcpSocket, 20, 'uint8')';
    if any(Settings(2:11) == BIO64HD_CODE), break; end
    if attempt == maxRetries
        warning('No BIO64HD reported after %d attempts, proceeding anyway.', maxRetries);
    end
    pause(0.5);
end

%% ========================= AUTO-DETECT GRIDS =============================
ChVsType   = [0 14 22 38 46 70 102 0 0 0 0 0 0 0 0 0];
probeCodes = Settings(2:11);
IN_Active  = double(probeCodes(:) == BIO64HD_CODE);
nGrids     = sum(IN_Active);
if nGrids == 0, error('No BIO64HD detected on any input.'); end
fprintf('Detected %d BIO64HD grid(s) on input(s): %s\n', nGrids, mat2str(find(IN_Active)'));

for i = 1:10
    if IN_Active(i)
        Mode(i) = 0; Gain(i) = 0; HPF(i) = 1; HRES(i) = 0; Fsamp(i) = GridFsampSel;
    end
end
n_emg = nGrids * n_bio_per_grid;

%% ========================= ConfString (15 bytes) =========================
ConfString = zeros(1,15);
ConfString(1) = bin2dec('10000000') + AuxFsampCode(FSelAux) + IN_Active(10)*2 + IN_Active(9);
for i = 1:8
    ConfString(2) = ConfString(2) + IN_Active(i)*(2^(i-1));
end
ConfString(3) = 0;
ConfString(4) = 1;
for i = 1:10
    ConfString(4+i) = Mode(i)*64 + Gain(i)*16 + HPF(i)*8 + HRES(i)*4 + Fsamp(i);
end
ConfString(15) = CRC8(ConfString, 14);

NumChan = zeros(10,1); Ptr_IN = zeros(11,1); Size_IN = zeros(10,1);
Ptr_IN(1) = 1;
for i = 1:10
    NumChan(i)  = ChVsType(Settings(i+1)+1);
    Size_IN(i)  = IN_Active(i) * mult * NumChan(i);
    Ptr_IN(i+1) = Ptr_IN(i) + Size_IN(i);
end

PacketSize1Block = (Ptr_IN(11)-1) + 16*mult + 128;
bytesPerBlock    = PacketSize1Block * blockPeriods500 * 2;
tcpSocket.InputBufferSize = bytesPerBlock * 100;

emg_channels = [];
for g = 1:nGrids
    base = (g-1)*70;
    emg_channels = [emg_channels, base+1 : base+64]; %#ok<AGROW>
end

auxNames = [arrayfun(@(k) sprintf('AUX%d',k),1:4,'UniformOutput',false), ...
            {'LOADCELL_L','LOADCELL_R'}, ...
            arrayfun(@(k) sprintf('EXT%d',k),1:10,'UniformOutput',false)];

% NOTE: unlike autodetect we do NOT send commands 6/7 (those drive the TRIGGER
% BNC as an OUTPUT). Leaving them out keeps the BNC as an input for the Digitimer.
write(tcpSocket, ConfString, 'uint8');
pause(0.2);
clear_tcp_backlog(tcpSocket, bytesPerBlock);
disp('Novecento+ streaming started.');

%% ========================= FIGURE ========================================
preN     = round(pre_ms/1000  * sampFreq);
postN    = round(post_ms/1000 * sampFreq);
epochN   = preN + postN;
t_ms     = (-preN : postN-1) / sampFreq * 1000;
ringN    = round(ringSec * sampFreq);
liveN    = round(liveSec * sampFreq);
dead8k   = round(trig_dead_ms/1000 * 8000);

fig = figure('Name','CMAP','Color','w','Units','normalized','OuterPosition',[0 0 1 1]);
setappdata(fig,'cmd','');
set(fig,'KeyPressFcn',@cmap_key);

uicontrol(fig,'Style','pushbutton','String','RECORD / STOP (R)','Units','normalized', ...
    'Position',[0.02 0.94 0.13 0.045],'FontWeight','bold','Callback',@(~,~) setappdata(fig,'cmd','r'));
uicontrol(fig,'Style','pushbutton','String','Test trigger (T)','Units','normalized', ...
    'Position',[0.16 0.94 0.10 0.045],'Callback',@(~,~) setappdata(fig,'cmd','t'));
uicontrol(fig,'Style','pushbutton','String','Clear (C)','Units','normalized', ...
    'Position',[0.27 0.94 0.07 0.045],'Callback',@(~,~) setappdata(fig,'cmd','c'));
uicontrol(fig,'Style','pushbutton','String','Quit (Q)','Units','normalized', ...
    'Position',[0.35 0.94 0.07 0.045],'Callback',@(~,~) setappdata(fig,'cmd','q'));
hStatus = uicontrol(fig,'Style','text','Units','normalized','Position',[0.44 0.94 0.54 0.045], ...
    'HorizontalAlignment','left','FontSize',11,'BackgroundColor','w','String','Starting...');

axC = axes(fig,'Position',[0.06 0.38 0.91 0.53]); hold(axC,'on'); grid(axC,'on');
hAll = plot(axC, NaN, NaN, 'Color',[0.55 0.55 0.55], 'LineWidth',0.5);
hMax = plot(axC, NaN, NaN, 'r', 'LineWidth',1.8);
xline(axC, 0, 'k--'); xline(axC, metric_start_ms, 'b:');
xlabel(axC,'Time from trigger (ms)'); ylabel(axC,'EMG baseline-corrected (mV)');
title(axC,'CMAP — waiting for trigger...');
xlim(axC,[t_ms(1) t_ms(end)]);

% Live strip: one trace per grid, stacked on the y axis (Grid 1 at top)
axL = axes(fig,'Position',[0.06 0.07 0.91 0.22]); hold(axL,'on'); grid(axL,'on');
t_live = (-liveN+1:0)/sampFreq;
hLive = gobjects(nGrids,1);
for g = 1:nGrids
    hLive(g) = plot(axL, t_live, zeros(1,liveN)+(nGrids-g), 'LineWidth',0.8);
end
xlabel(axL,'Time (s)');
set(axL,'YTick',0:nGrids-1,'YTickLabel',arrayfun(@(g) sprintf('Grid %d',g), nGrids:-1:1,'UniformOutput',false));
if strcmp(live_mode,'mean'), lm = 'mean of 64 ch'; else, lm = sprintf('ch %d', live_chan_in_grid); end
title(axL, sprintf('Live EMG — %s per grid (stack spacing auto-scaled)', lm));
xlim(axL,[-liveSec 0]); ylim(axL,[-0.7 nGrids-0.3]);

%% ========================= STATE =========================================
ring     = zeros(n_emg, ringN);
liveBuf  = zeros(nGrids, liveN);
nTotal   = 0;                 % EMG samples received since streaming started
trigPrev = [];  auxPrev = [];
lastTrig8k = -inf;
pend = [];  pendRec = false;  % pending trigger awaiting post-window data
nShown = 0;

recording = false;  recStartIdx = 0;
recEmg = {}; recAux = {}; recTrig = {};
trig_idx_rec = []; trig_t_rec = []; epochCell = {}; epoch_idx_rec = [];

render_interval = 0.075; t_render = tic; warnedLag = false;
quitFlag = false;
disp('Running. R = record/stop, T = test trigger, C = clear, Q = quit.');

%% ========================= MAIN LOOP =====================================
try
    while ~quitFlag && ishandle(fig)

        while tcpSocket.NumBytesAvailable < bytesPerBlock && ishandle(fig)
            pause(0.001);
        end
        if ~ishandle(fig), break; end

        [Demg, Daux, trig8k] = readBlockCMAP(tcpSocket, PacketSize1Block, blockPeriods500, ...
            Ptr_IN, nGrids, mult, accMult, blockSamples, emg_channels, ConvFact);

        nBefore = nTotal;
        nTotal  = nTotal + blockSamples;

        ring    = [ring(:, blockSamples+1:end), Demg];
        liveNew = zeros(nGrids, blockSamples);
        for g = 1:nGrids
            gRows = (g-1)*64 + (1:64);
            if strcmp(live_mode,'mean')
                liveNew(g,:) = mean(Demg(gRows,:), 1);
            else
                liveNew(g,:) = Demg(gRows(live_chan_in_grid), :);
            end
        end
        liveBuf = [liveBuf(:, blockSamples+1:end), liveNew];

        if recording
            recEmg{end+1}  = Demg;      %#ok<SAGROW>
            recAux{end+1}  = Daux;      %#ok<SAGROW>
            recTrig{end+1} = trig8k;    %#ok<SAGROW>
        end

        % ---------- trigger edge detection ----------
        switch trig_source
            case 'bnc'
                if isempty(trigPrev), trigPrev = trig8k(1); end
                d = diff([trigPrev, trig8k]);
                if strcmp(trig_edge,'rising'), edges8k = find(d == 1); else, edges8k = find(d == -1); end
                trigPrev = trig8k(end);
            case 'aux'
                a = double(Daux(aux_trig_row,:));
                if isempty(auxPrev), auxPrev = a(1); end
                d = diff([auxPrev, a]);
                if strcmp(trig_edge,'rising'), k = find(d > aux_trig_step); else, k = find(d < -aux_trig_step); end
                edges8k = (k-1)*decim + 1;
                auxPrev = a(end);
            otherwise
                error('trig_source must be ''bnc'' or ''aux''.');
        end

        for e = edges8k
            g8k = nBefore*decim + e;                 % global 8 kHz sample index of the edge
            if g8k - lastTrig8k < dead8k, continue; end
            lastTrig8k = g8k;
            pend    = nBefore + ceil(e/decim);       % EMG sample index containing the edge
            pendRec = recording;
            if recording
                trig_idx_rec(end+1) = pend - recStartIdx;                          %#ok<SAGROW>
                trig_t_rec(end+1)   = (g8k - recStartIdx*decim - 1) / 8000;        %#ok<SAGROW>
            end
            set(axC,'Color',[1 0.97 0.85]); title(axC,'TRIGGER — collecting window...');
        end

        % ---------- freeze + show CMAP once post-trigger data has arrived ----------
        if ~isempty(pend) && nTotal >= pend + postN - 1
            col1 = (pend - preN) - (nTotal - ringN);
            if col1 >= 1
                epoch = ring(:, col1 : col1+epochN-1);
                [pk, chMax, p2p] = plot_cmap(axC, hAll, hMax, epoch, preN, t_ms, metric_start_ms);
                nShown = nShown + 1;
                set(axC,'Color','w');
                title(axC, sprintf('CMAP #%d  |  max P2P = %.3f mV (ch %d)  |  mean P2P = %.3f mV  |  window %d to +%d ms', ...
                    nShown, pk, chMax, mean(p2p), -pre_ms, post_ms));
                fprintf('CMAP #%d: max P2P %.3f mV (ch %d), mean P2P %.3f mV\n', nShown, pk, chMax, mean(p2p));
                if pendRec
                    epochCell{end+1}     = epoch;                %#ok<SAGROW>
                    epoch_idx_rec(end+1) = pend - recStartIdx;   %#ok<SAGROW>
                end
            else
                warning('Not enough pre-trigger data in buffer; trigger skipped.');
                set(axC,'Color','w');
            end
            pend = [];
        end

        % ---------- lag warning ----------
        if ~warnedLag && tcpSocket.NumBytesAvailable > 15*bytesPerBlock
            warning('Reading is falling behind the device (display lag). Close other apps / reduce plotting.');
            warnedLag = true;
        end

        % ---------- render ----------
        if toc(t_render) >= render_interval
            if recording, recStr = sprintf('REC ● %.1f s', (nTotal-recStartIdx)/sampFreq); else, recStr = 'not recording'; end
            if strcmp(trig_source,'bnc'), lvl = trig8k(end); else, lvl = NaN; end
            set(hStatus,'String',sprintf('%s   |   CMAPs shown: %d   |   trig line: %g   |   %d ch @ %d Hz', ...
                recStr, nShown, lvl, n_emg, sampFreq));
            if recording, set(hStatus,'ForegroundColor',[0.8 0 0]); else, set(hStatus,'ForegroundColor','k'); end
            lv    = liveBuf - median(liveBuf, 2);            % remove offset per grid
            scale = max(max(abs(lv), [], 2));                 % largest excursion across grids
            if scale == 0, scale = 1; end
            lv    = lv / (2.2*scale);                         % fits within +/-0.45 of its lane
            for g = 1:nGrids
                set(hLive(g), 'YData', lv(g,:) + (nGrids-g));
            end
            drawnow limitrate;
            t_render = tic;
        end

        % ---------- commands ----------
        cmd = getappdata(fig,'cmd');
        if ~isempty(cmd)
            setappdata(fig,'cmd','');
            switch cmd
                case 'r'
                    if ~recording
                        recording = true; recStartIdx = nTotal;
                        recEmg = {}; recAux = {}; recTrig = {};
                        trig_idx_rec = []; trig_t_rec = []; epochCell = {}; epoch_idx_rec = [];
                        disp('Recording started.');
                    else
                        recording = false;
                        disp('Recording stopped — saving...');
                        save_cmap(datapath, recEmg, recAux, recTrig, trig_idx_rec, trig_t_rec, epochCell, epoch_idx_rec, ...
                            t_ms, sampFreq, n_emg, nGrids, subject, study, muscle, condition, pre_ms, post_ms, ...
                            trig_source, trig_edge, auxNames);
                    end
                case 't'
                    pend = nTotal; pendRec = false;
                    set(axC,'Color',[1 0.97 0.85]); title(axC,'TEST TRIGGER — collecting window...');
                case 'c'
                    set(hAll,'XData',NaN,'YData',NaN); set(hMax,'XData',NaN,'YData',NaN);
                    title(axC,'CMAP — waiting for trigger...'); pend = [];
                    set(axC,'Color','w');
                case 'q'
                    quitFlag = true;
            end
        end
    end

    if recording
        disp('Quit while recording — saving...');
        save_cmap(datapath, recEmg, recAux, recTrig, trig_idx_rec, trig_t_rec, epochCell, epoch_idx_rec, ...
            t_ms, sampFreq, n_emg, nGrids, subject, study, muscle, condition, pre_ms, post_ms, ...
            trig_source, trig_edge, auxNames);
    end
catch ME
    stop_novecento(tcpSocket, ConfString);
    rethrow(ME);
end

%% ========================= STOP ==========================================
stop_novecento(tcpSocket, ConfString);
clear tcpSocket;
if ishandle(fig), close(fig); end
disp('Done.');


%%
%%% ---------------------------------------------
%%% FUNCTIONS
%%% ---------------------------------------------

%% cmap_key
function cmap_key(src, e)
k = lower(e.Key);
if any(strcmp(k, {'r','t','c','q'})), setappdata(src,'cmd',k); end
end

%% stop_novecento
function stop_novecento(tcpSocket, ConfString)
ConfString(1)  = bin2dec('00000000');
ConfString(15) = CRC8(ConfString, 14);
write(tcpSocket, ConfString, 'uint8');
pause(1);
end

%% clear_tcp_backlog
function clear_tcp_backlog(tcpSocket, bytesPerBlock)
avail   = tcpSocket.NumBytesAvailable;
nBlocks = floor(avail / bytesPerBlock);
if nBlocks > 0
    read(tcpSocket, nBlocks * bytesPerBlock, 'uint8');
end
end

%% readBlockCMAP
% Like readBlockNovecento but (1) NEVER drops blocks (continuous recording, stable
% sample counting) and (2) returns the TRIGGER BNC state (ACC2 bit0) at the full
% 8 kHz accessory rate instead of decimating it (so short pulses are not missed).
%   Demg   : n_emg x blockSamples  (mV)
%   Daux   : 16 x blockSamples     (int16 raw: AUX1-4, LOADCELL L/R, EXT1-10)
%   trig8k : 1 x (accMult*nPeriods500)  0/1 trigger-input state at 8 kHz
function [Demg, Daux, trig8k] = readBlockCMAP(tcpSocket, PacketSize1Block, nPeriods500, Ptr_IN, ...
    nGrids, mult, accMult, blockSamples, emg_channels, ConvFact)

Temp = read(tcpSocket, PacketSize1Block*nPeriods500, 'int16')';
Temp = reshape(Temp, PacketSize1Block, nPeriods500);

D_grids = zeros(nGrids*70, blockSamples);
for g = 1:nGrids
    rows  = Ptr_IN(g):Ptr_IN(g+1)-1;
    flat  = reshape(Temp(rows, :), 1, []);
    D_grids((g-1)*70+1 : g*70, :) = reshape(flat, 70, blockSamples);
end
Demg = D_grids(emg_channels, :) * ConvFact;

auxRows = Ptr_IN(11) : Ptr_IN(11)+16*mult-1;
Daux    = reshape(reshape(Temp(auxRows, :), 1, []), 16, blockSamples);

accRowsStart = auxRows(end) + 1;
accRows      = accRowsStart : accRowsStart + 128 - 1;
accSlice     = int16(reshape(Temp(accRows, :), 1, []));
accInt32     = typecast(accSlice, 'int32');
accChunk     = reshape(accInt32, 4, accMult*nPeriods500);     % rows = ACC1..ACC4 @ 8 kHz
acc2         = typecast(accChunk(2,:), 'uint32');
trig8k       = double(bitand(acc2, uint32(1)));               % Bit0 = TRIGGER input state
end

%% plot_cmap
function [pk, chMax, p2p] = plot_cmap(axC, hAll, hMax, epoch, preN, t_ms, metric_start_ms)
if preN > 0, base = mean(epoch(:,1:preN), 2); else, base = epoch(:,1); end
e    = epoch - base;
mIdx = t_ms >= metric_start_ms;
p2p  = max(e(:,mIdx),[],2) - min(e(:,mIdx),[],2);
[pk, chMax] = max(p2p);

n = size(e,1);
X = repmat([t_ms NaN], 1, n);          % one line object for all channels
Y = [e NaN(n,1)]';
set(hAll, 'XData', X, 'YData', Y(:)');
set(hMax, 'XData', t_ms, 'YData', e(chMax,:));

lim = max(abs(e(:,mIdx)), [], 'all') * 1.15;   % scale to post-artefact signal
if ~isfinite(lim) || lim == 0, lim = 1; end
ylim(axC, [-lim lim]);
xlim(axC, [t_ms(1) t_ms(end)]);
end

%% save_cmap
function save_cmap(datapath, recEmg, recAux, recTrig, trig_idx_rec, trig_t_rec, epochCell, epoch_idx_rec, ...
    epoch_t_ms, sampFreq, n_emg, nGrids, subject, study, muscle, condition, pre_ms, post_ms, ...
    trig_source, trig_edge, auxNames)

if isempty(recEmg), disp('Nothing recorded — not saved.'); return; end

signal.data          = cat(2, recEmg{:});             % n_emg x samples (mV)
signal.fsamp         = sampFreq;
signal.nChan         = n_emg;
signal.ngrid         = nGrids;
signal.gridname      = repmat({'BIO64HD'}, 1, nGrids);
signal.muscle        = arrayfun(@(i) sprintf('Muscle%d',i), 1:nGrids, 'UniformOutput', false);
signal.auxiliary     = cat(2, recAux{:});             % 16 x samples, raw int16 counts
signal.auxiliaryname = auxNames;

cmap.trig_source       = trig_source;
cmap.trig_edge         = trig_edge;
cmap.trig8k            = logical(cat(2, recTrig{:})); % trigger input state @ 8 kHz
cmap.trigger_sample    = trig_idx_rec;                % EMG sample index (1-based, rel. to recording start)
cmap.trigger_time_s    = trig_t_rec;                  % seconds from recording start (8 kHz resolution)
cmap.pre_ms            = pre_ms;
cmap.post_ms           = post_ms;
cmap.epoch_time_ms     = epoch_t_ms;
cmap.epoch_trigger_sample = epoch_idx_rec;
if isempty(epochCell)
    cmap.epochs = zeros(n_emg, numel(epoch_t_ms), 0);
else
    cmap.epochs = cat(3, epochCell{:});               % n_emg x time x nTriggers, mV (not baseline-corrected)
end

fname = sprintf('%s_%s_%s_CMAP_%s_%s.mat', study, subject, muscle, condition, datestr(now,'yyyymmdd_HHMMSS'));
save(fullfile(datapath, fname), 'signal', 'cmap', '-v7.3');
fprintf('Saved %s  (%d samples, %d triggers, %d epochs)\n', fname, size(signal.data,2), ...
    numel(trig_idx_rec), size(cmap.epochs,3));
end
