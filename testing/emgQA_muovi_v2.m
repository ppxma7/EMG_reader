%% emgQA_v2.m
% Live EMG QA viewer for 2 x Muovi+ probes.
%
% Displays:
%   1. Live traces (64 channels per probe)
%   2. Spatial RMS heatmaps (one per probe)
%   3. Tall portrait waterfalls (one per probe)
%   4. Selectable single-channel trace with RMS and peak-to-peak values
%
% Controls (from any figure):
%   Q              Quit
%   Left / Right   Previous / next channel
%   Up / Down      Zoom single-channel y-axis
%   G              Switch between probes
%
% Run BEFORE experiment_muovi6.m
%
% Updates Nov 2026 - untest

close all;
clear;
clc;

%% =========================================================================
% CONFIGURATION
% =========================================================================

TCPPort      = 54320;
sampFreq     = 2000;
blockSamples = 50;

TotNumChan    = 146;
TotNumByte    = 292;
bytesPerBlock = TotNumByte * blockSamples;

% EMG channel indices in the incoming Muovi stream
emg_channels = [1:64, 71:134];
n_emg        = numel(emg_channels);

% Raw ADC -> mV
ConvFact = 0.000286;

%% =========================================================================
% DISPLAY OPTIONS
% =========================================================================

% Live trace
show_live = true;

% Waterfall options:
% 'original' = landscape waterfall
% 'tall'     = portrait waterfall
% 'both'     = both types
% 'none'     = no waterfall
waterfall_mode = 'tall';

% Original waterfall
wf_decim  = 4;
offset_mv = 0.3;

% Tall waterfall
tall_decim   = 2;
offset_tall  = 0.3;
scale_bar_mv = 0.1;
tall_figpos  = [50 50 480 950];

% RMS heatmaps
rms_clim = [0 0.2];

% Single-channel display
show_single = true;
sc_probe    = 1;       % Starting probe (1 or 2)
sc_chan     = 1;       % Starting channel (1-64)
sc_ylim_mv  = 0.5;
sc_figpos   = [600 100 900 450];

% Live trace window
display_seconds = 3;

%% =========================================================================
% CONFIGURATION STRING — 2 x MUOVI+ IN SLOTS 5 AND 6
% =========================================================================

ConfString    = zeros(18,1);
ConfString(1) = 2*2 + 1;
ConfString(2) = (5-1)*16 + 1*8 + 0*2 + 1;
ConfString(3) = (6-1)*16 + 1*8 + 0*2 + 1;
ConfString(4) = CRC8(ConfString,3);

%% =========================================================================
% CONNECT
% =========================================================================

tcpSocket = tcpclient('192.168.76.1', TCPPort);
tcpSocket.InputBufferSize = TotNumChan * sampFreq * 3;

write(tcpSocket, ConfString(1:4), 'uint8');

fprintf('\nConnected to SyncStation+.\n');
fprintf('Waiting for EMG stream...\n');

pause(0.5);
flush(tcpSocket);

fprintf('Streaming started.\n');
fprintf('  Sampling frequency: %d Hz\n', sampFreq);
fprintf('  Active probes:     2\n');
fprintf('  EMG channels:      %d\n', n_emg);
fprintf('  Press Q to quit.\n\n');

%% =========================================================================
% CHANNEL MAP
% =========================================================================

% 13 x 5 electrode arrangement.
% Zero represents an empty position.

ElChannelMap = [ ...
    52 39 26 13  0; ...
    53 40 27 14  1; ...
    54 41 28 15  2; ...
    55 42 29 16  3; ...
    56 43 30 17  4; ...
    57 44 31 18  5; ...
    58 45 32 19  6; ...
    59 46 33 20  7; ...
    60 47 34 21  8; ...
    61 48 35 22  9; ...
    62 49 36 23 10; ...
    63 50 37 24 11; ...
    64 51 38 25 12];

map_mask = ElChannelMap >= 1 & ElChannelMap <= 64;

map_idx = ElChannelMap;
map_idx(~map_mask) = 1;

%% =========================================================================
% DISPLAY BUFFERS
% =========================================================================

N_display = round(sampFreq * display_seconds / blockSamples) * blockSamples;

t_axis = (0:N_display-1) / sampFreq;

t_axis_sub  = t_axis(1:wf_decim:end);
t_axis_tall = t_axis(1:tall_decim:end);

emg_buf = zeros(n_emg,N_display);

%% =========================================================================
% DISPLAY FLAGS
% =========================================================================

show_orig = any(strcmp(waterfall_mode,{'original','both'}));
show_tall = any(strcmp(waterfall_mode,{'tall','both'}));

keyfcn = @keyPress;

figs = gobjects(0);

%% =========================================================================
% FIGURE 1 — LIVE EMG TRACES
% =========================================================================

live_fig = [];

if show_live

    live_fig = figure( ...
        'Color','k', ...
        'Name','Muovi EMG Live Traces — Q to quit', ...
        'MenuBar','none', ...
        'ToolBar','none', ...
        'Position',[50 500 1200 500]);

    ax_live(1) = subplot(1,2,1);
    ax_live(2) = subplot(1,2,2);

    h_live = gobjects(n_emg,1);

    for p = 1:2

        set(ax_live(p), ...
            'Color','k', ...
            'XColor','w', ...
            'YColor','w', ...
            'Box','on');

        hold(ax_live(p),'on');

        xlabel(ax_live(p),'Time (s)','Color','w');
        ylabel(ax_live(p),'Amplitude (mV)','Color','w');

        xlim(ax_live(p),[0 t_axis(end)]);
        ylim(ax_live(p),[-0.5 0.5]);

        for k = 1:64

            global_ch = (p-1)*64 + k;

            h_live(global_ch) = plot( ...
                ax_live(p), ...
                t_axis, ...
                zeros(1,N_display), ...
                'Color',[0.4 0.8 0.4], ...
                'LineWidth',0.3);

        end

    end

    title(ax_live(1),'Muovi 1','Color','w');
    title(ax_live(2),'Muovi 2','Color','w');

    guidata(live_fig,struct('pressed',''));
    set(live_fig,'KeyPressFcn',keyfcn);

    figs(end+1) = live_fig;

end

%% =========================================================================
% FIGURE 2 — SPATIAL RMS HEATMAPS
% =========================================================================

grid_fig = figure( ...
    'Color','k', ...
    'Name','Muovi RMS Heatmaps — Q to quit', ...
    'MenuBar','none', ...
    'ToolBar','none', ...
    'Position',[50 100 1000 450]);

ax_g  = gobjects(2,1);
h_img = gobjects(2,1);

for p = 1:2

    ax_g(p) = subplot(1,2,p);

    h_img(p) = imagesc(ax_g(p),zeros(13,5));

    set(ax_g(p), ...
        'Color','k', ...
        'XColor','w', ...
        'YColor','w');

    colormap(ax_g(p),parula(256));
    colorbar(ax_g(p));
    caxis(ax_g(p),rms_clim);

    axis(ax_g(p),'equal','tight');

    xlabel(ax_g(p),'Column','Color','w');
    ylabel(ax_g(p),'Row','Color','w');

    title(ax_g(p),sprintf('Muovi %d RMS',p),'Color','w');

end

guidata(grid_fig,struct('pressed',''));
set(grid_fig,'KeyPressFcn',keyfcn);

figs(end+1) = grid_fig;

%% =========================================================================
% FIGURE 3 — ORIGINAL LANDSCAPE WATERFALL
% =========================================================================

wf_fig = [];

if show_orig

    wf_fig = figure( ...
        'Color','k', ...
        'Name','Muovi EMG Waterfall — Q to quit', ...
        'MenuBar','none', ...
        'ToolBar','none', ...
        'Position',[100 100 1200 800]);

    ax_w = gobjects(2,1);
    h_wf = gobjects(n_emg,1);

    for p = 1:2

        ax_w(p) = subplot(1,2,p);
        hold(ax_w(p),'on');

        set(ax_w(p), ...
            'Color','k', ...
            'XColor','w', ...
            'YColor','w');

        xlabel(ax_w(p),'Time (s)','Color','w');
        ylabel(ax_w(p),'Channel','Color','w');

        xlim(ax_w(p),[0 t_axis(end)]);
        ylim(ax_w(p),[-offset_mv 64*offset_mv]);

        title(ax_w(p),sprintf('Muovi %d',p),'Color','w');

        for k = 1:64

            global_ch = (p-1)*64 + k;

            h_wf(global_ch) = plot( ...
                ax_w(p), ...
                t_axis_sub, ...
                zeros(size(t_axis_sub)) + (k-1)*offset_mv, ...
                'Color',[0.4 0.8 0.4], ...
                'LineWidth',0.3);

        end

        yticks(ax_w(p),(0:8:63)*offset_mv);
        yticklabels(ax_w(p),string((p-1)*64 + (1:8:64)));

    end

    guidata(wf_fig,struct('pressed',''));
    set(wf_fig,'KeyPressFcn',keyfcn);

    figs(end+1) = wf_fig;

end

%% =========================================================================
% FIGURE 4 — TALL PORTRAIT WATERFALLS
% =========================================================================

tall_fig = gobjects(0);
h_tall   = cell(2,1);

if show_tall

    for p = 1:2

        f = figure( ...
            'Color','k', ...
            'Name',sprintf('Muovi %d Tall Waterfall — Q to quit',p), ...
            'MenuBar','none', ...
            'ToolBar','none', ...
            'Position',tall_figpos);

        ax = axes(f);
        hold(ax,'on');

        set(ax, ...
            'Color','k', ...
            'XColor','w', ...
            'YColor','w', ...
            'Box','on');

        xlim(ax,[0 t_axis(end)]);
        ylim(ax,[-offset_tall 64*offset_tall]);

        xlabel(ax,'Time (s)','Color','w');
        ylabel(ax,sprintf('Channel (spacing = %.2f mV)',offset_tall), ...
            'Color','w');

        title(ax,sprintf('Muovi %d',p),'Color','w');

        hh = gobjects(64,1);

        for k = 1:64

            global_ch = (p-1)*64 + k;

            hh(k) = plot( ...
                ax, ...
                t_axis_tall, ...
                zeros(size(t_axis_tall)) + (k-1)*offset_tall, ...
                'Color',[0.4 0.8 0.4], ...
                'LineWidth',0.4);

        end

        h_tall{p} = hh;

        ks = unique([1:4:64 64]);

        yticks(ax,(ks-1)*offset_tall);
        yticklabels(ax,string(ks));

        % Vertical mV scale bar
        xs = t_axis(end)*0.97;
        y0 = -offset_tall*0.9;

        plot(ax,[xs xs], ...
            [y0 y0+scale_bar_mv], ...
            'w','LineWidth',2.5);

        text(ax, ...
            xs-t_axis(end)*0.01, ...
            y0+scale_bar_mv/2, ...
            sprintf('%.2g mV',scale_bar_mv), ...
            'Color','w', ...
            'HorizontalAlignment','right', ...
            'FontSize',9);

        guidata(f,struct('pressed',''));
        set(f,'KeyPressFcn',keyfcn);

        tall_fig(end+1) = f;
        figs(end+1) = f;

    end

end

%% =========================================================================
% FIGURE 5 — SINGLE CHANNEL VIEW
% =========================================================================

sc_fig = [];

if show_single

    sc_probe = min(max(sc_probe,1),2);
    sc_chan  = min(max(sc_chan,1),64);

    sc_fig = figure( ...
        'Color','k', ...
        'Name','Single Channel — arrows: channel/zoom, G: probe, Q: quit', ...
        'Position',sc_figpos);

    ax_sc = axes(sc_fig);
    hold(ax_sc,'on');

    set(ax_sc, ...
        'Color','k', ...
        'XColor','w', ...
        'YColor','w', ...
        'XGrid','on', ...
        'YGrid','on', ...
        'GridColor',[0.4 0.4 0.4], ...
        'GridAlpha',0.6, ...
        'XMinorGrid','off', ...
        'YMinorGrid','on');

    h_sc = plot( ...
        ax_sc, ...
        t_axis, ...
        zeros(1,N_display), ...
        'Color',[0.4 0.8 0.4], ...
        'LineWidth',0.8);

    xlim(ax_sc,[0 t_axis(end)]);
    ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);

    xlabel(ax_sc,'Time (s)','Color','w');
    ylabel(ax_sc,'Amplitude (mV)','Color','w');

    guidata(sc_fig,struct('pressed',''));
    set(sc_fig,'KeyPressFcn',keyfcn);

    figs(end+1) = sc_fig;

end

%% =========================================================================
% LIVE MAIN LOOP
% =========================================================================

fprintf('EMG QA viewer running.\n\n');

while ~stopRequested(figs)

    % ---------------------------------------------------------------------
    % KEYBOARD INPUT
    % ---------------------------------------------------------------------

    key = getPressedKey(figs);

    if strcmp(key,'q')
        break;
    end

    if show_single

        switch key

            case 'rightarrow'
                sc_chan = mod(sc_chan,64) + 1;

            case 'leftarrow'
                sc_chan = mod(sc_chan-2,64) + 1;

            case 'uparrow'
                sc_ylim_mv = max(sc_ylim_mv/1.5,0.005);
                ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);

            case 'downarrow'
                sc_ylim_mv = min(sc_ylim_mv*1.5,20);
                ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);

            case 'g'
                sc_probe = mod(sc_probe,2) + 1;

        end

    end

    % Clear key flags
    clearPressedKeys(figs);

    % ---------------------------------------------------------------------
    % DROP OLD BACKLOG, IF NECESSARY
    % ---------------------------------------------------------------------

    if tcpSocket.NumBytesAvailable > bytesPerBlock*5

        % Drop complete blocks only, preserving sample alignment.
        nDrop = floor(tcpSocket.NumBytesAvailable/bytesPerBlock)-1;

        if nDrop > 0
            read(tcpSocket,nDrop*bytesPerBlock,'uint8');
        end

    end

    % ---------------------------------------------------------------------
    % WAIT FOR A COMPLETE BLOCK
    % ---------------------------------------------------------------------

    while ~stopRequested(figs) && ...
            tcpSocket.NumBytesAvailable < bytesPerBlock

        pause(0.001);
        drawnow limitrate;

    end

    if stopRequested(figs)
        break;
    end

    % ---------------------------------------------------------------------
    % READ AND DECODE MUOVI DATA
    % ---------------------------------------------------------------------

    raw = read(tcpSocket,bytesPerBlock,'uint8');

    Temp = reshape(double(raw),TotNumByte,blockSamples);

    D = Temp(1:2:end,:)*256 + Temp(2:2:end,:);

    idx = D >= 32768;
    D(idx) = D(idx)-65536;

    % Extract 128 EMG channels and convert to mV
    blk = D(emg_channels,:) * ConvFact;

    % Update rolling display buffer
    emg_buf = [emg_buf(:,blockSamples+1:end), blk];

    % ---------------------------------------------------------------------
    % CURRENT BLOCK RMS
    % ---------------------------------------------------------------------

    ch_rms = sqrt(mean(blk.^2,2));

    % ---------------------------------------------------------------------
    % LIVE TRACE FIGURE
    % ---------------------------------------------------------------------

    if show_live

        for p = 1:2

            ch_offset = (p-1)*64;

            for k = 1:64

                global_ch = ch_offset+k;

                set(h_live(global_ch), ...
                    'YData',emg_buf(global_ch,:));

            end

            probe_data = emg_buf(ch_offset+1:ch_offset+64,:);

            mx = max(abs(probe_data(:)));
            mx = max(mx,0.05);

            ylim(ax_live(p),[-mx mx]);

            mean_rms = mean(ch_rms(ch_offset+1:ch_offset+64));

            title(ax_live(p), ...
                sprintf('Muovi %d | Mean RMS = %.3f mV',p,mean_rms), ...
                'Color','w');

        end

    end

    % ---------------------------------------------------------------------
    % RMS HEATMAPS
    % ---------------------------------------------------------------------

    for p = 1:2

        ch_offset = (p-1)*64;

        grid_rms = ch_rms(map_idx+ch_offset) .* map_mask;

        set(h_img(p),'CData',grid_rms);

        mean_rms = mean(ch_rms(ch_offset+1:ch_offset+64));

        title(ax_g(p), ...
            sprintf('Muovi %d RMS | Mean = %.3f mV',p,mean_rms), ...
            'Color','w');

    end

    % ---------------------------------------------------------------------
    % ORIGINAL WATERFALL
    % ---------------------------------------------------------------------

    if show_orig

        emg_sub = emg_buf(:,1:wf_decim:end);

        for p = 1:2

            ch_offset = (p-1)*64;

            for k = 1:64

                global_ch = ch_offset+k;

                set(h_wf(global_ch), ...
                    'YData',emg_sub(global_ch,:) + (k-1)*offset_mv);

            end

        end

    end

    % ---------------------------------------------------------------------
    % TALL WATERFALLS
    % ---------------------------------------------------------------------

    if show_tall

        emg_tall = emg_buf(:,1:tall_decim:end);

        for p = 1:2

            ch_offset = (p-1)*64;
            hh = h_tall{p};

            for k = 1:64

                set(hh(k), ...
                    'YData',emg_tall(ch_offset+k,:) + (k-1)*offset_tall);

            end

        end

    end

    % ---------------------------------------------------------------------
    % SINGLE CHANNEL
    % ---------------------------------------------------------------------

    if show_single

        global_ch = (sc_probe-1)*64 + sc_chan;

        y = emg_buf(global_ch,:);

        set(h_sc,'YData',y);

        yd = y-mean(y);

        rms_uv = sqrt(mean(yd.^2))*1000;
        pp_uv  = (max(y)-min(y))*1000;

        title(ax_sc, ...
            sprintf(['Muovi %d | Channel %d | RMS = %.1f \\muV | ' ...
                     'p-p = %.1f \\muV | Y = \\pm%.3g mV'], ...
                     sc_probe,sc_chan,rms_uv,pp_uv,sc_ylim_mv), ...
            'Color','w');

    end

    drawnow limitrate;

end

%% =========================================================================
% CLEANUP
% =========================================================================

try

    % Muovi stop command
    write(tcpSocket,[0; CRC8(0,1)],'uint8');

    pause(0.2);

catch
end

clear tcpSocket;

for f = figs

    if isgraphics(f)
        close(f);
    end

end

disp('EMG QA viewer stopped.');

%% =========================================================================
% LOCAL FUNCTIONS
% =========================================================================

function keyPress(src,e)

    if ~isgraphics(src)
        return;
    end

    gd = guidata(src);

    if isempty(gd)
        gd = struct('pressed','');
    end

    gd.pressed = e.Key;

    guidata(src,gd);

end

function tf = stopRequested(figs)

    tf = false;

    for f = figs

        if ~isgraphics(f)
            tf = true;
            return;
        end

        gd = guidata(f);

        if isstruct(gd) && isfield(gd,'pressed')

            if strcmp(gd.pressed,'q')
                tf = true;
                return;
            end

        end

    end

end

function key = getPressedKey(figs)

    key = '';

    for f = figs

        if ~isgraphics(f)
            continue;
        end

        gd = guidata(f);

        if isstruct(gd) && isfield(gd,'pressed') && ...
                ~isempty(gd.pressed)

            key = gd.pressed;
            return;

        end

    end

end

function clearPressedKeys(figs)

    for f = figs

        if ~isgraphics(f)
            continue;
        end

        gd = guidata(f);

        if isstruct(gd)
            gd.pressed = '';
            guidata(f,gd);
        end

    end

end
