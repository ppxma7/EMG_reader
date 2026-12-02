%% emgQA_muovi_v2.m
% Live EMG QA viewer for 2x Muovi+ via SyncStation (style of Novecento v2).
% Figures: RMS heatmaps | tall waterfall per grid | single-channel (mV) | optional original waterfall
% Keys (any figure): Q = quit
%   Single-channel figure: left/right = prev/next channel, up/down = zoom y, G = switch grid
close all; clear; clc;

%% CONFIG
TCPPort      = 54320;
sampFreq     = 2000;
blockSamples = 50;
TotNumChan   = 146;
TotNumByte   = 292;
bytesPerBlock = TotNumByte * blockSamples;

nGrids       = 2;
emg_channels = [1:64, 71:134];
n_emg        = numel(emg_channels);
ConvFact     = 0.000286;                 % raw ADC -> mV

waterfall_mode = 'tall';                 % 'original' | 'tall' | 'both' | 'none'
tall_grids   = [1 2];                    % one portrait figure per grid
offset_tall  = 0.3;                      % mV spacing between channels
scale_bar_mv = 0.1;
tall_decim   = 2;
tall_figpos  = [50 50 480 950];
wf_decim     = 4;
offset_mv    = 0.3;

show_single  = true;
sc_grid      = 1;
sc_chan      = 1;
sc_ylim_mv   = 0.5;
sc_figpos    = [550 50 900 450];
rms_clim     = [0 0.2];                  % mV, heatmap colour range

N_display  = round(sampFreq*3/blockSamples)*blockSamples;   % 3 s window
t_axis     = (0:N_display-1)/sampFreq;
t_axis_sub = t_axis(1:wf_decim:end);
t_axis_tall = t_axis(1:tall_decim:end);
emg_buf    = zeros(n_emg, N_display);

show_orig = any(strcmp(waterfall_mode,{'original','both'}));
show_tall = any(strcmp(waterfall_mode,{'tall','both'}));

ElChannelMap = [52 39 26 13 1; 53 40 27 14 1; 54 41 28 15 2; 55 42 29 16 3; ...
                56 43 30 17 4; 57 44 31 18 5; 58 45 32 19 6; 59 46 33 20 7; ...
                60 47 34 21 8; 61 48 35 22 9; 62 49 36 23 10; 63 50 37 24 11; ...
                64 51 38 25 12];
map_mask = (ElChannelMap >= 1 & ElChannelMap <= 64);
map_idx  = ElChannelMap; map_idx(~map_mask) = 1;

%% CONNECT
ConfString    = zeros(18,1);
ConfString(1) = 2*2 + 1;
ConfString(2) = (5-1)*16 + 1*8 + 0*2 + 1;
ConfString(3) = (6-1)*16 + 1*8 + 0*2 + 1;
ConfString(4) = CRC8(ConfString, 3);

tcpSocket = tcpclient('192.168.76.1', TCPPort);
tcpSocket.InputBufferSize = TotNumChan * sampFreq * 3;
write(tcpSocket, ConfString(1:4), 'uint8');
fprintf('Connected. Streaming EMG QA... (Q = quit)\n');
pause(0.5); flush(tcpSocket);

keyfcn = @(src,e) guidata(src, setfield(guidata(src),'pressed',e.Key));
figs = [];

%% FIG 1: RMS heatmaps
grid_fig = figure('Color','k','Name','Grid RMS — Q to quit','MenuBar','none','ToolBar','none');
ax_g = gobjects(nGrids,1); h_img = gobjects(nGrids,1);
for g = 1:nGrids
    ax_g(g)  = subplot(1,nGrids,g);
    h_img(g) = imagesc(ax_g(g), zeros(13,5));
    set(ax_g(g),'Color','k','XColor','w','YColor','w');
    colormap(ax_g(g),'plasma'); colorbar(ax_g(g)); clim(ax_g(g),rms_clim);
    axis(ax_g(g),'equal','tight');
    xlabel(ax_g(g),'Column','Color','w'); ylabel(ax_g(g),'Row','Color','w');
    title(ax_g(g),sprintf('Muovi %d RMS (mV)',g),'Color','w');
end
guidata(grid_fig,struct('pressed','')); set(grid_fig,'KeyPressFcn',keyfcn);
figs(end+1) = grid_fig;

%% FIG 2: original waterfall (optional)
if show_orig
    wf_fig = figure('Color','k','Name','Waterfall — Q to quit','MenuBar','none','ToolBar','none');
    h_wf = gobjects(n_emg,1);
    for g = 1:nGrids
        axw = subplot(1,nGrids,g); hold(axw,'on');
        set(axw,'Color','k','XColor','w','YColor','w');
        xlim(axw,[0 t_axis(end)]); ylim(axw,[-offset_mv 64*offset_mv]);
        xlabel(axw,'Time (s)','Color','w'); ylabel(axw,'Channel','Color','w');
        title(axw,sprintf('Muovi %d — traces',g),'Color','w');
        co = (g-1)*64;
        for k = 1:64
            h_wf(co+k) = plot(axw,t_axis_sub,zeros(size(t_axis_sub))+(k-1)*offset_mv, ...
                'Color',[0.4 0.8 0.4],'LineWidth',0.3);
        end
        yticks(axw,(0:8:63)*offset_mv); yticklabels(axw,string((co+1):8:(co+64)));
    end
    guidata(wf_fig,struct('pressed','')); set(wf_fig,'KeyPressFcn',keyfcn);
    figs(end+1) = wf_fig;
end

%% FIG 3: tall waterfalls
h_tall = cell(nGrids,1);
if show_tall
    for g = tall_grids(:)'
        f = figure('Color','k','Name',sprintf('Muovi %d tall — Q to quit',g), ...
            'MenuBar','none','ToolBar','none','Position',tall_figpos);
        ax = axes(f); hold(ax,'on');
        set(ax,'Color','k','XColor','w','YColor','w','Box','on');
        xlim(ax,[0 t_axis(end)]); ylim(ax,[-offset_tall 64*offset_tall]);
        xlabel(ax,'Time (s)','Color','w');
        ylabel(ax,sprintf('Channel (spacing = %.2f mV)',offset_tall),'Color','w');
        title(ax,sprintf('Muovi %d',g),'Color','w');
        hh = gobjects(64,1);
        for k = 1:64
            hh(k) = plot(ax,t_axis_tall,zeros(size(t_axis_tall))+(k-1)*offset_tall, ...
                'Color',[0.4 0.8 0.4],'LineWidth',0.4);
        end
        h_tall{g} = hh;
        ks = unique([1:4:64 64]);
        yticks(ax,(ks-1)*offset_tall); yticklabels(ax,string(ks));
        xs = t_axis(end)*0.97; y0 = -offset_tall*0.9;
        plot(ax,[xs xs],[y0 y0+scale_bar_mv],'w','LineWidth',2.5);
        text(ax,xs-t_axis(end)*0.01,y0+scale_bar_mv/2,sprintf('%.2g mV',scale_bar_mv), ...
            'Color','w','HorizontalAlignment','right','FontSize',9);
        guidata(f,struct('pressed','')); set(f,'KeyPressFcn',keyfcn);
        figs(end+1) = f;
    end
end

%% FIG 4: single channel
if show_single
    sc_fig = figure('Color','k','Name','Single channel — arrows: ch/zoom, G: grid, Q: quit', ...
        'Position',sc_figpos);
    ax_sc = axes(sc_fig); hold(ax_sc,'on');
    set(ax_sc,'Color','k','XColor','w','YColor','w','XGrid','on','YGrid','on', ...
        'GridColor',[0.4 0.4 0.4],'GridAlpha',0.6,'YMinorGrid','on');
    h_sc = plot(ax_sc,t_axis,zeros(1,N_display),'Color',[0.4 0.8 0.4],'LineWidth',0.8);
    xlim(ax_sc,[0 t_axis(end)]); ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);
    xlabel(ax_sc,'Time (s)','Color','w'); ylabel(ax_sc,'Amplitude (mV)','Color','w');
    guidata(sc_fig,struct('pressed','')); set(sc_fig,'KeyPressFcn',keyfcn);
    figs(end+1) = sc_fig;
end

%% LIVE LOOP
while ~stopRequested(figs)

    if show_single
        switch guidata(sc_fig).pressed
            case 'rightarrow', sc_chan = mod(sc_chan,64)+1;
            case 'leftarrow',  sc_chan = mod(sc_chan-2,64)+1;
            case 'uparrow',    sc_ylim_mv = sc_ylim_mv/1.5; ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);
            case 'downarrow',  sc_ylim_mv = sc_ylim_mv*1.5; ylim(ax_sc,[-sc_ylim_mv sc_ylim_mv]);
            case 'g',          sc_grid = mod(sc_grid,nGrids)+1;
        end
    end
    for f = figs
        gd = guidata(f); gd.pressed = ''; guidata(f,gd);
    end

    while ~stopRequested(figs) && tcpSocket.BytesAvailable < bytesPerBlock
        pause(0.001);
    end
    if stopRequested(figs), break; end

    if tcpSocket.BytesAvailable > bytesPerBlock*5     % drop backlog
        flush(tcpSocket); continue;
    end

    Temp = fread(tcpSocket,[TotNumByte,blockSamples],'uint8');
    Temp = reshape(Temp,TotNumByte,blockSamples);
    D    = Temp(1:2:end,:)*256 + Temp(2:2:end,:);
    idx  = D >= 32768; D(idx) = D(idx) - 65536;

    blk     = double(D(emg_channels,:))*ConvFact;
    emg_buf = [emg_buf(:,blockSamples+1:end), blk];
    ch_rms  = sqrt(mean(blk.^2,2));

    if show_orig, emg_sub = emg_buf(:,1:wf_decim:end); end
    for g = 1:nGrids
        co = (g-1)*64;
        set(h_img(g),'CData',ch_rms(map_idx+co).*map_mask);
        title(ax_g(g),sprintf('Muovi %d RMS | mean = %.3f mV',g,mean(ch_rms(co+1:co+64))),'Color','w');
        if show_orig
            for k = 1:64
                set(h_wf(co+k),'YData',emg_sub(co+k,:)+(k-1)*offset_mv);
            end
        end
    end

    if show_tall
        emg_tall = emg_buf(:,1:tall_decim:end);
        for g = tall_grids(:)'
            co = (g-1)*64; hh = h_tall{g};
            for k = 1:64
                set(hh(k),'YData',emg_tall(co+k,:)+(k-1)*offset_tall);
            end
        end
    end

    if show_single
        y = emg_buf((sc_grid-1)*64+sc_chan,:);
        set(h_sc,'YData',y);
        rms_uv = sqrt(mean((y-mean(y)).^2))*1000;
        pp_uv  = (max(y)-min(y))*1000;
        title(ax_sc,sprintf('Muovi %d  Ch %d  |  RMS = %.1f \\muV  |  p-p = %.1f \\muV  |  y = \\pm%.3g mV', ...
            sc_grid,sc_chan,rms_uv,pp_uv,sc_ylim_mv),'Color','w');
    end

    drawnow limitrate;
end

%% STOP
try, write(tcpSocket,[0; CRC8(0,1)],'uint8'); catch, end
clear tcpSocket;
for f = figs, if ishandle(f), close(f); end, end
disp('EMG QA viewer stopped.');

function tf = stopRequested(figs)
    tf = false;
    for f = figs
        if ~ishandle(f) || strcmp(guidata(f).pressed,'q'), tf = true; return; end
    end
end
