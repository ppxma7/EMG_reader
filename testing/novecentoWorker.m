function novecentoWorker(dataQ, cfg)
% novecentoWorker  Owns the Novecento+ TCP socket (runs on a parallel worker).
%
% Called by experiment_novecento_upgrade.m via parfeval. It:
%   1. creates a command queue and sends it to the client
%   2. connects, requests probe config, and sends Settings to the client
%   3. waits for a 'start' message, writes ConfString, then streams blocks
%   4. forwards every parsed block (int32 matrix) to the client via dataQ
%   5. executes 'write' commands (trigger high/low) and 'stop'
%
% Blocks are read whole and in order, so TCP block alignment can never be
% broken and no data is ever dropped here (the old "drain backlog" is gone).
%
% Messages to client: numeric matrix = data block; struct with .type =
% 'log' | 'probe' | 'started' | 'error'; PollableDataQueue = command queue.

cmdQ = parallel.pool.PollableDataQueue;
send(dataQ, cmdQ);

tcp = [];
try
    tcp = tcpclient(cfg.ip, cfg.port);
    tcp.ByteOrder = "little-endian";
    tcp.Timeout   = 100;
    send(dataQ, struct('type','log','text','Worker: connected to Novecento+'));

    pause(1);
    flush(tcp);

    % ---- hardware config request (same retry logic as before) ----
    Settings = [];
    for attempt = 1:cfg.maxRetries
        flush(tcp);
        write(tcp, cfg.probeCmd, 'uint8');
        t0 = tic;
        while tcp.NumBytesAvailable < 20
            pause(0.01);
            if toc(t0) > 10
                error('Timeout waiting for hardware config reply.');
            end
        end
        Settings = read(tcp, 20, 'uint8')';
        if any(Settings(2:11) == cfg.bioCode)
            break;
        end
        if attempt == cfg.maxRetries
            send(dataQ, struct('type','log','text', ...
                sprintf('WARNING: no BIO64HD reported after %d attempts, proceeding anyway.', cfg.maxRetries)));
        end
        pause(0.5);
    end
    send(dataQ, struct('type','probe','Settings',double(Settings)));

    % ---- wait for start (or stop) from the client ----
    msg = [];
    t0 = tic;
    while isempty(msg)
        [m, ok] = poll(cmdQ, 1);
        if ok && isstruct(m)
            if strcmp(m.type,'start')
                msg = m;
            elseif strcmp(m.type,'stop')
                return;
            end
        end
        if isempty(msg) && toc(t0) > 300
            error('Timed out waiting for start command.');
        end
    end

    PacketSize1Block = msg.PacketSize1Block;
    nPeriods500      = msg.nPeriods500;
    Ptr_IN           = msg.Ptr_IN;
    nGrids           = msg.nGrids;
    mult             = msg.mult;
    accMult          = msg.accMult;
    blockSamples     = msg.blockSamples;
    bytesPerBlock    = msg.bytesPerBlock;
    nRows            = nGrids*70 + 16 + 4;

    tcp.InputBufferSize = bytesPerBlock * 100;

    write(tcp, double(msg.ConfString), 'uint8');
    pause(0.2);
    % discard initial whole blocks (keeps block alignment)
    nb = floor(tcp.NumBytesAvailable / bytesPerBlock);
    if nb > 0
        read(tcp, nb * bytesPerBlock, 'uint8');
    end
    send(dataQ, struct('type','started'));

    % ---- streaming loop ----
    running = true;
    while running
        % commands (trigger writes, stop)
        [cmd, ok] = poll(cmdQ, 0);
        while ok
            if isstruct(cmd)
                switch cmd.type
                    case 'write'
                        write(tcp, double(cmd.bytes), 'uint8');
                    case 'stop'
                        write(tcp, double(cmd.bytes), 'uint8');
                        pause(1);
                        running = false;
                end
            end
            if ~running, break; end
            [cmd, ok] = poll(cmdQ, 0);
        end
        if ~running, break; end

        if tcp.NumBytesAvailable >= bytesPerBlock
            Temp = read(tcp, PacketSize1Block*nPeriods500, 'int16')';
            Temp = reshape(Temp, PacketSize1Block, nPeriods500);

            D = zeros(nRows, blockSamples, 'int32');
            for g = 1:nGrids
                rows = Ptr_IN(g):Ptr_IN(g+1)-1;
                D((g-1)*70+1 : g*70, :) = int32(reshape(Temp(rows,:), 70, blockSamples));
            end

            auxRows = Ptr_IN(11) : Ptr_IN(11) + 16*mult - 1;
            D(nGrids*70+1 : nGrids*70+16, :) = int32(reshape(Temp(auxRows,:), 16, blockSamples));

            accRows  = auxRows(end)+1 : auxRows(end)+128;
            accSlice = int16(reshape(Temp(accRows,:), 1, []));
            accInt32 = typecast(accSlice, 'int32');
            accChunk = reshape(accInt32, 4, accMult*nPeriods500);
            decim    = accMult / mult;
            D(nGrids*70+17 : end, :) = accChunk(:, decim:decim:end);

            send(dataQ, D);
        else
            pause(0.0005);
        end
    end

catch ME
    send(dataQ, struct('type','error','text',getReport(ME,'basic')));
end
clear tcp;
end
