% plotcmap

fs   = signal.fsamp;
pre  = round(cmap.pre_ms/1000*fs);
post = round(cmap.post_ms/1000*fs);
t    = cmap.epoch_time_ms;

k   = 2;                                   % which trigger
idx = cmap.trigger_sample(k);
seg = signal.data(:, idx-pre : idx+post-1);
seg = seg - mean(seg(:,1:pre), 2);         % baseline-correct

plot(t, seg', 'Color',[0.6 0.6 0.6]); xline(0,'k--');
xlabel('ms from trigger'); ylabel('mV');