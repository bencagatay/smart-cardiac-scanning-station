function summary = runAllRecordings(recordingsDir)
%RUNALLRECORDINGS Replay every host_tool/recordings/*.csv through
%   cardiacPipeline.m (no plots) and tabulate agreement metrics, reporting
%   the WORST case across recordings, not just the average -- the same
%   validation discipline this project's own bqrs.c tuning history used
%   (a single recording is not evidence; see that file's TUNING HISTORY).
%
%   summary = RUNALLRECORDINGS() looks in ../host_tool/recordings relative
%   to this file. summary = RUNALLRECORDINGS(dir) uses a different folder.

    if nargin < 1
        recordingsDir = fullfile(fileparts(mfilename('fullpath')), '..', 'host_tool', 'recordings');
    end

    files = dir(fullfile(recordingsDir, 'recording_*.csv'));
    if isempty(files)
        error('runAllRecordings:noFiles', 'No recording_*.csv found in %s', recordingsDir);
    end

    % Steady-state metrics (excludes the first ~2s cold-start transient this
    % replay can't avoid, since these recordings don't start at MCU boot --
    % see cardiacPipeline.m's header) are the meaningful ones to compare
    % across recordings; whole-file numbers are dominated by that transient.
    nf = numel(files);
    name = strings(nf, 1);
    pctMatchedSs = zeros(nf, 1);
    bpRmseSs = zeros(nf, 1);
    bpmMaeSs = zeros(nf, 1);
    sqiMae = zeros(nf, 1);
    flagsAgree = zeros(nf, 1);
    hrvSdnnMaeSs = zeros(nf, 1);

    for k = 1:nf
        f = fullfile(files(k).folder, files(k).name);
        r = cardiacPipeline(f, 'Plot', false);
        name(k) = string(r.recording);
        pctMatchedSs(k) = r.metrics.pct_logged_matched_ss;
        bpRmseSs(k)     = r.metrics.bp_rmse_ss;
        bpmMaeSs(k)     = r.metrics.bpm_mae_ss;
        sqiMae(k)       = r.metrics.sqi_mae;
        flagsAgree(k)   = r.metrics.flags_bit_agreement_pct_ss;
        hrvSdnnMaeSs(k) = r.metrics.hrvlog_sdnn_mae_ss;
    end

    summary = table(name, pctMatchedSs, bpRmseSs, bpmMaeSs, sqiMae, flagsAgree, hrvSdnnMaeSs, ...
        'VariableNames', {'recording', 'pct_beats_matched_ss', 'bp_rmse_ss', 'bpm_mae_ss', ...
                           'sqi_mae', 'flags_agree_pct', 'hrv_sdnn_mae_ss'});

    fprintf('\n=== Summary across %d recordings (steady-state) ===\n', nf);
    disp(summary);
    fprintf('\nWorst case (not average -- see this function''s header):\n');
    fprintf('  beat match %%   min = %.1f%%  (%s)\n', min(pctMatchedSs), name(pctMatchedSs == min(pctMatchedSs)));
    fprintf('  bp RMSE        max = %.4f  (%s)\n', max(bpRmseSs), name(bpRmseSs == max(bpRmseSs)));
    fprintf('  bpm MAE        max = %.2f   (%s)\n', max(bpmMaeSs), name(bpmMaeSs == max(bpmMaeSs)));
    fprintf('  flags agree %%  min = %.1f%%  (%s)\n', min(flagsAgree), name(flagsAgree == min(flagsAgree)));
end
