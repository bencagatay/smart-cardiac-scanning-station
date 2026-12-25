function filt = ecgFilterProcess(raw)
%ECGFILTERPROCESS Port of ecg_filter.h's ECGF_Step (baseline-wander DC
%   blocker + 2-stage 50 Hz mains notch), the firmware's DISPLAY/STREAM
%   path -- NOT what Pan-Tompkins detects on (see panTompkinsDetect.m).
%
%   filt = ECGFILTERPROCESS(raw) filters a raw-ADC-count column vector.
%   Compare against a recording's logged "ecg_filt" column (which the
%   firmware truncates to int16 before logging -- see cardiacPipeline.m).
%
%   FIRMWARE-VERSION NOTE: this ports the CURRENT ecg_filter.h (DC blocker
%   + notch). The notch was added in commit 4e71fd2 (2026-07-18 00:37).
%   Recordings captured before that (recording_20260717_232040 through
%   recording_20260718_001749) logged an ecg_filt column with NO notch --
%   comparing this function's output against those files' ecg_filt will
%   show a large, real, and expected mismatch shaped exactly like a 50 Hz
%   notch response (verified directly: this function's DC-blocker stage
%   ALONE matches those older files' logged column almost exactly). That
%   is a genuine firmware-revision difference, not a port bug -- pan_
%   tompkins.c's own band-pass (panTompkinsDetect.m's `bp`) never used
%   ECGF_Step at all and matches every recording regardless of this
%   boundary. Use recording_20260718_004137 or later to validate this
%   function specifically.

    raw = double(raw(:));
    n = numel(raw);
    a = 0.997;   % ECGF_HPF_POLE

    % --- Stage 1: DC blocker, y[n] = x[n]-x[n-1]+a*y[n-1] -------------------
    % Left as an explicit loop (not filter()) because ECGF_Step seeds x1 with
    % the FIRST sample before computing y[0] (h->seeded in ecg_filter.h), so
    % y[0]==0 exactly -- a default zero-initial-condition filter() would give
    % y[0]==x[0] instead, and that one-sample error would propagate through
    % every later a*y[n-1] term. The loop itself is 2 flops/sample, cheap
    % even for a several-hundred-thousand-sample recording.
    hp = zeros(n, 1);
    x1 = raw(1);
    y1 = 0.0;
    for i = 1:n
        y = raw(i) - x1 + a * y1;
        x1 = raw(i);
        y1 = y;
        hp(i) = y;
    end

    % --- Stage 2: 50 Hz mains notch, cascaded twice --------------------------
    % scipy.signal.iirnotch(50.0, Q=20.0, fs=1000.0); see ecg_filter.h. Zero
    % initial state matches ECGF_Init's memset, so this stage is exactly a
    % vectorized filter() -- no special first-sample handling in the C.
    b = [0.9922071, -1.8872900, 0.9922071];
    a2 = [1, -1.8872900, 0.9844141];
    stage1 = filter(b, a2, hp);
    filt   = filter(b, a2, stage1);
end
