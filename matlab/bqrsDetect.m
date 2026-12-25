function beat = bqrsDetect(ecgFilt)
%BQRSDETECT Port of bqrs.h (BQRS_Init/BQRS_Step) -- the deliberately simple
%   SECOND QRS detector used only as bSQI's independent witness (see
%   bqrs.h's header for why it must not share filtering/state with
%   pan_tompkins.c). Input: r.ecg_f, i.e. ECGF_Step's output
%   (ecgFilterProcess.m) -- already mains-notched, see bqrs.h's "INPUT IS
%   ALREADY MAINS-NOTCHED" note; do not re-filter here.
%
%   Returns a logical column vector, true on samples judged a beat.

    x = double(ecgFilt(:));
    n = numel(x);

    REFRACTORY_MS = 200;
    ENV_ALPHA     = 0.05;
    ENERGY_WIN    = 15;
    THR_FRACTION  = 2.5;

    d = [x(1); diff(x)];               % h->prev starts at 0.0f
    e = d .^ 2;
    energy = filter(ones(1, ENERGY_WIN), 1, e) / ENERGY_WIN;   % zero-padded ring
    env    = filter(ENV_ALPHA, [1, -(1 - ENV_ALPHA)], energy); % first-order IIR

    beat = false(n, 1);
    since_last = REFRACTORY_MS;
    for i = 1:n
        since_last = since_last + 1;
        % h->env > 1.0f: refuse to fire on pure flatline, where env ~= 0 and
        % tiny ADC jitter would otherwise cross a near-zero threshold.
        if energy(i) > THR_FRACTION * env(i) && env(i) > 1 && since_last >= REFRACTORY_MS
            beat(i) = true;
            since_last = 0;
        end
    end
end
