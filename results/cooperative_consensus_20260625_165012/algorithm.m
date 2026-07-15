function [U, done, reason] = cooperative_consensus(X, roles, params, t) %#ok<INUSL>
% cooperative_consensus — first-order consensus to centroid.
%
% Dynamics per robot i:
%   u_i = k * (x_bar - x_i)
% where x_bar is the centroid of all robots' positions.
%
% This algorithm IGNORES roles. Any role assignment is permitted.
%
% Termination:
%   (a) Strategic early-stop: when max pairwise distance < threshold
%       for longer than dwell_time, declare consensus reached.
%   (b) Otherwise: time-based (handled by dispatcher via max_duration).

    persistent t_converge_start
    if isempty(t_converge_start); t_converge_start = -1; end

    [~, N] = size(X);
    % Self-validate params (light, since max_duration is checked by dispatcher)
    if ~isfield(params, 'gain') || ~isfield(params.gain, 'k')
        U = zeros(2, N); done = true;
        reason = 'param_error: gain.k missing in YAML';
        return;
    end
    k = params.gain.k;

    % ── Compute centroid and control ────────────────────────────────────
    centroid = mean(X(1:2, :), 2);
    U = k * (centroid - X(1:2, :));

    % ── Optional convergence-based termination ──────────────────────────
    done = false;
    reason = '';
    if isfield(params, 'termination') && ...
       isfield(params.termination, 'convergence') && ...
       isfield(params.termination.convergence, 'enabled') && ...
       params.termination.convergence.enabled

        conv = params.termination.convergence;
        spread = 0;
        for i = 1:N
            for j = i+1:N
                d = norm(X(1:2,i) - X(1:2,j));
                if d > spread; spread = d; end
            end
        end
        if spread < conv.spread_threshold
            if t_converge_start < 0
                t_converge_start = t;
            elseif (t - t_converge_start) > conv.dwell_time
                done = true;
                reason = sprintf('converged: spread=%.3fm for %.1fs', ...
                                 spread, t - t_converge_start);
                t_converge_start = -1;
            end
        else
            t_converge_start = -1;
        end
    end
end
