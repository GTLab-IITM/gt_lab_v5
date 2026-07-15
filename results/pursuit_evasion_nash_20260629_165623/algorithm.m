function [U, done, reason] = pursuit_evasion_nash(X, roles, params, t) %#ok<INUSL>
% pursuit_evasion_nash — role-aware gradient method.
%   Pursuers → nearest evader (gradient attraction).
%   Evaders  → away from nearest pursuer (gradient repulsion).
%   Neutrals → swarm centroid.
%
% Termination: capture — any pursuer within capture_radius of any evader.
%
% Self-validates its own params on first call.

    [~, N] = size(X);
    U = zeros(2, N);
    done = false;
    reason = '';

    % Self-validation
    required = {'gains','termination'};
    for k = 1:numel(required)
        if ~isfield(params, required{k})
            done = true;
            reason = sprintf('param_error: %s missing', required{k});
            return;
        end
    end
    gains = params.gains;
    term = params.termination;
    if ~isfield(term,'capture_radius') || ...
       ~isfield(term,'capturer_roles') || ~isfield(term,'target_roles')
        done = true;
        reason = 'param_error: termination missing capture_radius/capturer_roles/target_roles';
        return;
    end

    Kp = getfield_or(gains, 'pursuer', 0.40);
    Ke = getfield_or(gains, 'evader',  0.50);
    Kn = getfield_or(gains, 'neutral', 0.20);

    % Identify role subsets (cell arrays of role strings)
    cap_roles = as_cell(term.capturer_roles);
    tgt_roles = as_cell(term.target_roles);

    pursuers = find(ismember(roles, cap_roles));
    evaders  = find(ismember(roles, tgt_roles));
    others   = setdiff(1:N, [pursuers, evaders]);

    % ── Pursuers: gradient toward nearest evader ────────────────────────
    for ip = pursuers
        if isempty(evaders); continue; end
        deltas = X(1:2, evaders) - X(1:2, ip);
        dists  = vecnorm(deltas, 2, 1);
        [~, j] = min(dists);
        d = dists(j);
        if d > 1e-3
            U(:, ip) = Kp * deltas(:, j) / d;
        end
    end

    % ── Evaders: gradient away from nearest pursuer ─────────────────────
    for ie = evaders
        if isempty(pursuers); continue; end
        deltas = X(1:2, ie) - X(1:2, pursuers);
        dists  = vecnorm(deltas, 2, 1);
        [~, j] = min(dists);
        d = dists(j);
        if d > 1e-3
            U(:, ie) = Ke * deltas(:, j) / d;
        end
    end

    % ── Others: toward centroid ─────────────────────────────────────────
    if ~isempty(others)
        centroid = mean(X(1:2, :), 2);
        for io = others
            delta = centroid - X(1:2, io);
            if norm(delta) > 1e-3
                U(:, io) = Kn * delta;
            end
        end
    end

    % ── Capture check ───────────────────────────────────────────────────
    rc = term.capture_radius;
    for ip = pursuers
        for ie = evaders
            d = norm(X(1:2, ip) - X(1:2, ie));
            if d < rc
                done = true;
                reason = sprintf('capture: tb3_%d→tb3_%d d=%.3fm r=%.2f', ...
                                 ip, ie, d, rc);
                return;
            end
        end
    end
end


function v = getfield_or(s, fld, dflt)
    if isfield(s, fld); v = s.(fld); else; v = dflt; end
end

function c = as_cell(x)
    if iscell(x); c = x; elseif ischar(x) || isstring(x); c = {char(x)};
    else; c = {}; end
end
