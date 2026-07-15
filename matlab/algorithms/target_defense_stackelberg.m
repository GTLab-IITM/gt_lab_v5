function [U, done, reason] = target_defense_stackelberg(X, roles, params, t) %#ok<INUSL>
% target_defense_stackelberg — attacker vs. defender(s) vs. stationary target(s).
%
% Strategic structure:
%   - Attacker tries to reach ANY target while avoiding defenders.
%     u_attacker = K_att * [ toward_nearest_target  +  away_from_nearest_defender ] / 2
%   - Defender(s) pursue the attacker.
%     u_defender = K_def * ( attacker_pos - self_pos ) / ||.||
%   - Target(s) are stationary: u_target = 0.
%
% Termination (compound):
%   DEFENDER_WIN: any defender comes within defender_capture_radius of attacker.
%   ATTACKER_WIN: attacker comes within attacker_reach_radius of any target.

    [~, N] = size(X);
    U = zeros(2, N);
    done = false;
    reason = '';

    % Self-validation
    if ~isfield(params, 'gains') || ~isfield(params, 'termination')
        done = true; reason = 'param_error: gains/termination missing'; return;
    end
    t_ = params.termination;
    req = {'defender_capture_radius','attacker_reach_radius', ...
           'capturer_roles','intercept_target_roles','protected_roles'};
    for k = 1:numel(req)
        if ~isfield(t_, req{k})
            done = true;
            reason = sprintf('param_error: termination.%s missing', req{k});
            return;
        end
    end

    K_def = getfield_or(params.gains, 'defender', 0.50);
    K_att = getfield_or(params.gains, 'attacker', 0.40);

    defenders = find(ismember(roles, as_cell(t_.capturer_roles)));
    attackers = find(ismember(roles, as_cell(t_.intercept_target_roles)));
    targets   = find(ismember(roles, as_cell(t_.protected_roles)));

    % Targets stationary — leave U = 0.

    % Attackers: blend attraction-to-target with repulsion-from-defender.
    for ia = attackers
        u = [0; 0];
        if ~isempty(targets)
            dT = X(1:2, targets) - X(1:2, ia);
            dd = vecnorm(dT, 2, 1); [~, j] = min(dd); d = dd(j);
            if d > 1e-3; u = u + (dT(:, j) / d); end
        end
        if ~isempty(defenders)
            dD = X(1:2, ia) - X(1:2, defenders);
            dd = vecnorm(dD, 2, 1); [~, j] = min(dd); d = dd(j);
            if d > 1e-3; u = u + (dD(:, j) / d); end
        end
        nrm = norm(u);
        if nrm > 1e-3; u = u / nrm; end
        U(:, ia) = K_att * u;
    end

    % Defenders: chase attacker.
    for id = defenders
        if isempty(attackers); continue; end
        % For simplicity: chase the first attacker.
        ia = attackers(1);
        delta = X(1:2, ia) - X(1:2, id);
        d = norm(delta);
        if d > 1e-3
            U(:, id) = K_def * delta / d;
        end
    end

    % ── Termination checks ──────────────────────────────────────────────
    rc_def = t_.defender_capture_radius;
    rc_att = t_.attacker_reach_radius;

    for ia = attackers
        % DEFENDER_WIN: any defender within rc_def of attacker
        for id = defenders
            d = norm(X(1:2, ia) - X(1:2, id));
            if d < rc_def
                done = true;
                reason = sprintf('DEFENDER_WIN: tb3_%d intercepted tb3_%d d=%.3f', ...
                                 id, ia, d);
                return;
            end
        end
        % ATTACKER_WIN: attacker reaches any target
        for it = targets
            d = norm(X(1:2, ia) - X(1:2, it));
            if d < rc_att
                done = true;
                reason = sprintf('ATTACKER_WIN: tb3_%d reached tb3_%d d=%.3f', ...
                                 ia, it, d);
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
