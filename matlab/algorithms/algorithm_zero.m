function [U, done, reason] = algorithm_zero(X, roles, params, t) %#ok<INUSD>
% algorithm_zero — returns U = 0 for all robots, ignores roles entirely.
%
% Purposes:
%   1. Smoke test: validates that the entire control loop closes
%      (state flows in, zero velocity flows out, robots stay put).
%   2. Role-independence regression fixture: because this algorithm
%      does not read roles, running it with arbitrary role labels must
%      produce byte-identical output in every block EXCEPT Block E
%      (whose log differs only in the input role strings, which are
%      excluded from the regression diff).
%
% Parameters: none beyond max_duration (checked by dispatcher).

    [~, N] = size(X);
    U = zeros(2, N);
    done = false;
    reason = '';
end
