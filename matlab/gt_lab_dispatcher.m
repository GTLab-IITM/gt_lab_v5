function gt_lab_dispatcher()
% gt_lab_dispatcher (v4.1)
%
% Persistent MATLAB listener for the GUI.
%
% Launched once by the GUI on the first Start click. Stays alive across
% experiments. On each run command, dispatches to plot_trajectories_live.
%
% v4.1 simplification:
%   - Rendezvous is no longer routed through MATLAB. The Spawn Controller
%     (ROS 2 Python node) handles pre-experiment alignment. Dispatcher
%     is now a clean run-the-algorithm-and-return loop, matching v3's
%     simplicity.
%
% Topic: /gt_lab/matlab_run (std_msgs/String, JSON payload,
%                            TRANSIENT_LOCAL durability)
%   Run:   {"op":"run", "algo":"pursuit_evasion_nash"}
%   Exit:  {"op":"exit"}
%
% The TRANSIENT_LOCAL durability ensures the run command is delivered
% even if the GUI publishes BEFORE the dispatcher subscribes (cold-start
% race condition). The dispatcher receives the cached last command the
% moment it joins the topic.

    fprintf('[gt_lab_dispatcher v4.1] starting persistent listener...\n');

    node = ros2node('/gt_lab_dispatcher');

    % Shared state via nested-function closure
    pending_algo = '';
    pending_run  = false;
    want_exit    = false;
    busy         = false;

    % Subscriber with TRANSIENT_LOCAL durability — matches the GUI's
    % publisher. Solves the first-Start race: GUI may publish before
    % this subscriber exists; the cached message is delivered on subscribe.
    sub = ros2subscriber(node, '/gt_lab/matlab_run', ...
        'std_msgs/String', @on_command, ...
        'Reliability','reliable', ...
        'Durability','transientlocal', ...
        'Depth',1); %#ok<NASGU>

    fprintf('[gt_lab_dispatcher v4.1] ready. Waiting for /gt_lab/matlab_run...\n');

    % Main loop — poll for commands at 2 Hz
    while ~want_exit
        if pending_run && ~busy
            algo = pending_algo;
            pending_run = false;

            busy = true;
            fprintf('[gt_lab_dispatcher] running: %s\n', algo);
            try
                plot_trajectories_live(algo, 'plot', false);
            catch ME
                fprintf('[gt_lab_dispatcher] ERROR in %s: %s\n', ...
                    algo, ME.message);
                for k = 1:numel(ME.stack)
                    fprintf('  at %s (line %d)\n', ...
                        ME.stack(k).name, ME.stack(k).line);
                end
            end
            busy = false;
            fprintf('[gt_lab_dispatcher] run complete. Listening...\n');
        end
        pause(0.5);
    end

    fprintf('[gt_lab_dispatcher] exit requested. Goodbye.\n');

    % ── Nested callback ─────────────────────────────────────────
    function on_command(msg)
        try
            txt = char(msg.data);
            d = jsondecode(txt);
            if ~isfield(d, 'op'); return; end

            switch d.op
                case 'run'
                    if isfield(d, 'algo') && ~isempty(d.algo)
                        if busy
                            fprintf(['[gt_lab_dispatcher] WARN: ' ...
                                'run requested while busy — ignoring\n']);
                        else
                            pending_algo = char(d.algo);
                            pending_run  = true;
                            fprintf('[gt_lab_dispatcher] queued: %s\n', ...
                                pending_algo);
                        end
                    end

                case 'exit'
                    want_exit = true;
                    fprintf('[gt_lab_dispatcher] exit signal received\n');

                otherwise
                    fprintf('[gt_lab_dispatcher] unknown op: %s\n', d.op);
            end
        catch ME
            fprintf('[gt_lab_dispatcher] callback error: %s\n', ME.message);
        end
    end
end
