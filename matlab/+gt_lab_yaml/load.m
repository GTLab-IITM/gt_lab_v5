function data = load(path)
% gt_lab_yaml.load(path)
% Minimal pure-MATLAB YAML reader sufficient for GT Lab config files.
%
% Supports: mappings (nested), scalars (int/float/bool/string),
%           flow-style mappings like { color: "#AAA", label: "X" },
%           flow-style sequences like [a, b, c] and [0.1, 0.2],
%           comments (# ...), quoted strings.
%
% Returns a struct. Nested mappings become nested structs.
%
% Not a full YAML parser. Intended ONLY for the GT Lab config files
% (sim_config.yaml, roles.yaml, robots.yaml, algorithms/*.yaml).
% For anything outside this package, use a real YAML library.
%
% Usage:
%   cfg = gt_lab_yaml.load('~/gt_lab/config/sim_config.yaml');
%   N = cfg.simulation.N_ROBOTS;

    path = char(expand_home(path));
    fid = fopen(path, 'r');
    if fid < 0
        error('gt_lab_yaml:load:cannotOpen', 'Cannot open %s', path);
    end
    raw = fread(fid, inf, 'uint8=>char')';
    fclose(fid);

    lines = splitlines(raw);
    data = struct();
    stack = {data};          % stack of structs being built
    keys  = {''};            % corresponding keys at each level
    indents = 0;

    i = 1;
    while i <= numel(lines)
        line = lines{i};
        % Strip comments (but not inside quotes — cheap implementation)
        line = strip_comment(line);
        if isempty(strtrim(line))
            i = i + 1; continue;
        end

        ind = count_leading_spaces(line);
        trimmed = strtrim(line);

        % Pop stack if dedenting
        while ind < indents(end)
            % merge top back into parent
            child = stack{end}; ckey = keys{end};
            stack(end) = []; keys(end) = []; indents(end) = [];
            stack{end}.(ckey) = child;
        end

        % Parse "key: value" or "key:" (mapping start)
        m = regexp(trimmed, '^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$', ...
                   'tokens', 'once');
        if isempty(m)
            i = i + 1; continue;
        end
        key = m{1};
        rest = strtrim(m{2});

        if isempty(rest)
            % Start a new nested mapping
            stack{end+1} = struct();
            keys{end+1}  = key;
            indents(end+1) = ind + 2;  % expect deeper indent next
        else
            val = parse_scalar_or_flow(rest);
            stack{end}.(key) = val;
        end
        i = i + 1;
    end

    % Collapse remaining stack
    while numel(stack) > 1
        child = stack{end}; ckey = keys{end};
        stack(end) = []; keys(end) = []; indents(end) = [];
        stack{end}.(ckey) = child;
    end
    data = stack{1};
end


function s = strip_comment(line)
    in_str = false; q = '';
    s = line;
    for k = 1:length(line)
        c = line(k);
        if (c == '"' || c == '''')
            if ~in_str; in_str = true; q = c;
            elseif c == q; in_str = false; end
        elseif c == '#' && ~in_str
            s = line(1:k-1); return;
        end
    end
end


function n = count_leading_spaces(s)
    n = 0;
    while n < length(s) && s(n+1) == ' '
        n = n + 1;
    end
end


function v = parse_scalar_or_flow(s)
    s = strtrim(s);
    if isempty(s); v = []; return; end

    % Flow-style mapping {a: b, c: d}
    if startsWith(s, '{') && endsWith(s, '}')
        inner = s(2:end-1);
        v = struct();
        parts = split_flow(inner, ',');
        for k = 1:numel(parts)
            kv = regexp(strtrim(parts{k}), ...
                        '^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$', ...
                        'tokens', 'once');
            if ~isempty(kv)
                v.(kv{1}) = parse_scalar_or_flow(kv{2});
            end
        end
        return;
    end

    % Flow-style sequence [a, b, c]
    if startsWith(s, '[') && endsWith(s, ']')
        inner = s(2:end-1);
        parts = split_flow(inner, ',');
        out = cell(1, numel(parts));
        numeric_ok = true;
        for k = 1:numel(parts)
            out{k} = parse_scalar_or_flow(strtrim(parts{k}));
            if ~isnumeric(out{k}) || ~isscalar(out{k})
                numeric_ok = false;
            end
        end
        if numeric_ok && ~isempty(out)
            v = cell2mat(out);
        else
            v = out;
        end
        return;
    end

    % Quoted string
    if (startsWith(s, '"') && endsWith(s, '"')) || ...
       (startsWith(s, '''') && endsWith(s, ''''))
        v = s(2:end-1);
        return;
    end

    % Booleans
    if strcmpi(s, 'true');  v = true;  return; end
    if strcmpi(s, 'false'); v = false; return; end
    if strcmpi(s, 'null') || strcmpi(s, '~'); v = []; return; end

    % Numeric?
    x = str2double(s);
    if ~isnan(x)
        v = x; return;
    end

    % Fallback: bare string
    v = s;
end


function parts = split_flow(s, delim)
    % split s by delim, but not inside nested [] or {}
    parts = {}; depth = 0; last = 1;
    for k = 1:length(s)
        c = s(k);
        if c == '[' || c == '{'
            depth = depth + 1;
        elseif c == ']' || c == '}'
            depth = depth - 1;
        elseif c == delim && depth == 0
            parts{end+1} = s(last:k-1); %#ok<AGROW>
            last = k + 1;
        end
    end
    if last <= length(s)
        parts{end+1} = s(last:end); %#ok<AGROW>
    end
end


function p = expand_home(path)
    if startsWith(path, '~')
        home = char(java.lang.System.getProperty('user.home'));
        p = fullfile(home, path(2:end));
    else
        p = path;
    end
end
