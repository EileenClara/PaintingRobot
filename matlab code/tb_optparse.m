function varargout = tb_optparse(defaults, varargin)
%TB_OPTPARSE 本地修复版 — 解决 RVCT v10.4 的三层 bug
%
% Bug 1: Link/SerialLink 用 tb_optparse(opt, varargin) 调用, varargin 是
%         cell 又被当 varargin 接, 多套一层. 修: 解包.
% Bug 2: enum 默认 ({}, 'revolute', ...) 赋给 struct 字段后, Link.m 里
%         `if opt.type` 报 "无法将 cell 转 logical". 修: 归一化为标量.
% Bug 3: SerialLink 的第一个参数可能是 Link 数组 (不是 name/value),
%         应当作为"剩余 args"返回. 修: 跳过开头的非字符串参数.

    % ---- 1. 解包多套的一层 cell (RVCT bug 1) ----
    %    Link/SerialLink/teach 都会把 varargin 当 cell 整体传进来, 所以总
    %    是会有多套的一层. 直接剥掉即可, 后续 extras 循环处理开头的非字符串.
    if nargin >= 2 && isscalar(varargin) && iscell(varargin{1})
        varargin = varargin{1};
    end

    % ---- 2. defaults -> struct ----
    if iscell(defaults)
        if mod(length(defaults), 2) ~= 0
            error('tb_optparse:InvalidCell', 'Default cell array must contain name/value pairs.');
        end
        if isempty(defaults)
            s = struct();
        else
            s = struct(defaults{:});
        end
    elseif isstruct(defaults)
        s = defaults;
    else
        error('tb_optparse:InvalidDefaults', 'Defaults must be a structure or cell array of name/value pairs.');
    end
    s = normalize_struct(s);

    % ---- 2.5 补 RVCT 漏声明的常用字段 (要在 step 6 校验前, 否则用户传
    %          'setopt' 之类不存在的参数会被 step 6 拒绝) ----
    missingDefaults = struct( ...
        'debug',     false, ...
        'hold',      false, ...
        'clean',     false, ...
        'movie',     [], ...
        'delay',     0.1, ...
        'jaxes',     false, ...
        'jvec',      false, ...
        'base',      true, ...
        'wrist',     true, ...
        'arrow',     true, ...
        'shadow',    true, ...
        'shading',   true, ...
        'tiles',     true, ...
        'name',      true, ...
        'joints',    true, ...
        'top',       false, ...
        'loop',      false, ...
        'raise',     false, ...
        'ortho',     false, ...
        'record',    [], ...
        'setopt',    [] ...
    );
    missFlds = fieldnames(missingDefaults);
    for k = 1:length(missFlds)
        if ~isfield(s, missFlds{k})
            s.(missFlds{k}) = missingDefaults.(missFlds{k});
        end
    end

    % ---- 3. 分离"剩余 args"和 name/value 对 ----
    %    SerialLink 习惯: 第一个参数是 Link 数组, 后面才是 name/value
    extras = {};
    if ~isempty(varargin)
        i = 1;
        while i <= length(varargin) && ~(ischar(varargin{i}) || isstring(varargin{i}))
            extras{end+1} = varargin{i};   %#ok<AGROW>
            i = i + 1;
        end
        varargin = varargin(i:end);
    end

    % ---- 4. 没有 varargin 时直接返回 ----
    if isempty(varargin)
        if nargout == 0
            return;
        elseif nargout == 1
            varargout{1} = s;
        else
            varargout = {s, extras};
        end
        return;
    end

    % ---- 5. 检查成对 ----
    if mod(length(varargin), 2) ~= 0
        % 奇数长度一般是 RVCT 自带的 'flag' 类选项 (如 plotbotopt 返回的 {'base'}).
        % 兼容: 头部或尾部单独出现的字符串当成"无值 flag"直接丢弃, 然后再校验
        if length(varargin) >= 1 && (ischar(varargin{1}) || isstring(varargin{1}))
            varargin = varargin(2:end);
        end
        if mod(length(varargin), 2) ~= 0 && length(varargin) >= 1 && ...
                (ischar(varargin{end}) || isstring(varargin{end}))
            varargin = varargin(1:end-1);
        end
        if mod(length(varargin), 2) ~= 0
            error('tb_optparse:InvalidInput', 'Optional arguments must be in name/value pairs.');
        end
    end

    % ---- 6. 逐对赋值 ----
    nPairs = length(varargin) / 2;
    for k = 1:nPairs
        name = varargin{2*k-1};
        val  = varargin{2*k};
        if ~ischar(name) && ~isstring(name)
            error('tb_optparse:InvalidName', 'Parameter name must be a string or character array.');
        end
        name = char(name);
        if ~isfield(s, name)
            validNames = strjoin(fieldnames(s), ', ');
            error('tb_optparse:UnknownParameter', 'Unknown parameter ''%s''. Valid parameters are: %s', name, validNames);
        end
        s.(name) = val;
    end

    % ---- 7. 按 nargout 打包输出 ----
    if nargout == 0
        return;
    elseif nargout == 1
        varargout{1} = s;
    else
        varargout = {s, extras};
    end
end

%--------------------------------------------------------------------------
function s = normalize_struct(s)
    if ~isstruct(s) || isempty(s)
        return;
    end
    s1 = s(1);
    flds = fieldnames(s1);
    for k = 1:length(flds)
        fld = flds{k};
        if iscell(s1.(fld))
            picked = [];
            for j = 1:numel(s)
                v = s(j).(fld);
                if iscell(v) && ~isempty(v) && ~(isscalar(v) && isempty(v{1}))
                    picked = v{1};
                    break;
                end
            end
            if isempty(picked)
                picked = [];
            end
            s1.(fld) = picked;
        end
    end
    s = s1;
end
