function tf = isvec(v, n)
%ISVEC 修复 RVCT 缺的 isvec 函数
%   isvec(v)        -> v 是向量 (行或列, 任意长度) 时返回 true
%   isvec(v, n)     -> v 是长度为 n 的向量时返回 true

    if nargin < 2
        tf = (iscolumn(v) || isrow(v)) && ~isempty(v);
    else
        tf = ((iscolumn(v) && length(v) == n) || (isrow(v) && size(v,2) == n));
    end
end
