function n = numcols(M)
%NUMCOLS RVCT 缺的 numcols shim — 返回矩阵列数
    if isempty(M)
        n = 0;
    else
        n = size(M, 2);
    end
end
