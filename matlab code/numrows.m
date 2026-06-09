function n = numrows(M)
%NUMROWS RVCT 缺的 numrows shim — 返回矩阵行数
    if isempty(M)
        n = 0;
    else
        n = size(M, 1);
    end
end
