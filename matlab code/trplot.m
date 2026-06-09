function h = trplot(varargin)
%TRPLOT shim — RVCT 调用 trplot 画末端坐标系, 但本项目不需要
%  返回空 handle, 让 teach / plot 能跑完
    h = hgtransform('Tag', 'shim_trplot');
end
