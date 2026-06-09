function T = A(L, q)
%LINK.A 本地覆盖 — 强制把结果包成 SE3, 让后续 Ainv.t 等用法工作
%
% RVCT v10.4 的 Link.A 文档说返回 SE3, 但实际返回 4x4 double,
% plot.m 里的 inv(L.A(0)).t 就会挂. 这里包一层 SE3 解决.

    T4 = builtin_A(L, q);   % 调原版
    T = SE3(T4);
end

function T4 = builtin_A(L, q)
% 复刻 RVCT 原版 A 的逻辑
    sa = sin(L.alpha); ca = cos(L.alpha);
    if L.flip
        q = -q + L.offset;
    else
        q = q + L.offset;
    end
    if L.isrevolute
        st = sin(q); ct = cos(q);
        d = L.d;
    else
        st = sin(L.theta); ct = cos(L.theta);
        d = q;
    end
    if L.mdh == 0
        T4 = [ ct, -st*ca,  st*sa, L.a*ct;
               st,  ct*ca, -ct*sa, L.a*st;
               0,   sa,     ca,    d;
               0,   0,      0,     1 ];
    else
        T4 = [ ct,        -st,       0,    L.a;
               st*ca,  ct*ca,    -sa,    -d*sa;
               st*sa,  ct*sa,     ca,     d*ca;
               0,         0,       0,     1 ];
    end
end
