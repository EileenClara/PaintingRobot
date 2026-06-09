function rpy = tr2rpy(T, varargin)
%TR2RPY shim — 4x4 变换矩阵或 SE3 转 RPY 角
    if isa(T, 'SE3')
        T = T.T;
    end
    R = T(1:3, 1:3);
    if abs(R(3,1)) < 1 - 1e-9
        pitch = atan2(-R(3,1), sqrt(R(1,1)^2 + R(2,1)^2));
        if abs(pitch) > pi/2 - 1e-6
            % 万向锁
            yaw   = 0;
            pitch = sign(pitch) * pi/2;
            roll  = atan2(-R(1,2), R(2,2));
        else
            yaw   = atan2(R(2,1), R(1,1));
            roll  = atan2(R(3,2), R(3,3));
        end
    else
        roll  = atan2(-R(1,2), R(2,2));
        pitch = sign(R(3,1)) * pi/2;
        yaw   = 0;
    end
    rpy = [roll, pitch, yaw];
end
