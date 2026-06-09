classdef SE3 < handle
%SE3 RVCT 兼容 shim — 把大写 SE3 调用转发到 MATLAB 自带的 se3 类
%
% MATLAB 的 spatialmath 工具箱只有 se3 (小写), RVCT 代码里都用 SE3 (大写).
% 这个 shim 桥接两者, 不影响其他用法.

    properties
        T   % 底层 4×4 齐次变换矩阵
    end

    methods
        function obj = SE3(varargin)
            if nargin == 0
                obj.T = eye(4);
            elseif nargin == 1
                v = varargin{1};
                if isa(v, 'SE3')
                    obj.T = v.T;
                elseif isempty(v)
                    obj.T = eye(4);
                elseif isnumeric(v) && isequal(size(v), [4 4])
                    obj.T = v;
                elseif isnumeric(v) && size(v,1) == 3 && size(v,2) == 3
                    obj.T = eye(4);
                    obj.T(1:3, 1:3) = v;
                else
                    obj.T = eye(4);
                    obj.T(1:3, 4) = v(:);
                end
            else
                % SE3(R, t)
                obj.T = eye(4);
                obj.T(1:3, 1:3) = varargin{1};
                obj.T(1:3, 4)   = varargin{2}(:);
            end
        end

        function v = t(obj);       v = obj.T(1:3, 4);       end
        function R = R(obj);       R = obj.T(1:3, 1:3);     end
        function T = transl(obj);  T = obj.T(1:3, 4)';      end
        function M = double(obj);  M = obj.T;               end

        function objInv = inv(obj)
            objInv = SE3(inv(obj.T));
        end

        function T2 = ctranspose(obj)
            T2 = SE3(obj.T');
        end

        function objT = transpose(obj)
            objT = SE3(obj.T.');
        end

        function tf = issym(~)
            tf = false;
        end

        function objN = trnorm(obj)
            T = obj.T;
            R = T(1:3, 1:3);
            [U, ~, V] = svd(R);
            T(1:3, 1:3) = U * V';
            objN = SE3(T);
        end

        function r = so3(obj)
            r = obj.R;
        end

        function s = char(obj)
            s = mat2str(obj.T, 4);
        end

        function disp(obj)
            disp(obj.T);
        end

        function r = mtimes(a, b)
            if isa(a, 'SE3') && isa(b, 'SE3')
                r = SE3(a.T * b.T);
            elseif isa(a, 'SE3') && isnumeric(b)
                r = SE3(a.T * b);
            elseif isnumeric(a) && isa(b, 'SE3')
                r = SE3(a * b.T);
            else
                error('SE3: mtimes not supported for these types');
            end
        end
    end

    methods (Static)
        function obj = convert(tr)
            % SE3.convert: 把各种 SE3 形式 (含 4x4 double) 统一成 SE3
            if isa(tr, 'SE3')
                obj = tr;
            elseif isnumeric(tr) && isequal(size(tr), [4 4])
                obj = SE3(tr);
            else
                obj = SE3();
            end
        end
    end
end
