function robot = build_robot(cfg)
%BUILD_ROBOT 构建 SCARA 四轴模型（3R + 1P），用于三维可视化
%   平面运动学计算走 model/ik_planar.m 的解析解（快且确定），
%   本模型仅用于 robot.plot 可视化与正运动学校验。
%   依赖：Peter Corke Robotics Toolbox for MATLAB (RTB 10.x)

if nargin < 1
    cfg = config();
end

L = link_list(cfg);
robot = SerialLink(L, 'name', 'WaferBot');
robot.qlim = [cfg.limits.qlim; cfg.limits.zlim];

%% 修正 DH 参数定义（modified DH，与文献 He et al. 2019 同构型）
    function Ls = link_list(cfg)
        Ls = [
            Revolute('d', 0,  'a', 0,          'alpha', 0, 'modified', ...
                'qlim', cfg.limits.qlim(1,:))                                    % 关节1 基座
            Revolute('d', 50, 'a', cfg.geom.L1,  'alpha', 0, 'modified', ...
                'qlim', cfg.limits.qlim(2,:))                                    % 关节2 大臂
            Revolute('d', 50, 'a', cfg.geom.L2,  'alpha', 0, 'modified', ...
                'qlim', cfg.limits.qlim(3,:))                                    % 关节3 小臂
            Prismatic('theta', 0, 'a', cfg.geom.L3, 'alpha', 0, 'modified', ...
                'qlim', cfg.limits.zlim)                                         % 关节4 Z 轴（末端长度作 a 偏置）
        ];
    end
end
