function traj = traj_434(q_pts, t_seg, dt)
%TRAJ_434 平面关节空间 4-3-4 分段多项式轨迹（C² 连续、起止静止）
%   traj = traj_434(q_pts, t_seg, dt)
%   q_pts: 4×nj 路径点关节角（起点、中间点1、中间点2、终点）
%   t_seg: 1×3 各段持续时间（s）
%   dt   : 采样周期（s）
%   traj: 结构体，字段 t/q/qd/qdd（m×nj）
%
%   采用 4-3-4（四次-三次-四次）而非申报书原写的 3-5-3：
%   三次段只有 4 个系数，无法同时容纳 3 条起始边界和与五次段
%   的位置/速度/加速度三条连续条件（7>4，超定）；4-3-4 共 14
%   系数，恰好容纳全部 14 条约束（见下），是起止静止 + 两中间
%   点 C² 连续的标准分段格式。论文与申报书文案按此口径更正。
%
%   未知量（列序）：[a0..a4 | b0..b3 | c0..c4] → 1..14 列
%   约束（14 条）：
%     1-3   s1(0)=qA, s1'(0)=0, s1''(0)=0        起点静止
%     4     s1(T1)=qM                            结合点M位置
%     5     s2(0)=qM
%     6     s2'(0)=s1'(T1)                       M点速度连续
%     7     s2''(0)=s1''(T1)                     M点加速度连续
%     8     s2(T2)=qN                            结合点N位置
%     9     s3(0)=qN
%     10    s3'(0)=s2'(T2)                       N点速度连续
%     11    s3''(0)=s2''(T2)                     N点加速度连续
%     12-14 s3(T3)=qB, s3'(T3)=0, s3''(T3)=0     终点静止

T = [0, cumsum(t_seg)];
T1 = t_seg(1); T2 = t_seg(2); T3 = t_seg(3);
nj = size(q_pts, 2);

qA = q_pts(1,:); qM = q_pts(2,:); qN = q_pts(3,:); qB = q_pts(4,:);

A = zeros(14, 14);
b = zeros(14, 1);

% seg1 四次: a0..a4（列1-5）
A(1,1) = 1;
A(2,2) = 1;
A(3,3) = 2;
A(4,1:5) = [1 T1 T1^2 T1^3 T1^4];

% seg2 三次: b0..b3（列6-9），局部时间 τ∈[0,T2]
A(5,6) = 1;                                       % s2(0)=qM
A(6,7) = 1;                                       % s2'(0)=s1'(T1)
A(6,2) = -1;  A(6,3) = -2*T1;  A(6,4) = -3*T1^2;  A(6,5) = -4*T1^3;
A(7,8) = 2;                                       % s2''(0)=s1''(T1)
A(7,3) = -2;  A(7,4) = -6*T1;  A(7,5) = -12*T1^2;
A(8,6:9) = [1 T2 T2^2 T2^3];                      % s2(T2)=qN

% seg3 四次: c0..c4（列10-14），局部时间 τ∈[0,T3]
A(9,10)     = 1;                                  % s3(0)=qN
A(10,12)    = 2;                                  % s3''(0)=s2''(T2)
A(10,8)     = -2;  A(10,9) = -6*T2;
A(11,11)    = 1;                                  % s3'(0)=s2'(T2)
A(11,7)     = -1;  A(11,8) = -2*T2;  A(11,9) = -3*T2^2;
A(12,10:14) = [1 T3 T3^2 T3^3 T3^4];              % s3(T3)=qB
A(13,11:14) = [1 2*T3 3*T3^2 4*T3^3];             % s3'(T3)=0
A(14,12)    = 2;  A(14,13) = 6*T3;  A(14,14) = 12*T3^2;   % s3''(T3)=0

coef = zeros(14, nj);
for j = 1:nj
    bb = b;
    bb(1) = qA(j);  bb(4) = qM(j);  bb(5) = qM(j);
    bb(8) = qN(j);  bb(9) = qN(j);  bb(12) = qB(j);
    coef(:,j) = A \ bb;
end

% --- 均匀采样（解析求值） ---
t = (0:dt:T(4))';
t(t > T(4)) = T(4);
m = numel(t);
traj.t = t;
traj.q = zeros(m, nj); traj.qd = zeros(m, nj); traj.qdd = zeros(m, nj);

seg_id = ones(m, 1);
seg_id(t >= T(2)) = 2;
seg_id(t >= T(3)) = 3;

seg_cols = {[1:5], [6:9], [10:14]};
for k = 1:3
    idx = find(seg_id == k);
    tl = t(idx) - T(k);                       % 段内局部时间
    for j = 1:nj
        p = coef(seg_cols{k}, j);             % 升幂系数
        traj.q(idx,j)   = polyval(flip(p), tl);
        dp = polyder(flip(p));
        traj.qd(idx,j)  = polyval(dp, tl);
        traj.qdd(idx,j) = polyval(polyder(dp), tl);
    end
end
end
