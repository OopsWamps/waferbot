% 清除工作空间并关闭所有图形
clear all;
close all;
clc;

% 定义高度差（每个连杆之间的垂直距离）
height_diff = 0.05; % 50mm的高度差

% 创建两个旋转关节（水平平面内运动）和高度差
% 参数说明：
% 'revolute' - 旋转关节
% 'd' - 连杆偏移量（用于实现高度差）
% 'a' - 连杆长度
% 'alpha' - 连杆扭转角（设置为0表示在水平平面内运动）
% 'modified' - 使用改进的DH参数

% 关节1 - 基座旋转（第一个高度差）
L1 = Link('revolute', 'd', height_diff, 'a', 0, 'alpha', 0, 'modified');

% 关节2 - 大臂（250mm，第二个高度差）
L2 = Link('revolute', 'd', height_diff, 'a', 0.25, 'alpha', 0, 'modified');

% 关节3 - 小臂（240mm，第三个高度差）
L3 = Link('revolute', 'd', height_diff, 'a', 0.24, 'alpha', 0, 'modified');

% 创建机械臂模型
Two_dof_arm = SerialLink([L1 L2 L3], 'name', 'waferbot');

% 设置机械臂的关节限制（根据您提供的参数）
% 大臂运动范围 ±90°，小臂运动范围 ±90°
Two_dof_arm.qlim = [
    -pi/2 pi/2;    % 关节1限制 ±90°
    -pi/2 pi/2;    % 关节2限制 ±90°
    -pi/2 pi/2     % 关节3限制 ±90°（末端执行器）
];

% 设置机械臂的动力学参数（可选）
% 最大速度：大臂9rad/s，小臂15rad/s
% 最大负载：1kg

% 显示机械臂模型
Two_dof_arm.plot([0 0 0], 'workspace', [-0.6 0.6 -0.6 0.6 -0.1 0.2], ...
                 'floorlevel', -0.1);

% 启用交互式教学界面
Two_dof_arm.teach();

% 添加注释说明高度差
disp(['每个连杆之间有 ' num2str(height_diff*1000) 'mm 的垂直高度差']);

L(1).qlim=[-90,90]/180*pi; %qlim弧度限制 工作空间范围可视化

L(2).qlim=[-90,90]/180*pi;

L(3).qlim=[-120,120]/180*pi;

num=1000; %随机次数300次

P=zeros(num,3); %零矩阵（num*3行列）

for i=1:num

%最小关节角度+rand*（最大关节角度减去最小关节角度）

q1=L(1).qlim(1)+rand*(L(1).qlim(2)-L(1).qlim(1));

q2=L(2).qlim(1)+rand*(L(2).qlim(2)-L(2).qlim(1));

q3=L(3).qlim(1)+rand*(L(3).qlim(2)-L(3).qlim(1));

q=[q1 q2 q3];

T=Two_dof_arm.fkine(q);%正向运动学 求得T

Two_dof_arm.plot(q);%可显示每次机械臂的实时位置

%[x,y,z]=transl(T);

%plot3(x,y,z,'B','markersize',1);

P(i,:)=transl(T); %transl函数得出三维坐标点

end

plot3(P(:,1),P(:,2),P(:,3),'b.','markersize',1);%三维空间绘制

%axis([-1.5 1.5 -1.5 -0.5 1.5]);

hold on %保留机械臂

grid on

daspect([1 1 1]);

view([45 45]);

Two_dof_arm.plot([0 0 0 0 0]);


