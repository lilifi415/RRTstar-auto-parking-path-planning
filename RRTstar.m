clear; clc; close all;
checkRSToolboxAvailability();

%% ================= 0. 车辆参数与地图参数 =================
disp('0. 初始化车辆参数与地图尺度...');

% -------- 原始车辆参数（原始地图坐标系）--------
vehicle.RF = 450;
vehicle.RB = 100;
vehicle.W  = 300;
vehicle.WD = 0.7 * vehicle.W;
vehicle.WB = 350;
vehicle.TR = 50;
vehicle.TW = 100;
vehicle.MAX_STEER = 0.6;

% -------- 原始地图大小 --------
mapWidthRaw  = 6000;
mapHeightRaw = 8000;

% -------- 地图缩放因子 --------
scaleFactor = 0.1;

% -------- 缩放后的车辆参数（规划坐标系）--------
veh.RF = vehicle.RF * scaleFactor;
veh.RB = vehicle.RB * scaleFactor;
veh.W  = vehicle.W  * scaleFactor;
veh.WD = vehicle.WD * scaleFactor;
veh.WB = vehicle.WB * scaleFactor;
veh.TR = vehicle.TR * scaleFactor;
veh.TW = vehicle.TW * scaleFactor;
veh.MAX_STEER = vehicle.MAX_STEER;

veh.length = veh.RF + veh.RB;
veh.width  = veh.W;
veh.minTurnRadius = veh.WB / tan(veh.MAX_STEER);

% -------- 规划参数 --------
plannerParam.stepSize        = max(12, round(0.6 * veh.WB));
plannerParam.searchRadius    = max(50, round(1.6 * veh.minTurnRadius));
plannerParam.goalConnectDist = max(70, round(2.0 * veh.minTurnRadius));
plannerParam.corridorRadius  = max(round(1.3 * veh.W), round(1.0 * veh.minTurnRadius));
plannerParam.interpRes       = 1.0;
plannerParam.goalYawTol      = deg2rad(15);
plannerParam.maxIter         = 6000;

% -------- 新增：第一段末端与第二段入口的平滑连接参数 --------
plannerParam.stageConnect.triggerDist   = max(75, round(1.0 * veh.WB));   % 接近该距离后开始尝试连接
plannerParam.stageConnect.posTol        = 2.5;                            % 连接成功位置容差
plannerParam.stageConnect.yawTol        = deg2rad(10);                    % 连接成功航向容差
plannerParam.stageConnect.maxTryStep    = 14;                             % 每次连接尝试的最大局部步数
plannerParam.stageConnect.localStep     = max(6, round(0.22 * veh.WB));   % 局部RS样条推进步长
plannerParam.stageConnect.tailInterpRes = 0.8;                            % 末端插值分辨率
plannerParam.stageConnect.maxTotalLen   = max(80, round(2.4 * veh.WB));   % 连接段最大总长度

% -------- 粗栅格 A* 参数 --------
plannerParam.astarCoarseBlock   = 10;
plannerParam.coarseOccThreshold = 0.12;
plannerParam.showCoarseGrid     = true;

% -------- 引导采样参数 --------
plannerParam.goalSampleProb        = 0.10;
plannerParam.skeletonSampleProb    = 0.60;
plannerParam.localPerturbProb      = 0.20;
plannerParam.corridorRandomProb    = 0.10;

plannerParam.lookAheadDist         = max(40, round(2.5 * veh.WB));
plannerParam.skeletonPerturbRadius = max(18, round(0.8 * veh.W));
plannerParam.progressBiasGain      = 0.8;

% -------- 两段式泊车参数 --------
plannerParam.stage2.numSteerSamples      = 40;
plannerParam.stage2.exitStepLen          = 10;
plannerParam.stage2.exitMaxLen           = 500;
plannerParam.stage2.recordInterval       = 30;
plannerParam.stage2.minRecordLen         = 100;
plannerParam.stage2.maxYawChangePerStep  = 8*pi/180;
plannerParam.stage2.topK                 = 13;
plannerParam.stage2.candidateMinDist     = max(20, round(0.8 * veh.WB));
plannerParam.stage2.candidateMaxDist     = max(120, round(3.5 * veh.WB));

% -------- 第一段路径质量惩罚参数 --------
plannerParam.stage1.reversePenalty      = 3.5;
plannerParam.stage1.gearSwitchPenalty   = 200;
plannerParam.stage1.reverseStartPenalty = 100;
plannerParam.stage1.steerPenalty        = 3.0;
plannerParam.stage1.steerChangePenalty  = 8.0;
plannerParam.stage1.shortReversePenalty = 25.0;
plannerParam.stage1.shortReverseThresh  = max(10, round(0.35 * veh.WB));

% -------- 调试可视化参数 --------
visParam.showAStarProcess      = false;
visParam.aStarDrawEvery        = 40;
visParam.showCorridor          = true;
visParam.showRRTTreeRealtime   = true;
visParam.rrtDrawEvery          = 20;
visParam.showGoalConnectTry    = true;
visParam.showRejectedSamples   = true;
visParam.pauseTime             = 0.001;
visParam.showStage2Candidates  = true;

disp('缩放后的车辆参数:');
disp(veh);
disp('自动生成的规划参数:');
disp(plannerParam);

%% 1. 读取 JSON 文件并构建高精度地图
disp('1. 正在读取 JSON 文件并构建高精度地图...');
jsonStr = fileread('B02.json');
data = jsondecode(jsonStr);

sizeParts = strsplit(data.map_size, '*');
width_hr = str2double(sizeParts{1});
height_hr = str2double(sizeParts{2});

map_hr = ones(height_hr, width_hr, 'uint8');

ox = data.obstacles.ox;
oy = data.obstacles.oy;

thickness = round(0.15 * vehicle.W);

for i = 1:length(ox)
    x_center = round(ox(i));
    y_center = round(oy(i));
    x_min = max(1, x_center - thickness);
    x_max = min(width_hr, x_center + thickness);
    y_min = max(1, y_center - thickness);
    y_max = min(height_hr, y_center + thickness);
    map_hr(y_min:y_max, x_min:x_max) = 0;
end

%% 2. 地图降采样
disp('2. 正在对地图进行降采样以加速规划...');
map_small = imresize(map_hr, scaleFactor, 'nearest');

% 0 = free, 1 = obstacle
map = 1 - double(map_small);
mapSize = size(map);

%% 3. 初始化图窗与图层
fig = figure('Name', 'Planner Debug Visualization', ...
    'Position', [80, 40, 1200, 920]);
clf;
hold on; grid on; axis equal;
axis([0 mapSize(2) 0 mapSize(1)]);
set(gca, 'Color', [0.96 0.96 0.96], 'YDir', 'reverse');

[obsY, obsX] = find(map == 1);
plot(obsX, obsY, 's', 'MarkerSize', 2, ...
    'MarkerFaceColor', [0.25 0.25 0.25], 'MarkerEdgeColor', 'none');

hAStarOpen   = plot(nan, nan, '.', 'Color', [0.2 0.8 1.0], 'MarkerSize', 4);
hAStarClosed = plot(nan, nan, '.', 'Color', [0.3 0.6 1.0], 'MarkerSize', 4);
hAStarPath   = plot(nan, nan, 'g--', 'LineWidth', 2.2);

hCorridor    = plot(nan, nan, 's', 'MarkerSize', 2, ...
    'MarkerFaceColor', [0.78 0.90 1.0], 'MarkerEdgeColor', 'none');

hRRTTree     = animatedline('Color', [0.6 0.6 0.6], 'LineWidth', 0.5);
hRRTNode     = plot(nan, nan, '.', 'Color', [0.1 0.1 0.1], 'MarkerSize', 5);

hGoalTry     = animatedline('Color', [1.0 0.5 0.1], 'LineWidth', 1.0, 'LineStyle', '-');
hFinalPath   = plot(nan, nan, 'r-', 'LineWidth', 3);

hStage2Cand  = plot(nan, nan, 'mo', 'MarkerSize', 6, 'LineWidth', 1.5);
hStage2Path  = plot(nan, nan, 'm-', 'LineWidth', 2.2);
hStage2Goal  = plot(nan, nan, 'co', 'MarkerSize', 10, 'LineWidth', 2);

title('请选择起点', 'FontSize', 14);
drawnow;

%% 4. 交互式选择起点终点
validStart = false;
while ~validStart
    title('【第一步】请选择起点（白色区域）', 'FontSize', 14, 'Color', 'b');
    [sx, sy] = ginput(1);
    sx = round(sx); sy = round(sy);
    if isPointFree([sx, sy], map)
        validStart = true;
        startPos = [sx, sy];
        plot(sx, sy, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'LineWidth', 2);
    else
        disp('起点无效，请重新点击。');
    end
end

validGoal = false;
while ~validGoal
    title('【第二步】请选择最终泊车位姿位置（白色区域）', 'FontSize', 14, 'Color', 'r');
    [gx, gy] = ginput(1);
    gx = round(gx); gy = round(gy);
    if isPointFree([gx, gy], map)
        validGoal = true;
        parkGoalPos = [gx, gy];
        plot(gx, gy, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'LineWidth', 2);
    else
        disp('终点无效，请重新点击。');
    end
end

%% 5. 选择起终点航向
disp('3. 请选择起点和最终泊车位姿航向...');
title('【第三步】在起点前方点击一点，确定起点航向', 'FontSize', 14, 'Color', 'b');
[xh1, yh1] = ginput(1);
startYaw = atan2(yh1 - startPos(2), xh1 - startPos(1));

title('【第四步】在最终泊车位姿前方点击一点，确定最终泊车航向', 'FontSize', 14, 'Color', 'r');
[xh2, yh2] = ginput(1);
parkGoalYaw = atan2(yh2 - parkGoalPos(2), xh2 - parkGoalPos(1));

drawVehicle(startPos(1), startPos(2), startYaw, veh, 'g');
drawVehicle(parkGoalPos(1), parkGoalPos(2), parkGoalYaw, veh, 'r');
drawnow;
tStartTotal = tic;
%% 6. 生成第二段“开出路径”候选集合，并选第一段目标
disp('4. 正在生成第二段倒车入库候选（通过从车位开出反推）...');

reverseCandidates = generateReverseExitCandidates(parkGoalPos, parkGoalYaw, map, veh, plannerParam);

if isempty(reverseCandidates)
    title('未生成任何有效的第二段候选路径', 'Color', 'r');
    error('未生成任何有效的第二段候选路径');
end

if visParam.showStage2Candidates
    candPts = zeros(length(reverseCandidates), 2);
    for i = 1:length(reverseCandidates)
        candPts(i,:) = reverseCandidates(i).endPose(1:2);
        plot(reverseCandidates(i).path(:,1), reverseCandidates(i).path(:,2), ...
            '-', 'Color', [0.85 0.5 0.9], 'LineWidth', 1.0);
    end
    set(hStage2Cand, 'XData', candPts(:,1), 'YData', candPts(:,2));
    drawnow;
end

% 先用最终泊车位置做一次粗骨架，仅用于候选评分参考
disp('5. 正在为候选预入库位姿生成粗参考骨架...');
blockSize    = plannerParam.astarCoarseBlock;
occThreshold = plannerParam.coarseOccThreshold;

[tmpCoarseMap, tmpStartCoarse, tmpGoalCoarse, ~] = ...
    buildCoarseMap(map, startPos, parkGoalPos, blockSize, occThreshold);

[tmpPathCoarse, ~] = runSkeletonSearchVisual( ...
    tmpCoarseMap, tmpStartCoarse, tmpGoalCoarse, visParam, ...
    hAStarOpen, hAStarClosed, hAStarPath);

if isempty(tmpPathCoarse) || size(tmpPathCoarse,1) <= 1
    title('粗参考骨架生成失败', 'Color', 'r');
    error('粗参考骨架生成失败');
end

tmpPathAStar = coarsePathToFinePath(tmpPathCoarse, blockSize, mapSize, startPos, parkGoalPos);
tmpPathAStar = densify2DPath(tmpPathAStar, 3.0);

rankedIdx = rankPreParkingPoses(reverseCandidates, tmpPathAStar, parkGoalPos, map, veh);

if isempty(rankedIdx)
    title('候选预入库位姿筛选失败', 'Color', 'r');
    error('候选预入库位姿筛选失败');
end

topK = min(plannerParam.stage2.topK, length(rankedIdx));

%% 7. 逐个尝试 topK 候选，直到第一段规划成功
disp('6. 开始逐个尝试候选预入库位姿...');

goalReached = false;
bestCandIdx = [];
bestFinalPathDense = [];
bestStage2Path = [];
bestTree = [];
bestStat = [];

for trialIdx = 1:topK
    candIdx = rankedIdx(trialIdx);
    stage1GoalPose = reverseCandidates(candIdx).endPose;
    stage2Path = flipud(reverseCandidates(candIdx).path);  % 倒过来就是倒车入库路径

    goalPos = stage1GoalPose(1:2);
    goalYaw = stage1GoalPose(3);

    disp(['尝试候选 ', num2str(trialIdx), '/', num2str(topK), ...
        '，候选编号=', num2str(candIdx), ...
        '，stage1Goal=(', num2str(goalPos(1)), ',', num2str(goalPos(2)), ...
        ',', num2str(goalYaw), ')']);

    set(hStage2Goal, 'XData', goalPos(1), 'YData', goalPos(2));
    set(hStage2Path, 'XData', stage2Path(:,1), 'YData', stage2Path(:,2));
    drawVehicle(goalPos(1), goalPos(2), goalYaw, veh, 'm');
    drawnow;
    
    %% 7.1 用当前候选预入库位姿重新生成 A* 骨架
    title(sprintf('为候选 %d 生成 A* 骨架...', candIdx), 'FontSize', 13);
    drawnow;

    [coarseMap, startCoarse, goalCoarse, coarseMeta] = ...
        buildCoarseMap(map, startPos, goalPos, blockSize, occThreshold);

    if plannerParam.showCoarseGrid
        drawCoarseGrid(coarseMap, blockSize, mapSize);
        drawnow;
    end

    [pathCoarse, aStarDbg] = runSkeletonSearchVisual( ...
        coarseMap, startCoarse, goalCoarse, visParam, ...
        hAStarOpen, hAStarClosed, hAStarPath);

    if isempty(pathCoarse) || size(pathCoarse,1) <= 1
        disp(['候选 ', num2str(candIdx), ' 的 A* 骨架失败，跳过']);
        continue;
    end

    pathAStar = coarsePathToFinePath(pathCoarse, blockSize, mapSize, startPos, goalPos);
    pathAStar = densify2DPath(pathAStar, 3.0);

    [pathArcLen, totalArcLen] = computePathArcLength(pathAStar);

    set(hAStarPath, 'XData', pathAStar(:,1), 'YData', pathAStar(:,2));
    title(sprintf('候选 %d 的粗栅格 A* 完成', candIdx), 'FontSize', 13);
    drawnow;

    %% 7.2 生成采样通道 corridor
    disp('正在生成采样通道...');
    corridorRadius = plannerParam.corridorRadius;
    corridorMap = zeros(mapSize);

    for i = 1:size(pathAStar,1)
        x = pathAStar(i,1);
        y = pathAStar(i,2);
        for dx = -corridorRadius:corridorRadius
            for dy = -corridorRadius:corridorRadius
                if dx^2 + dy^2 <= corridorRadius^2
                    nx = round(x + dx);
                    ny = round(y + dy);
                    if nx > 0 && nx <= mapSize(2) && ny > 0 && ny <= mapSize(1)
                        corridorMap(ny, nx) = 1;
                    end
                end
            end
        end
    end
    corridorMap = corridorMap & ~map;

    if visParam.showCorridor
        [corrY, corrX] = find(corridorMap == 1);
        set(hCorridor, 'XData', corrX, 'YData', corrY);
        drawnow;
    end

    %% 7.3 运行第一段 RRT*
    disp('开始运行第一段 RRT*...');

    clearpoints(hRRTTree);
    clearpoints(hGoalTry);
    set(hRRTNode, 'XData', nan, 'YData', nan);
    set(hFinalPath, 'XData', nan, 'YData', nan);

    maxIter         = plannerParam.maxIter;
    stepSize        = plannerParam.stepSize;
    searchRadius    = plannerParam.searchRadius;
    turnRadius      = veh.minTurnRadius;
    goalConnectDist = plannerParam.goalConnectDist;
    goalYawTol      = plannerParam.goalYawTol;
    interpRes       = plannerParam.interpRes;

    % tree: [x, y, yaw, parent, cost, dir, steerCmd]
    % dir: 1=前进, -1=倒车, 0=根节点
    tree = [startPos(1), startPos(2), startYaw, 0, 0, 0, 0];

    % 保存每个节点对应“父节点 -> 本节点”的真实轨迹
    edgePathStore = cell(1,1);
    edgePathStore{1} = [startPos(1), startPos(2), startYaw];

    localGoalReached = false;
    goalNodeIdx = -1;

    acceptedNodeX = startPos(1);
    acceptedNodeY = startPos(2);
    acceptedCount = 0;

    stat.failSteer         = 0;
    stat.failStateInvalid  = 0;
    stat.failPathCollision = 0;
    stat.failGoalConnect   = 0;
    stat.accepted          = 0;

    for iter = 1:maxIter

        randState = sampleGuidedState(tree, pathAStar, pathArcLen, totalArcLen, ...
            goalPos, goalYaw, corridorMap, map, plannerParam, turnRadius);

        nearestIdx = findNearestNode(tree, randState, turnRadius);
        nearestState = tree(nearestIdx, 1:3);

        [newState, localPath, localBaseCost, okSteer, localDir, localSteerCmd] = ...
            steerRSLike(nearestState, randState, stepSize, turnRadius);

        if ~okSteer
            stat.failSteer = stat.failSteer + 1;
            continue;
        end

        if ~isVehicleStateValid(newState, map, corridorMap, veh)
            stat.failStateInvalid = stat.failStateInvalid + 1;
            if visParam.showRejectedSamples
                plot(newState(1), newState(2), 'rx', 'MarkerSize', 4);
            end
            continue;
        end

        if checkVehiclePathCollision(localPath, map, veh)
            stat.failPathCollision = stat.failPathCollision + 1;
            if visParam.showRejectedSamples
                plot(newState(1), newState(2), 'mx', 'MarkerSize', 4);
            end
            continue;
        end

        nearIndices = findNearNodes(tree, newState, searchRadius);

        parentDir      = tree(nearestIdx, 6);
        parentSteerCmd = tree(nearestIdx, 7);

        localMotionCost = computeStage1MotionCost( ...
            localBaseCost, localDir, parentDir, localSteerCmd, parentSteerCmd, plannerParam);

        bestParentIdx = nearestIdx;
        bestPath      = localPath;
        bestDir       = localDir;
        bestSteerCmd  = localSteerCmd;
        minCost       = tree(nearestIdx, 5) + localMotionCost;

        % 选最优父节点
        for k = 1:length(nearIndices)
            idx = nearIndices(k);
            nearState = tree(idx,1:3);

            [candState, candPath, candBaseCost, candOk, candDir, candSteerCmd] = ...
                steerRSLike(nearState, newState, stepSize, turnRadius);

            if ~candOk
                continue;
            end

            if poseDistance(candState, newState, turnRadius) > 8
                continue;
            end

            if checkVehiclePathCollision(candPath, map, veh)
                continue;
            end

            parentDir      = tree(idx, 6);
            parentSteerCmd = tree(idx, 7);

            candMotionCost = computeStage1MotionCost( ...
                candBaseCost, candDir, parentDir, candSteerCmd, parentSteerCmd, plannerParam);

            cost = tree(idx,5) + candMotionCost;
            if cost < minCost
                minCost = cost;
                bestParentIdx = idx;
                bestPath = candPath;
                bestDir = candDir;
                bestSteerCmd = candSteerCmd;
            end
        end

        newNodeIdx = size(tree,1) + 1;
        tree = [tree; newState(1), newState(2), newState(3), bestParentIdx, minCost, bestDir, bestSteerCmd];

        bestPath = orientPathToParentChild(bestPath, tree(bestParentIdx,1:3), newState);
        edgePathStore{newNodeIdx} = bestPath;

        stat.accepted = stat.accepted + 1;
        acceptedCount = acceptedCount + 1;
        acceptedNodeX(end+1) = newState(1);
        acceptedNodeY(end+1) = newState(2);

        if visParam.showRRTTreeRealtime
            parentState = tree(bestParentIdx,1:3);
            addpoints(hRRTTree, parentState(1), parentState(2));
            addpoints(hRRTTree, newState(1), newState(2));
            addpoints(hRRTTree, nan, nan);

            if mod(acceptedCount, visParam.rrtDrawEvery) == 0
                set(hRRTNode, 'XData', acceptedNodeX, 'YData', acceptedNodeY);
                title(sprintf('候选 %d 的 RRT* 搜索中... iter=%d, nodes=%d, acc=%d', ...
                    candIdx, iter, size(tree,1), stat.accepted), 'FontSize', 13);
                drawnow limitrate;
                pause(visParam.pauseTime);
            end
        end

        % 重连
        for k = 1:length(nearIndices)
            idx = nearIndices(k);
            if idx == bestParentIdx || idx == 1
                continue;
            end

            nearState = tree(idx,1:3);
            [candState, candPath, candBaseCost, candOk, candDir, candSteerCmd] = ...
                steerRSLike(newState, nearState, stepSize, turnRadius);

            if ~candOk
                continue;
            end

            if poseDistance(candState, nearState, turnRadius) > 8
                continue;
            end

            if checkVehiclePathCollision(candPath, map, veh)
                continue;
            end

            candMotionCost = computeStage1MotionCost( ...
                candBaseCost, candDir, bestDir, candSteerCmd, bestSteerCmd, plannerParam);

            newCost = minCost + candMotionCost;
            if newCost < tree(idx,5)
                tree(idx,4) = newNodeIdx;
                tree(idx,5) = newCost;
                tree(idx,6) = candDir;
                tree(idx,7) = candSteerCmd;

                candPath = orientPathToParentChild(candPath, newState, tree(idx,1:3));
                edgePathStore{idx} = candPath;
            end
        end


    % ===== 使用 MATLAB 官方 RS 连接器：接近第二段入口时尝试直接连接 =====
            poseErrToGoal = poseDistance(newState, [goalPos, goalYaw], turnRadius);
            triggerDist = min(goalConnectDist, plannerParam.stageConnect.triggerDist);

            if poseErrToGoal < triggerDist
                [goalStateCand, goalPath, goalBaseCost, okGoal, goalDir, goalSteerCmd] = ...
                    connectStage1ToStage2ByRS_MATLAB(newState, [goalPos, goalYaw], turnRadius, ...
                    plannerParam.stageConnect, map, veh);

                if visParam.showGoalConnectTry
                    addpoints(hGoalTry, newState(1), newState(2));
                    addpoints(hGoalTry, goalPos(1), goalPos(2));
                    addpoints(hGoalTry, nan, nan);
                end

                if okGoal
                    yawErr = abs(wrapToPiLocal(goalStateCand(3) - goalYaw));
                    posErr = norm(goalStateCand(1:2) - goalPos);

                    if posErr < plannerParam.stageConnect.posTol && ...
                       yawErr < plannerParam.stageConnect.yawTol

                        goalMotionCost = computeStage1MotionCostRS_MATLAB( ...
                            goalPath, goalBaseCost, goalDir, bestDir, goalSteerCmd, bestSteerCmd, plannerParam);

                        disp(['成功通过 MATLAB RS 曲线连接到候选预入库位姿，候选编号=', num2str(candIdx), ...
                            '，迭代次数=', num2str(iter)]);

                        goalNodeIdx = size(tree,1) + 1;
                        tree = [tree; goalPos(1), goalPos(2), goalYaw, newNodeIdx, ...
                            minCost + goalMotionCost, goalDir, goalSteerCmd];

                        goalPath = orientPathToParentChild(goalPath, newState, [goalPos, goalYaw]);
                        edgePathStore{goalNodeIdx} = goalPath;

                        localGoalReached = true;
                        drawnow;
                        break;
                    else
                        stat.failGoalConnect = stat.failGoalConnect + 1;
                    end
                else
                    stat.failGoalConnect = stat.failGoalConnect + 1;
                end
            end
    end
%% 7.4 如果当前候选成功，提取路径并拼接第二段
    if localGoalReached
        if goalNodeIdx < 0
            error('goalNodeIdx 无效，无法回溯第一段真实路径');
        end

        % 回溯节点链：start -> ... -> goalNodeIdx
        nodeChain = [];
        currIdx = goalNodeIdx;
        while currIdx > 0
            nodeChain = [currIdx; nodeChain];
            currIdx = tree(currIdx,4);
        end

        % 基于真实边轨迹拼接第一段
        finalPathDense = [];
        stage1PureEndIdx = 0;   % ← 新增：纯 RRT* 路径的终止索引

        for k = 2:length(nodeChain)
            thisIdx = nodeChain(k);
            segPath = edgePathStore{thisIdx};

            if isempty(segPath)
                error('节点 %d 的 edgePathStore 为空，路径回溯失败', thisIdx);
            end

            segPath = orientPathToParentChild(segPath, ...
                tree(tree(thisIdx,4),1:3), tree(thisIdx,1:3));

            % ---- 在拼接连接段之前，记录纯 RRT* 路径的末尾索引 ----
            if thisIdx == goalNodeIdx && ~isempty(finalPathDense)
                stage1PureEndIdx = size(finalPathDense, 1);
            end

            if isempty(finalPathDense)
                finalPathDense = segPath;
            else
                finalPathDense = appendPathNoDuplicate(finalPathDense, segPath);
            end
        end

        % 如果整条路径只有一段边（起点直接连接到目标），则不做平滑
        if stage1PureEndIdx == 0
            stage1PureEndIdx = size(finalPathDense, 1);
        end

        % 第二段拼接前再做一次首尾对齐
        stage2Path = orientPathToParentChild(stage2Path, [goalPos, goalYaw], [parkGoalPos, parkGoalYaw]);

        % 拼接第二段
        fullPath = appendPathNoDuplicate(finalPathDense, stage2Path);

        bestCandIdx = candIdx;
        bestFinalPathDense = fullPath;
        bestStage2Path = stage2Path;
        bestStage1PureEndIdx = stage1PureEndIdx;   % ← 新增：保存到 best 变量
        bestTree = tree;
        bestStat = stat;
        goalReached = true;
        break;
    else
        disp(['候选 ', num2str(candIdx), ' 第一段规划失败，尝试下一个候选']);
    end
end
%% 7.5 路径后处理平滑（仅第一段纯 RRT* 路径）
if goalReached
    disp('7.5 对第一段纯 RRT* 路径进行三次样条平滑...');
    disp(['  纯 RRT* 路径点数: ', num2str(bestStage1PureEndIdx), ...
          '，总路径点数: ', num2str(size(bestFinalPathDense, 1))]);

    if bestStage1PureEndIdx > 5
        % 只取纯 RRT* 部分
        stage1Path = bestFinalPathDense(1:bestStage1PureEndIdx, :);
        % 连接段 + 第二段完全保持原样
        restPath   = bestFinalPathDense(bestStage1PureEndIdx + 1 : end, :);

        % 对纯 RRT* 段做三次样条平滑
        stage1Smooth = smoothPathCubicSpline(stage1Path, veh, map, 1.5);

        % 强制平滑后的终点与连接段起点完全对齐（位置 + 航向）
        stage1Smooth(end, :) = bestFinalPathDense(bestStage1PureEndIdx, :);

        % 拼接：平滑后的第一段 + 原始连接段 + 原始第二段
        bestFinalPathDense = [stage1Smooth; restPath];

        disp(['  平滑后第一段点数: ', num2str(size(stage1Smooth, 1))]);
    else
        disp('  第一段路径过短，跳过平滑。');
    end

    disp('三次样条平滑完成。');
end
%% 8. 绘制最终结果
if goalReached
    set(hFinalPath, 'XData', bestFinalPathDense(:,1), 'YData', bestFinalPathDense(:,2));

    drawStep = max(1, round(size(bestFinalPathDense,1) / 30));
    for i = 1:drawStep:size(bestFinalPathDense,1)
        if i < size(bestFinalPathDense,1) - size(bestStage2Path,1)
            drawVehicle(bestFinalPathDense(i,1), bestFinalPathDense(i,2), bestFinalPathDense(i,3), veh, [0.1 0.4 1]);
        else
            drawVehicle(bestFinalPathDense(i,1), bestFinalPathDense(i,2), bestFinalPathDense(i,3), veh, [1 0 1]);
        end
    end

    drawVehicle(startPos(1), startPos(2), startYaw, veh, 'g');
    drawVehicle(parkGoalPos(1), parkGoalPos(2), parkGoalYaw, veh, 'r');

    title(sprintf('两段式泊车规划完成：候选=%d', bestCandIdx), 'FontSize', 14, 'Color', 'k');
    disp('两段式泊车规划成功。');
    disp(['使用候选编号: ', num2str(bestCandIdx)]);
    disp('RRT* 统计信息:');
    disp(bestStat);
else
    title('所有候选预入库位姿均规划失败，请检查候选生成或通道设置。', 'Color', 'r', 'FontSize', 14);
    disp('两段式泊车规划失败：所有候选均未成功');
end
runtimeTotal = toc(tStartTotal);

metrics = evaluatePlannerPerformance( ...
    goalReached, ...
    bestFinalPathDense, ...
    bestStage2Path, ...
    bestTree, ...
    bestStat, ...
    bestCandIdx, ...
    runtimeTotal);

disp('================ 性能评估结果 ================');
disp(metrics);
hold off;

%% ======================= 函数区 =======================

function free = isPointFree(p, map)
    x = round(p(1)); y = round(p(2));
    free = x >= 1 && x <= size(map,2) && y >= 1 && y <= size(map,1) && map(y,x) == 0;
end

function [coarseMap, startCoarse, goalCoarse, coarseMeta] = buildCoarseMap(map, startPos, goalPos, blockSize, occThreshold)
    [rows, cols] = size(map);

    coarseRows = ceil(rows / blockSize);
    coarseCols = ceil(cols / blockSize);

    coarseMap = ones(coarseRows, coarseCols);

    for r = 1:coarseRows
        for c = 1:coarseCols
            r1 = (r-1)*blockSize + 1;
            r2 = min(r*blockSize, rows);
            c1 = (c-1)*blockSize + 1;
            c2 = min(c*blockSize, cols);

            block = map(r1:r2, c1:c2);
            occRatio = nnz(block == 1) / numel(block);

            if occRatio <= occThreshold
                coarseMap(r, c) = 0;
            end
        end
    end

    startCoarse = fineToCoarse(startPos, blockSize, coarseRows, coarseCols);
    goalCoarse  = fineToCoarse(goalPos,  blockSize, coarseRows, coarseCols);

    coarseMap(startCoarse(2), startCoarse(1)) = 0;
    coarseMap(goalCoarse(2),  goalCoarse(1))  = 0;

    coarseMeta.blockSize = blockSize;
    coarseMeta.rows = coarseRows;
    coarseMeta.cols = coarseCols;
end

function pCoarse = fineToCoarse(pFine, blockSize, coarseRows, coarseCols)
    cx = ceil(pFine(1) / blockSize);
    cy = ceil(pFine(2) / blockSize);

    cx = max(1, min(coarseCols, cx));
    cy = max(1, min(coarseRows, cy));

    pCoarse = [cx, cy];
end

function pathFine = coarsePathToFinePath(pathCoarse, blockSize, mapSize, startPos, goalPos)
    if isempty(pathCoarse)
        pathFine = [];
        return;
    end

    pathFine = zeros(size(pathCoarse,1), 2);

    for i = 1:size(pathCoarse,1)
        cx = pathCoarse(i,1);
        cy = pathCoarse(i,2);

        fx = (cx - 0.5) * blockSize;
        fy = (cy - 0.5) * blockSize;

        fx = max(1, min(mapSize(2), fx));
        fy = max(1, min(mapSize(1), fy));

        pathFine(i,:) = [fx, fy];
    end

    pathFine(1,:)   = startPos;
    pathFine(end,:) = goalPos;
end

function densePath = densify2DPath(path, ds)
    if size(path,1) < 2
        densePath = path;
        return;
    end

    densePath = path(1,:);
    for i = 1:size(path,1)-1
        p1 = path(i,:);
        p2 = path(i+1,:);
        d = norm(p2 - p1);
        n = max(2, ceil(d / ds));
        for k = 2:n
            t = (k-1)/(n-1);
            p = p1 + t * (p2 - p1);
            densePath = [densePath; p];
        end
    end
end

function drawCoarseGrid(coarseMap, blockSize, mapSize)
    [coarseRows, coarseCols] = size(coarseMap);

    for r = 1:coarseRows
        y = (r-1)*blockSize + 1;
        plot([1, mapSize(2)], [y, y], '-', 'Color', [0.88 0.88 0.88], 'LineWidth', 0.5);
    end
    for c = 1:coarseCols
        x = (c-1)*blockSize + 1;
        plot([x, x], [1, mapSize(1)], '-', 'Color', [0.88 0.88 0.88], 'LineWidth', 0.5);
    end

    [obsR, obsC] = find(coarseMap == 1);
    for i = 1:length(obsR)
        cx = (obsC(i)-0.5) * blockSize;
        cy = (obsR(i)-0.5) * blockSize;
        plot(cx, cy, 'ks', 'MarkerSize', 5, 'MarkerFaceColor', [0.55 0.2 0.75], 'MarkerEdgeColor', 'none');
    end
end

function [path, dbg] = runSkeletonSearchVisual(map, startPos, goalPos, visParam, hAStarOpen, hAStarClosed, hAStarPath)
    [rows, cols] = size(map);
    sx = startPos(1); sy = startPos(2);
    gx = goalPos(1); gy = goalPos(2);

    gScore = inf(rows, cols);
    fScore = inf(rows, cols);
    inOpen = false(rows, cols);
    closed = false(rows, cols);
    parentX = zeros(rows, cols);
    parentY = zeros(rows, cols);

    dirs = [ 0  1;
             1  0;
             0 -1;
            -1  0;
             1  1;
             1 -1;
            -1  1;
            -1 -1];
    moveCost = [1;1;1;1;sqrt(2);sqrt(2);sqrt(2);sqrt(2)];

    maxNodes = rows * cols;
    openList = zeros(maxNodes, 2);
    openCount = 1;
    openList(1,:) = [sx, sy];

    gScore(sy, sx) = 0;
    fScore(sy, sx) = heuristic([sx, sy], [gx, gy]);
    inOpen(sy, sx) = true;

    found = false;
    expandCount = 0;

    while openCount > 0
        bestIdx = 1;
        bestX = openList(1,1);
        bestY = openList(1,2);
        bestF = fScore(bestY, bestX);

        for k = 2:openCount
            xk = openList(k,1);
            yk = openList(k,2);
            fk = fScore(yk, xk);
            if fk < bestF
                bestF = fk;
                bestIdx = k;
                bestX = xk;
                bestY = yk;
            end
        end

        currX = bestX;
        currY = bestY;

        openList(bestIdx,:) = openList(openCount,:);
        openCount = openCount - 1;
        inOpen(currY, currX) = false;
        closed(currY, currX) = true;
        expandCount = expandCount + 1;

        if visParam.showAStarProcess && mod(expandCount, visParam.aStarDrawEvery) == 0
            [openY, openX] = find(inOpen);
            [closedY, closedX] = find(closed);
            set(hAStarOpen, 'XData', openX, 'YData', openY);
            set(hAStarClosed, 'XData', closedX, 'YData', closedY);
            title(sprintf('A* 搜索中... expanded=%d, open=%d', expandCount, nnz(inOpen)), ...
                'FontSize', 13, 'Color', 'k');
            drawnow limitrate;
            pause(visParam.pauseTime);
        end

        if currX == gx && currY == gy
            found = true;
            break;
        end

        for i = 1:8
            nx = currX + dirs(i,1);
            ny = currY + dirs(i,2);

            if nx < 1 || nx > cols || ny < 1 || ny > rows
                continue;
            end
            if map(ny, nx) == 1
                continue;
            end
            if closed(ny, nx)
                continue;
            end

            if abs(dirs(i,1)) == 1 && abs(dirs(i,2)) == 1
                if map(currY, nx) == 1 || map(ny, currX) == 1
                    continue;
                end
            end

            tentativeG = gScore(currY, currX) + moveCost(i);

            if ~inOpen(ny, nx)
                openCount = openCount + 1;
                openList(openCount,:) = [nx, ny];
                inOpen(ny, nx) = true;
            elseif tentativeG >= gScore(ny, nx)
                continue;
            end

            parentX(ny, nx) = currX;
            parentY(ny, nx) = currY;
            gScore(ny, nx) = tentativeG;
            fScore(ny, nx) = tentativeG + heuristic([nx, ny], [gx, gy]);
        end
    end

    path = [];
    if found
        currX = gx;
        currY = gy;
        while ~(currX == sx && currY == sy)
            path = [[currX, currY]; path];
            px = parentX(currY, currX);
            py = parentY(currY, currX);
            if px == 0 && py == 0
                path = [];
                dbg = [];
                return;
            end
            currX = px;
            currY = py;
        end
        path = [[sx, sy]; path];
    end

    dbg.expandCount = expandCount;
    dbg.closedCount = nnz(closed);
end

function reverseCandidates = generateReverseExitCandidates(parkGoalPos, parkGoalYaw, map, veh, plannerParam)
    reverseCandidates = [];

    numSteerSamples = plannerParam.stage2.numSteerSamples;
    exitStepLen     = plannerParam.stage2.exitStepLen;
    exitMaxLen      = plannerParam.stage2.exitMaxLen;
    recordInterval  = plannerParam.stage2.recordInterval;
    minRecordLen    = plannerParam.stage2.minRecordLen;
    maxDeltaYaw     = plannerParam.stage2.maxYawChangePerStep;

    steerVals = linspace(-maxDeltaYaw, maxDeltaYaw, numSteerSamples);
    direction = 1;

    for i = 1:length(steerVals)
        deltaYawCmd = steerVals(i);

        currState = [parkGoalPos(1), parkGoalPos(2), parkGoalYaw];
        path = currState;
        valid = true;

        accumLen = 0;
        nextRecordLen = minRecordLen;

        nSegMax = max(2, ceil(exitMaxLen / exitStepLen));

        for k = 1:nSegMax
            localPath = simulateCarMotion(currState, direction, deltaYawCmd, exitStepLen, 1.0);
            if isempty(localPath)
                valid = false;
                break;
            end

            if checkVehiclePathCollision(localPath, map, veh)
                valid = false;
                break;
            end

            currState = localPath(end,:);
            path = [path; localPath(2:end,:)];
            accumLen = accumLen + exitStepLen;

            while accumLen >= nextRecordLen
                endPose = currState;
                distFromPark = norm(endPose(1:2) - parkGoalPos);

                if distFromPark >= plannerParam.stage2.candidateMinDist && ...
                   distFromPark <= plannerParam.stage2.candidateMaxDist && ...
                   isCandidatePoseValid(endPose, map, veh)

                    cand.path = path;
                    cand.startPose = path(1,:);
                    cand.endPose   = endPose;
                    cand.length    = estimatePathLength(path);
                    cand.steerCmd  = deltaYawCmd;
                    cand.recordLen = nextRecordLen;

                    reverseCandidates = [reverseCandidates; cand];
                end

                nextRecordLen = nextRecordLen + recordInterval;
            end
        end

        if valid
            endPose = currState;
            distFromPark = norm(endPose(1:2) - parkGoalPos);

            if accumLen >= minRecordLen && ...
               distFromPark >= plannerParam.stage2.candidateMinDist && ...
               distFromPark <= plannerParam.stage2.candidateMaxDist && ...
               isCandidatePoseValid(endPose, map, veh)

                cand.path = path;
                cand.startPose = path(1,:);
                cand.endPose   = endPose;
                cand.length    = estimatePathLength(path);
                cand.steerCmd  = deltaYawCmd;
                cand.recordLen = accumLen;

                reverseCandidates = [reverseCandidates; cand];
            end
        end
    end
end

function rankedIdx = rankPreParkingPoses(reverseCandidates, pathAStar, parkGoalPos, map, veh)
    if isempty(reverseCandidates)
        rankedIdx = [];
        return;
    end

    n = length(reverseCandidates);
    scores = inf(n,1);

    if size(pathAStar,1) >= 6
        p1 = pathAStar(max(1,end-5),:);
        p2 = pathAStar(end,:);
    else
        p1 = pathAStar(1,:);
        p2 = pathAStar(end,:);
    end
    tailDir = atan2(p2(2)-p1(2), p2(1)-p1(1));

    tailStartIdx = max(1, round(0.75 * size(pathAStar,1)));
    pathTail = pathAStar(tailStartIdx:end, :);

    for i = 1:n
        cand = reverseCandidates(i).endPose;

        if ~isCandidatePoseValid(cand, map, veh)
            continue;
        end

        dTail = min(vecnorm(pathTail - cand(1:2), 2, 2));
        dGoal = norm(cand(1:2) - parkGoalPos);
        yawErr = abs(wrapToPiLocal(cand(3) - tailDir));
        revLen = reverseCandidates(i).length;

        scores(i) = -1.0 * dTail + 0.8 * dGoal + 1.0 * yawErr + 0.3 * revLen;
    end

    validIdx = find(~isinf(scores));
    if isempty(validIdx)
        rankedIdx = [];
        return;
    end

    [~, order] = sort(scores(validIdx), 'ascend');
    rankedIdx = validIdx(order);
end

function randState = sampleGuidedState(tree, pathAStar, pathArcLen, totalArcLen, ...
    goalPos, goalYaw, corridorMap, map, plannerParam, turnRadius)

    pGoal     = plannerParam.goalSampleProb;
    pSkeleton = plannerParam.skeletonSampleProb;
    pPerturb  = plannerParam.localPerturbProb;

    r = rand;

    if r < pGoal
        randState = [goalPos(1), goalPos(2), goalYaw];
        return;
    elseif r < pGoal + pSkeleton
        randState = sampleSkeletonForwardState(tree, pathAStar, pathArcLen, totalArcLen, ...
            goalPos, corridorMap, map, plannerParam);
        return;
    elseif r < pGoal + pSkeleton + pPerturb
        randState = sampleSkeletonPerturbState(tree, pathAStar, pathArcLen, totalArcLen, ...
            goalPos, corridorMap, map, plannerParam);
        return;
    else
        randState = sampleRandomCorridorState(goalPos, corridorMap);
        return;
    end
end

function randState = sampleSkeletonForwardState(tree, pathAStar, pathArcLen, totalArcLen, ...
    goalPos, corridorMap, map, plannerParam)

    score = vecnorm(tree(:,1:2) - goalPos, 2, 2) + 0.15 * tree(:,5);
    [~, idx] = min(score);
    refState = tree(idx,1:3);

    nearestIdx = findNearestPathIndex(refState(1:2), pathAStar);
    sNow = pathArcLen(nearestIdx);

    remainRatio = max(0, min(1, 1 - sNow / max(totalArcLen,1e-6)));
    lookAhead = plannerParam.lookAheadDist * (1 + plannerParam.progressBiasGain * remainRatio);

    sTarget = min(totalArcLen, sNow + lookAhead);
    targetPos = interpolatePathByArc(pathAStar, pathArcLen, sTarget);

    targetIdx = findNearestPathIndex(targetPos, pathAStar);
    if targetIdx < size(pathAStar,1)
        dirVec = pathAStar(targetIdx+1,:) - pathAStar(targetIdx,:);
    else
        dirVec = goalPos - targetPos;
    end

    if norm(dirVec) < 1e-6
        targetYaw = 0;
    else
        targetYaw = atan2(dirVec(2), dirVec(1));
    end

    rx = round(targetPos(1));
    ry = round(targetPos(2));

    if rx >= 1 && rx <= size(map,2) && ry >= 1 && ry <= size(map,1) && corridorMap(ry,rx) == 1
        randState = [targetPos(1), targetPos(2), targetYaw];
    else
        randState = sampleRandomCorridorState(goalPos, corridorMap);
    end
end

function randState = sampleSkeletonPerturbState(tree, pathAStar, pathArcLen, totalArcLen, ...
    goalPos, corridorMap, map, plannerParam)

    score = vecnorm(tree(:,1:2) - goalPos, 2, 2) + 0.2 * tree(:,5);
    [~, idx] = min(score);
    refState = tree(idx,1:3);

    nearestIdx = findNearestPathIndex(refState(1:2), pathAStar);
    sNow = pathArcLen(nearestIdx);

    sTarget = min(totalArcLen, sNow + plannerParam.lookAheadDist * (0.6 + 0.8 * rand));
    centerPos = interpolatePathByArc(pathAStar, pathArcLen, sTarget);

    for trial = 1:50
        ang = 2*pi*rand;
        rad = plannerParam.skeletonPerturbRadius * sqrt(rand);
        pos = centerPos + rad * [cos(ang), sin(ang)];

        rx = round(pos(1));
        ry = round(pos(2));

        if rx >= 1 && rx <= size(map,2) && ry >= 1 && ry <= size(map,1) ...
                && corridorMap(ry,rx) == 1 && map(ry,rx) == 0

            dirVec = goalPos - pos;
            if norm(dirVec) < 1e-6
                yaw = 0;
            else
                yaw = atan2(dirVec(2), dirVec(1));
            end

            randState = [pos(1), pos(2), yaw];
            return;
        end
    end

    randState = sampleRandomCorridorState(goalPos, corridorMap);
end

function randState = sampleRandomCorridorState(goalPos, corridorMap)
    [ys, xs] = find(corridorMap == 1);

    if isempty(xs)
        randState = [goalPos(1), goalPos(2), 0];
        return;
    end

    id = randi(length(xs));
    x = xs(id);
    y = ys(id);

    yaw = atan2(goalPos(2)-y, goalPos(1)-x);
    randState = [x, y, yaw];
end

function [arcLen, totalLen] = computePathArcLength(path)
    n = size(path,1);
    arcLen = zeros(n,1);
    for i = 2:n
        arcLen(i) = arcLen(i-1) + norm(path(i,:) - path(i-1,:));
    end
    totalLen = arcLen(end);
end

function idx = findNearestPathIndex(pos, path)
    d = vecnorm(path - pos, 2, 2);
    [~, idx] = min(d);
end

function pos = interpolatePathByArc(path, arcLen, sQuery)
    if sQuery <= 0
        pos = path(1,:);
        return;
    end
    if sQuery >= arcLen(end)
        pos = path(end,:);
        return;
    end

    idx = find(arcLen >= sQuery, 1, 'first');
    if idx <= 1
        pos = path(1,:);
        return;
    end

    s1 = arcLen(idx-1);
    s2 = arcLen(idx);
    p1 = path(idx-1,:);
    p2 = path(idx,:);

    if abs(s2 - s1) < 1e-9
        pos = p2;
        return;
    end

    t = (sQuery - s1) / (s2 - s1);
    pos = p1 + t * (p2 - p1);
end

function idx = findNearestNode(tree, randState, turnRadius)
    dx = tree(:,1) - randState(1);
    dy = tree(:,2) - randState(2);
    dpos = sqrt(dx.^2 + dy.^2);

    dyaw = arrayfun(@(a) abs(wrapToPiLocal(a - randState(3))), tree(:,3));

    dirVec = [cos(randState(3)), sin(randState(3))];
    relVec = [randState(1) - tree(:,1), randState(2) - tree(:,2)];
    forwardScore = relVec(:,1)*dirVec(1) + relVec(:,2)*dirVec(2);

    d = dpos + 0.35 * turnRadius * dyaw - 0.15 * forwardScore;
    [~, idx] = min(d);
end

function nearIndices = findNearNodes(tree, newState, radius)
    dx = tree(:,1) - newState(1);
    dy = tree(:,2) - newState(2);
    d = sqrt(dx.^2 + dy.^2);
    nearIndices = find(d < radius);
end

function d = poseDistance(s1, s2, turnRadius)
    dpos = norm(s1(1:2) - s2(1:2));
    dyaw = abs(wrapToPiLocal(s1(3) - s2(3)));
    d = dpos + 0.5 * turnRadius * dyaw;
end

function valid = isVehicleStateValid(state, map, corridorMap, veh)
    x = round(state(1));
    y = round(state(2));

    if x < 1 || x > size(map,2) || y < 1 || y > size(map,1)
        valid = false; return;
    end

    if corridorMap(y,x) == 0
        valid = false; return;
    end

    if checkVehiclePoseCollision(state, map, veh)
        valid = false; return;
    end

    valid = true;
end

function valid = isCandidatePoseValid(state, map, veh)
    x = round(state(1));
    y = round(state(2));

    if x < 1 || x > size(map,2) || y < 1 || y > size(map,1)
        valid = false;
        return;
    end

    if checkVehiclePoseCollision(state, map, veh)
        valid = false;
        return;
    end

    valid = true;
end

function collision = checkVehiclePathCollision(path, map, veh)
    collision = false;
    if isempty(path), return; end
    
    n = size(path, 1);
    if n == 1
        collision = checkVehiclePoseCollision(path(1,:), map, veh);
        return;
    end
    
    % ---- 基于路径总长和车宽确定检查密度 ----
    totalLen = 0;
    for i = 2:n
        totalLen = totalLen + norm(path(i,1:2) - path(i-1,1:2));
    end
    
    maxGapLen  = veh.W * 0.3;   % 最大检查间距 = 0.3 倍车宽（原来约 0.05*路径长度）
    nDesired   = max(3, ceil(totalLen / maxGapLen));
    sampleStep = max(1, floor((n - 1) / nDesired));
    
    % ---- 按步采样检查 ----
    for i = 1:sampleStep:n
        if checkVehiclePoseCollision(path(i,:), map, veh)
            collision = true;
            return;
        end
    end
    
    % ---- 确保末端点也被检查 ----
    if ~collision && checkVehiclePoseCollision(path(end,:), map, veh)
        collision = true;
    end
end

function collision = checkVehiclePoseCollision(state, map, veh)
    x = state(1);
    y = state(2);
    yaw = state(3);

    cornersLocal = [
         veh.RF,  veh.W/2;
         veh.RF, -veh.W/2;
        -veh.RB, -veh.W/2;
        -veh.RB,  veh.W/2
    ];

    R = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
    cornersWorld = (R * cornersLocal')';
    cornersWorld(:,1) = cornersWorld(:,1) + x;
    cornersWorld(:,2) = cornersWorld(:,2) + y;

    minX = floor(min(cornersWorld(:,1)));
    maxX = ceil(max(cornersWorld(:,1)));
    minY = floor(min(cornersWorld(:,2)));
    maxY = ceil(max(cornersWorld(:,2)));

    if minX < 1 || maxX > size(map,2) || minY < 1 || maxY > size(map,1)
        collision = true;
        return;
    end

    collision = false;
    for ix = minX:maxX
        for iy = minY:maxY
            if map(iy, ix) == 1
                if inpolygon(ix, iy, cornersWorld(:,1), cornersWorld(:,2))
                    collision = true;
                    return;
                end
            end
        end
    end
end

function drawVehicle(x, y, yaw, veh, colorSpec)
    cornersLocal = [
         veh.RF,  veh.W/2;
         veh.RF, -veh.W/2;
        -veh.RB, -veh.W/2;
        -veh.RB,  veh.W/2
    ];

    R = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
    cornersWorld = (R * cornersLocal')';
    cornersWorld(:,1) = cornersWorld(:,1) + x;
    cornersWorld(:,2) = cornersWorld(:,2) + y;

    patch(cornersWorld([1 2 3 4],1), cornersWorld([1 2 3 4],2), colorSpec, ...
        'FaceAlpha', 0.15, 'EdgeColor', colorSpec, 'LineWidth', 1.5);

    frontCenter = [x, y] + [cos(yaw), sin(yaw)] * veh.RF * 0.8;
    plot([x, frontCenter(1)], [y, frontCenter(2)], '-', 'Color', colorSpec, 'LineWidth', 2);
end

function h = heuristic(p, goal)
    h = norm(p - goal);
end

function [newState, path, baseCost, ok, bestDir, bestDeltaYaw] = steerRSLike(fromState, toState, stepSize, turnRadius)
    ok = true;
    cands = {};

    [s1, p1, c1, ok1, d1] = steerOneMode(fromState, toState, stepSize, turnRadius, 1);
    if ok1
        cands{end+1} = {s1, p1, c1, 1, d1};
    end

    [s2, p2, c2, ok2, d2] = steerOneMode(fromState, toState, stepSize, turnRadius, -1);
    if ok2
        cands{end+1} = {s2, p2, c2, -1, d2};
    end

    if isempty(cands)
        newState = [];
        path = [];
        baseCost = inf;
        ok = false;
        bestDir = 0;
        bestDeltaYaw = 0;
        return;
    end

    bestScore = inf;
    bestIdx = 1;
    for i = 1:length(cands)
        s = cands{i}{1};
        score = norm(s(1:2)-toState(1:2)) + turnRadius * abs(wrapToPiLocal(s(3)-toState(3)));
        if score < bestScore
            bestScore = score;
            bestIdx = i;
        end
    end

    newState     = cands{bestIdx}{1};
    path         = cands{bestIdx}{2};
    baseCost     = cands{bestIdx}{3};
    bestDir      = cands{bestIdx}{4};
    bestDeltaYaw = cands{bestIdx}{5};
end

function [newState, path, cost, ok, deltaYaw] = steerOneMode(fromState, toState, stepSize, turnRadius, direction)
    ok = true;
    x   = fromState(1);
    y   = fromState(2);
    yaw = fromState(3);

    targetVec = [toState(1)-x, toState(2)-y];
    dist = norm(targetVec);
    
    % 方位角
    if dist > 1e-6
        bearingYaw = atan2(targetVec(2), targetVec(1));
    else
        bearingYaw = toState(3);
    end
    
    % 距离自适应混合：远处追位置，近处追航向
    blendDist = 2.0 * stepSize;
    alpha = min(1.0, max(0.0, dist / blendDist));
    
    % 如果 toState 有有意义的航向（=目标节点的航向），混合进来
    goalHeading = toState(3);
    targetYaw = atan2( ...
        alpha * sin(bearingYaw) + (1 - alpha) * sin(goalHeading), ...
        alpha * cos(bearingYaw) + (1 - alpha) * cos(goalHeading));

    if direction < 0
        effectiveYaw = wrapToPiLocal(yaw + pi);
    else
        effectiveYaw = yaw;
    end

    yawErr = wrapToPiLocal(targetYaw - effectiveYaw);
    maxDeltaYaw = stepSize / turnRadius;
    deltaYaw = max(-maxDeltaYaw, min(maxDeltaYaw, yawErr));

    path = simulateCarMotion(fromState, direction, deltaYaw, stepSize, 1.0);
    if isempty(path)
        ok = false; newState = []; cost = inf; return;
    end

    newState = path(end,:);
    cost = estimatePathLength(path);
end

% ===== 新增：第一段与第二段之间的 RS 平滑连接器 =====
function [goalStateCand, path, cost, ok, lastDir, lastSteerCmd] = ...
    connectStage1ToStage2RS(fromState, goalState, turnRadius, stageConnectParam, map, veh)
% 第一段与第二段之间的航向感知 RS 类平滑连接器
% 使用 steerToGoalPoseAware 替代原来的 steerRSLike


    maxTryStep    = stageConnectParam.maxTryStep;
    localStep     = stageConnectParam.localStep;
    posTol        = stageConnectParam.posTol;
    yawTol        = stageConnectParam.yawTol;
    maxTotalLen   = stageConnectParam.maxTotalLen;

    curr     = fromState;
    path     = curr;
    ok       = false;
    lastDir  = 0;
    lastSteerCmd = 0;
    totalLen = 0;

    for k = 1:maxTryStep
        % ---- 使用航向感知转向 ----
        [nextState, localPath, localCost, okSteer, localDir, localSteerCmd] = ...
            steerToGoalPoseAware(curr, goalState, localStep, turnRadius);

        if ~okSteer || isempty(localPath)
            break;
        end

        localPath = orientPathToParentChild(localPath, curr, nextState);

        if checkVehiclePathCollision(localPath, map, veh)
            break;
        end

        if size(localPath, 1) >= 2
            path = appendPathNoDuplicate(path, localPath);
        end

        totalLen = totalLen + localCost;
        curr     = nextState;
        lastDir  = localDir;
        lastSteerCmd = localSteerCmd;

        if totalLen > maxTotalLen
            break;
        end

        dPos = norm(curr(1:2) - goalState(1:2));
        dYaw = abs(wrapToPiLocal(curr(3) - goalState(3)));

        % 已经足够近——直接检查是否达标
        if dPos < posTol && dYaw < yawTol
            % 校验当前 path 末尾是否真正对齐
            endState = path(end, :);
            endPosErr = norm(endState(1:2) - goalState(1:2));
            endYawErr = abs(wrapToPiLocal(endState(3) - goalState(3)));
            if endPosErr < posTol && endYawErr < yawTol
                ok = true;
                break;
            end
        end

        % 位置已近但航向仍有差距——用运动学微步收敛
        if dPos < max(2 * posTol, 4.0)
            [finalState, tailPath, tailOk] = connectFinalKinematic( ...
                curr, goalState, turnRadius, ...
                stageConnectParam.tailInterpRes, posTol, yawTol);

            if tailOk
                tailPath = orientPathToParentChild(tailPath, curr, finalState);

                if ~checkVehiclePathCollision(tailPath, map, veh)
                    pathTry  = appendPathNoDuplicate(path, tailPath);
                    endState = pathTry(end, :);

                    endPosErr = norm(endState(1:2) - goalState(1:2));
                    endYawErr = abs(wrapToPiLocal(endState(3) - goalState(3)));

                    if endPosErr < posTol && endYawErr < yawTol
                        path = pathTry;
                        curr = endState;
                        ok   = true;
                        break;
                    end
                end
            end
        end
    end

    goalStateCand = curr;
    cost = estimatePathLength(path);
end

function path = simulateCarMotion(fromState, direction, deltaYaw, stepSize, ds)
    x = fromState(1);
    y = fromState(2);
    yaw = fromState(3);

    n = max(2, ceil(stepSize / ds));
    path = zeros(n,3);
    path(1,:) = fromState;

    if abs(deltaYaw) < 1e-8
        kappa = 0;
    else
        kappa = deltaYaw / stepSize;
    end

    for i = 2:n
        dsi = stepSize / (n-1);
        if direction > 0
            x = x + dsi * cos(yaw);
            y = y + dsi * sin(yaw);
            yaw = wrapToPiLocal(yaw + kappa * dsi);
        else
            x = x - dsi * cos(yaw);
            y = y - dsi * sin(yaw);
            yaw = wrapToPiLocal(yaw - kappa * dsi);
        end
        path(i,:) = [x, y, yaw];
    end
end


function L = estimatePathLength(path)
    L = 0;
    for i = 2:size(path,1)
        L = L + norm(path(i,1:2)-path(i-1,1:2));
    end
end

function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end

function motionCost = computeStage1MotionCost(baseCost, motionDir, parentDir, steerCmd, parentSteerCmd, plannerParam)
    motionCost = baseCost;

    if motionDir < 0
        motionCost = motionCost * plannerParam.stage1.reversePenalty;
    end

    if parentDir ~= 0 && motionDir ~= parentDir
        motionCost = motionCost + plannerParam.stage1.gearSwitchPenalty;
    end

    if motionDir < 0 && parentDir >= 0
        motionCost = motionCost + plannerParam.stage1.reverseStartPenalty;
    end

    if motionDir < 0 && baseCost < plannerParam.stage1.shortReverseThresh
        motionCost = motionCost + plannerParam.stage1.shortReversePenalty;
    end

    motionCost = motionCost + plannerParam.stage1.steerPenalty * abs(steerCmd);

    if parentDir ~= 0
        motionCost = motionCost + plannerParam.stage1.steerChangePenalty * abs(steerCmd - parentSteerCmd);
    end
end

function pathOut = orientPathToParentChild(pathIn, parentState, childState)
    if isempty(pathIn) || size(pathIn,1) < 2
        pathOut = pathIn;
        return;
    end

    dForward = norm(pathIn(1,1:2) - parentState(1:2)) + ...
               norm(pathIn(end,1:2) - childState(1:2));

    dReverse = norm(pathIn(end,1:2) - parentState(1:2)) + ...
               norm(pathIn(1,1:2) - childState(1:2));

    if dReverse < dForward
        pathOut = flipud(pathIn);
    else
        pathOut = pathIn;
    end
end

function outPath = appendPathNoDuplicate(pathA, pathB)
    if isempty(pathA), outPath = pathB; return; end
    if isempty(pathB), outPath = pathA; return; end
    if size(pathA,2) ~= size(pathB,2)
        error('appendPathNoDuplicate: 路径维度不一致');
    end
    
    posGap = norm(pathA(end,1:2) - pathB(1,1:2));
    
    if posGap < 1e-6
        % 检查航向跳变
        if size(pathA, 2) >= 3 && size(pathB, 2) >= 3
            yawGap = abs(wrapToPiLocal(pathA(end,3) - pathB(1,3)));
            if yawGap > deg2rad(15) && size(pathB, 1) > 1
                % 航向不连续——插入过渡弧段
                transPath = generateHeadingTransition( ...
                    pathA(end,:), pathB(1,:), 0.5);
                outPath = [pathA; transPath(2:end-1,:); pathB(2:end,:)];
                return;
            end
        end
        outPath = [pathA; pathB(2:end,:)];
    else
        outPath = [pathA; pathB];
    end
end

function transPath = generateHeadingTransition(stateA, stateB, ds)
% 在位置几乎相同但航向不同的两点间插入圆弧过渡
    yawA = stateA(3);
    yawB = stateB(3);
    dYaw = wrapToPiLocal(yawB - yawA);
    
    nSteps = max(3, ceil(abs(dYaw) / deg2rad(5)));
    transPath = zeros(nSteps, 3);
    
    for k = 1:nSteps
        t = (k-1) / (nSteps-1);
        yaw_k = wrapToPiLocal(yawA + t * dYaw);
        % 小幅前移，避免原地转
        pos_k = stateA(1:2) + t * ds * [cos(yaw_k), sin(yaw_k)];
        transPath(k,:) = [pos_k, yaw_k];
    end
end
function [newState, path, cost, ok, deltaYaw] = steerOneModeHeadingAware( ...
    fromState, goalState, stepSize, turnRadius, direction)
% 航向感知版本的单模式转向
% 距目标远时偏重"朝目标位置驶去"，距目标近时偏重"对齐目标航向"
    ok = true;
    x   = fromState(1);
    y   = fromState(2);
    yaw = fromState(3);

    dist = norm(goalState(1:2) - [x, y]);

    % ---------- 方位角（position-bearing） ----------
    if dist > 1e-6
        bearingYaw = atan2(goalState(2) - y, goalState(1) - x);
    else
        bearingYaw = goalState(3);
    end

    % ---------- 目标航向 ----------
    goalHeading = goalState(3);

    % ---------- 距离自适应混合 ----------
    %   alpha → 1：远处，主要追踪位置
    %   alpha → 0：近处，主要对齐航向
    blendDist = 2.5 * stepSize;                      % 过渡距离
    alpha = min(1.0, max(0.0, dist / blendDist));

    % 用圆周均值做航向混合，避免 ±π 跳变
    targetYaw = atan2( alpha * sin(bearingYaw) + (1 - alpha) * sin(goalHeading), ...
                       alpha * cos(bearingYaw) + (1 - alpha) * cos(goalHeading) );

    % ---------- 考虑行驶方向后的航向误差 ----------
    if direction < 0
        effectiveYaw = wrapToPiLocal(yaw + pi);
    else
        effectiveYaw = yaw;
    end

    yawErr    = wrapToPiLocal(targetYaw - effectiveYaw);
    maxDelta  = stepSize / turnRadius;
    deltaYaw  = max(-maxDelta, min(maxDelta, yawErr));

    % ---------- 仿真一步 ----------
    path = simulateCarMotion(fromState, direction, deltaYaw, stepSize, 1.0);
    if isempty(path)
        ok = false;
        newState = [];
        cost = inf;
        return;
    end

    newState = path(end, :);
    cost     = estimatePathLength(path);
end
function [newState, path, baseCost, ok, bestDir, bestDeltaYaw] = ...
    steerToGoalPoseAware(fromState, goalState, stepSize, turnRadius)
% 航向感知版本的双模式选择器（前进 + 倒车）
    ok    = true;
    cands = {};

    % 前进
    [s1, p1, c1, ok1, d1] = steerOneModeHeadingAware(fromState, goalState, stepSize, turnRadius, 1);
    if ok1
        cands{end+1} = {s1, p1, c1, 1, d1};
    end

    % 倒车
    [s2, p2, c2, ok2, d2] = steerOneModeHeadingAware(fromState, goalState, stepSize, turnRadius, -1);
    if ok2
        cands{end+1} = {s2, p2, c2, -1, d2};
    end

    if isempty(cands)
        newState = []; path = []; baseCost = inf;
        ok = false; bestDir = 0; bestDeltaYaw = 0;
        return;
    end

    % 按"位置误差 + 航向误差"综合评分选最优
    bestScore = inf;
    bestIdx   = 1;
    for i = 1:length(cands)
        s = cands{i}{1};
        posErr = norm(s(1:2) - goalState(1:2));
        yawErr = abs(wrapToPiLocal(s(3) - goalState(3)));
        score  = posErr + turnRadius * yawErr;
        if score < bestScore
            bestScore = score;
            bestIdx   = i;
        end
    end

    newState     = cands{bestIdx}{1};
    path         = cands{bestIdx}{2};
    baseCost     = cands{bestIdx}{3};
    bestDir      = cands{bestIdx}{4};
    bestDeltaYaw = cands{bestIdx}{5};
end
function [finalState, path, ok] = connectFinalKinematic( ...
    fromState, goalState, turnRadius, ds, posTol, yawTol)
% 用运动学有效的微步迭代收敛到目标位姿
% 替代原来的 interpolatePose 线性插值
    maxMicroSteps = 40;
    microStep     = max(ds, 0.5);

    curr = fromState;
    path = curr;
    ok   = false;

    for k = 1:maxMicroSteps
        dPos = norm(curr(1:2) - goalState(1:2));
        dYaw = abs(wrapToPiLocal(curr(3) - goalState(3)));

        if dPos < posTol && dYaw < yawTol
            ok = true;
            break;
        end

        % 动态缩小步长：越接近目标越精细
        adaptiveStep = min(microStep, max(0.3, dPos * 0.5));

        [nextState, localPath, ~, okSteer, ~, ~] = ...
            steerToGoalPoseAware(curr, goalState, adaptiveStep, turnRadius);

        if ~okSteer || isempty(localPath)
            break;
        end

        localPath = orientPathToParentChild(localPath, curr, nextState);

        if size(localPath, 1) >= 2
            path = appendPathNoDuplicate(path, localPath);
        end

        curr = nextState;

        % 检测是否在发散
        newDPos = norm(curr(1:2) - goalState(1:2));
        newDYaw = abs(wrapToPiLocal(curr(3) - goalState(3)));
        if newDPos > dPos + 2.0 && newDYaw > dYaw + deg2rad(5)
            break;   % 发散则提前退出
        end
    end

    finalState = curr;
end
function smoothed = smoothPathCubicSpline(path, veh, map, dsResample)
% 关键点提取 + 三次样条插值路径平滑
% path:       原始密集路径 [x, y, yaw] × N
% veh:        车辆参数结构体
% map:        障碍地图（0=free, 1=obstacle）
% dsResample: 最终输出路径的点间距（建议 1.0~2.0）

    if size(path, 1) < 4
        smoothed = path;
        return;
    end

    % ===== 第一步：提取关键点 =====
    keyIdx = extractKeyPoints(path, veh);
    keyPts = path(keyIdx, 1:2);   % 只取 x, y

    % ===== 第二步：三次样条拟合 =====
    % 用累积弧长作为参数化变量 t
    arcLen = zeros(size(keyPts, 1), 1);
    for i = 2:size(keyPts, 1)
        arcLen(i) = arcLen(i-1) + norm(keyPts(i,:) - keyPts(i-1,:));
    end
    totalLen = arcLen(end);

    if totalLen < 1e-3
        smoothed = path;
        return;
    end

    % 等间距采样参数
    tQuery = (0 : dsResample : totalLen)';
    if abs(tQuery(end) - totalLen) > 0.01
        tQuery = [tQuery; totalLen];
    end

    % MATLAB 内置三次样条
    xSpline = spline(arcLen, keyPts(:,1), tQuery);
    ySpline = spline(arcLen, keyPts(:,2), tQuery);

    % ===== 第三步：碰撞检查与回退 =====
    nPts = length(tQuery);
    smoothXY = [xSpline, ySpline];

    for i = 2:(nPts - 1)
        rx = round(smoothXY(i, 1));
        ry = round(smoothXY(i, 2));

        needFallback = false;
        if rx < 1 || rx > size(map,2) || ry < 1 || ry > size(map,1)
            needFallback = true;
        elseif map(ry, rx) == 1
            needFallback = true;
        end

        % 碰撞则回退到原始路径上最近的点
        if needFallback
            dists = vecnorm(path(:,1:2) - smoothXY(i,:), 2, 2);
            [~, nearIdx] = min(dists);
            smoothXY(i, :) = path(nearIdx, 1:2);
        end
    end

    % 强制首尾与原始路径一致
    smoothXY(1, :)   = path(1, 1:2);
    smoothXY(end, :) = path(end, 1:2);

    % ===== 第四步：根据位置序列计算航向 =====
    yawVec = computeHeadingsFromXY(smoothXY);

    % 强制首尾航向
    yawVec(1)   = path(1, 3);
    yawVec(end)  = path(end, 3);

    smoothed = [smoothXY, yawVec];
end

function keyIdx = extractKeyPoints(path, veh)
% 基于航向变化和等间距的关键点提取
% 航向变化超过阈值 或 距离超过阈值 → 标记为关键点

    N = size(path, 1);
    keyIdx = [1];   % 起点必选

    yawThresh = deg2rad(8);                  % 航向变化阈值
    distThresh = max(8, 0.6 * veh.WB);       % 最大间距阈值
    minDist = max(3, 0.15 * veh.WB);          % 最小间距（防止过密）

    lastKeyIdx = 1;

    for i = 2:(N - 1)
        distFromLast = norm(path(i,1:2) - path(lastKeyIdx,1:2));

        % 距离太近则跳过
        if distFromLast < minDist
            continue;
        end

        yawChange = abs(wrapToPiLocal(path(i,3) - path(lastKeyIdx,3)));

        if yawChange > yawThresh || distFromLast > distThresh
            keyIdx(end+1) = i;
            lastKeyIdx = i;
        end
    end

    keyIdx(end+1) = N;  % 终点必选

    % 关键点太少则均匀补充
    if length(keyIdx) < 4
        keyIdx = unique([1, round(linspace(1, N, max(6, round(N/10)))), N]);
    end

    keyIdx = sort(unique(keyIdx));
end

function yaw = computeHeadingsFromXY(xy)
% 根据二维位置序列计算航向角
    N = size(xy, 1);
    yaw = zeros(N, 1);

    for i = 1:N
        if i == 1
            d = xy(2,:) - xy(1,:);
        elseif i == N
            d = xy(N,:) - xy(N-1,:);
        else
            d = xy(i+1,:) - xy(i-1,:);    % 中心差分，更平滑
        end

        if norm(d) > 1e-9
            yaw(i) = atan2(d(2), d(1));
        else
            if i > 1
                yaw(i) = yaw(i-1);
            end
        end
    end
end
function [goalStateCand, path, cost, ok, lastDir, lastSteerCmd] = ...
    connectStage1ToStage2ByRS_MATLAB(fromState, goalState, turnRadius, stageConnectParam, map, veh)
% 使用 MATLAB Navigation Toolbox 的 reedsSheppConnection
% 在第一段末端 fromState 与第二段入口 goalState 之间生成 RS 曲线连接
%
% 输入:
%   fromState = [x, y, yaw]
%   goalState = [x, y, yaw]
%   turnRadius
%   stageConnectParam: 需包含以下字段
%       .posTol
%       .yawTol
%       .tailInterpRes 或 .rsInterpStep
%       .maxTotalLen 或 .rsMaxDistance
%   map, veh
%
% 输出:
%   goalStateCand : RS 离散路径末状态
%   path          : [x y yaw] 离散路径
%   cost          : RS 路径长度
%   ok            : 是否连接成功
%   lastDir       : 最后一段运动方向，1前进/-1倒车
%   lastSteerCmd  : 最后一段近似转向指令（仅用于代价项兼容）

    goalStateCand = fromState;
    path = [];
    cost = inf;
    ok = false;
    lastDir = 0;
    lastSteerCmd = 0;

    % ---------- 参数兼容 ----------
    if isfield(stageConnectParam, 'rsInterpStep')
        interpStep = stageConnectParam.rsInterpStep;
    elseif isfield(stageConnectParam, 'tailInterpRes')
        interpStep = stageConnectParam.tailInterpRes;
    else
        interpStep = 0.5;
    end

    if isfield(stageConnectParam, 'rsMaxDistance')
        maxTotalLen = stageConnectParam.rsMaxDistance;
    elseif isfield(stageConnectParam, 'maxTotalLen')
        maxTotalLen = stageConnectParam.maxTotalLen;
    else
        maxTotalLen = inf;
    end

    posTol = stageConnectParam.posTol;
    yawTol = stageConnectParam.yawTol;

    % ---------- 先做粗筛 ----------
    if norm(fromState(1:2) - goalState(1:2)) > maxTotalLen
        return;
    end

    % ---------- 工具箱可用性检查 ----------
    if ~(exist('reedsSheppConnection', 'file') == 2 || exist('reedsSheppConnection', 'class') == 8)
        error(['未检测到 reedsSheppConnection。', ...
               '请确认已安装 Navigation Toolbox，或 MATLAB 版本支持该对象。']);
    end

    % ---------- 构造 RS 连接器 ----------
    try
        rsConn = reedsSheppConnection('MinTurningRadius', turnRadius);
    catch
        % 某些版本对 name-value 支持存在差异，做兜底
        rsConn = reedsSheppConnection;
        rsConn.MinTurningRadius = turnRadius;
    end

    % ---------- 求解 RS 路径 ----------
    try
        [pathSegObjs, pathCosts] = connect(rsConn, fromState, goalState);
    catch ME
        warning('RS connect 调用失败: %s', ME.message);
        return;
    end

    if isempty(pathSegObjs)
        return;
    end

    % pathSegObjs 通常是 cell 数组，pathCosts 对应每个候选代价
    [minCost, bestIdx] = min(pathCosts);
    if isempty(minCost) || ~isfinite(minCost)
        return;
    end

    if minCost > maxTotalLen
        return;
    end

    bestSeg = pathSegObjs{bestIdx};

    % ---------- 离散采样 ----------
    path = interpolateRSPathSegment(bestSeg, interpStep);

    if isempty(path) || size(path,1) < 2
        return;
    end

    % ---------- 碰撞检测 ----------
    if checkVehiclePathCollision(path, map, veh)
        return;
    end

    % ---------- 终点误差检查 ----------
    goalStateCand = path(end, :);
    posErr = norm(goalStateCand(1:2) - goalState(1:2));
    yawErr = abs(wrapToPiLocal(goalStateCand(3) - goalState(3)));

    if posErr > posTol || yawErr > yawTol
        return;
    end

    % ---------- 提取代价与末段属性 ----------
    cost = estimatePathLength(path);

    dirSeq = inferDirectionsFromPath(path);
    if ~isempty(dirSeq)
        lastDir = dirSeq(end);
    else
        lastDir = 1;
    end

    lastSteerCmd = estimateLastSteerCmdFromPath(path);

    ok = true;
end
function path = interpolateRSPathSegment(pathSegObj, ds)
% 将 MATLAB reedsSheppPathSegment 离散采样成 [x y yaw]
%
% 说明：
%   官方文档说明可使用 interpolate 对 path segment 按路径位置采样。([mathworks.com](https://www.mathworks.com/help/nav/ref/dubinspathsegment.interpolate.html?utm_source=openai))

    path = [];

    if nargin < 2 || ds <= 0
        ds = 0.5;
    end

    % 尝试从对象中获取长度
    totalLen = [];
    candidateProps = {'Length', 'TotalLength'};

    for i = 1:numel(candidateProps)
        propName = candidateProps{i};
        if isprop(pathSegObj, propName)
            try
                totalLen = pathSegObj.(propName);
                if ~isempty(totalLen) && isfinite(totalLen)
                    break;
                end
            catch
            end
        end
    end

    % 如果拿不到长度，尝试由 motion lengths 推算
    if isempty(totalLen)
        if isprop(pathSegObj, 'MotionLengths')
            try
                motionLengths = pathSegObj.MotionLengths;
                totalLen = sum(abs(motionLengths));
            catch
            end
        end
    end

    if isempty(totalLen) || ~isfinite(totalLen) || totalLen <= 0
        % 最保守兜底：只插值起终点附近
        try
            s = [0, 1];
            interpStates = interpolate(pathSegObj, s);
            path = normalizeInterpolatedRSStates(interpStates);
        catch
            path = [];
        end
        return;
    end

    s = 0:ds:totalLen;
    if abs(s(end) - totalLen) > 1e-9
        s = [s, totalLen];
    end

    try
        interpStates = interpolate(pathSegObj, s);
    catch ME
        warning('interpolate(pathSegObj, s) 调用失败: %s', ME.message);
        path = [];
        return;
    end

    path = normalizeInterpolatedRSStates(interpStates);
end
function path = normalizeInterpolatedRSStates(interpStates)
% 将 interpolate 的输出统一整理为 [x y yaw]

    path = [];

    if isempty(interpStates)
        return;
    end

    % 情况1：已经是 N×3 数值矩阵
    if isnumeric(interpStates)
        if size(interpStates,2) >= 3
            path = interpStates(:,1:3);
            path(:,3) = wrapToPiArrayLocal(path(:,3));
            return;
        elseif size(interpStates,1) >= 3 && size(interpStates,2) == 1
            % 极少数异常格式，不处理
            return;
        end
    end

    % 情况2：table
    if istable(interpStates)
        vars = interpStates.Properties.VariableNames;
        xName = findFirstMatchingVar(vars, {'x','X'});
        yName = findFirstMatchingVar(vars, {'y','Y'});
        yawName = findFirstMatchingVar(vars, {'theta','Theta','yaw','Yaw','Heading'});
        if ~isempty(xName) && ~isempty(yName) && ~isempty(yawName)
            path = [interpStates.(xName), interpStates.(yName), interpStates.(yawName)];
            path(:,3) = wrapToPiArrayLocal(path(:,3));
            return;
        end
    end

    % 情况3：struct
    if isstruct(interpStates)
        f = fieldnames(interpStates);
        xName = findFirstMatchingVar(f, {'x','X'});
        yName = findFirstMatchingVar(f, {'y','Y'});
        yawName = findFirstMatchingVar(f, {'theta','Theta','yaw','Yaw','Heading'});
        if ~isempty(xName) && ~isempty(yName) && ~isempty(yawName)
            path = [interpStates.(xName), interpStates.(yName), interpStates.(yawName)];
            path(:,3) = wrapToPiArrayLocal(path(:,3));
            return;
        end
    end

    error('无法识别 interpolate 的输出格式，请检查你的 MATLAB 版本。');
end
function name = findFirstMatchingVar(varList, candidates)
    name = '';
    for i = 1:numel(candidates)
        idx = find(strcmpi(varList, candidates{i}), 1, 'first');
        if ~isempty(idx)
            name = varList{idx};
            return;
        end
    end
end
function motionCost = computeStage1MotionCostRS_MATLAB( ...
    rsPath, baseCost, rsLastDir, parentDir, rsLastSteerCmd, parentSteerCmd, plannerParam)
% 对 RS 连接段计算代价
%
% 输入:
%   rsPath         : [x y yaw]
%   baseCost       : 基础长度代价（通常等于路径长）
%   rsLastDir      : RS 最后一段方向
%   parentDir      : 父节点运动方向
%   rsLastSteerCmd : RS 最后一段近似转向
%   parentSteerCmd : 父节点转向
%
% 说明:
%   对 RS 段内部的前进/倒车切换做额外惩罚，更符合泊车需求

    if isempty(rsPath) || size(rsPath,1) < 2
        motionCost = inf;
        return;
    end

    motionCost = baseCost;

    dirs = inferDirectionsFromPath(rsPath);

    if isempty(dirs)
        dirs = rsLastDir;
    end

    % 倒车长度比例惩罚
    reverseMask = (dirs < 0);
    reverseRatio = nnz(reverseMask) / max(1, numel(dirs));
    motionCost = motionCost * (1 + reverseRatio * (plannerParam.stage1.reversePenalty - 1));

    % 与父段之间的档位切换
    if parentDir ~= 0 && ~isempty(dirs) && dirs(1) ~= parentDir
        motionCost = motionCost + plannerParam.stage1.gearSwitchPenalty;
    end

    % RS 段内部档位切换
    if numel(dirs) >= 2
        gearSwitchCount = nnz(diff(dirs) ~= 0);
        motionCost = motionCost + gearSwitchCount * plannerParam.stage1.gearSwitchPenalty;
    end

    % 起始即倒车惩罚
    if ~isempty(dirs) && dirs(1) < 0 && parentDir >= 0
        motionCost = motionCost + plannerParam.stage1.reverseStartPenalty;
    end

    % 短倒车片段惩罚
    reverseRuns = getDirectionRuns(dirs, rsPath);
    for i = 1:length(reverseRuns)
        if reverseRuns(i).dir < 0 && reverseRuns(i).length < plannerParam.stage1.shortReverseThresh
            motionCost = motionCost + plannerParam.stage1.shortReversePenalty;
        end
    end

    % 转向代价：用航向变化近似
    yawDiff = diff(unwrap(rsPath(:,3)));
    motionCost = motionCost + plannerParam.stage1.steerPenalty * sum(abs(yawDiff));

    % 与父段转向变化惩罚
    motionCost = motionCost + plannerParam.stage1.steerChangePenalty * abs(rsLastSteerCmd - parentSteerCmd);
end
function dirs = inferDirectionsFromPath(path)
% 根据离散路径推断每一小段是前进还是倒车
% 输出 dirs 长度 = size(path,1)-1，元素为 1 或 -1

    if isempty(path) || size(path,1) < 2
        dirs = [];
        return;
    end

    dirs = zeros(size(path,1)-1, 1);

    for i = 1:size(path,1)-1
        p1 = path(i,1:2);
        p2 = path(i+1,1:2);
        yaw = path(i,3);

        moveVec = p2 - p1;
        headVec = [cos(yaw), sin(yaw)];

        if dot(moveVec, headVec) >= 0
            dirs(i) = 1;
        else
            dirs(i) = -1;
        end
    end
end
function runs = getDirectionRuns(dirs, path)
% 将方向序列分成若干连续段，并统计每段路径长度

    runs = struct('dir', {}, 'length', {});

    if isempty(dirs)
        return;
    end

    startIdx = 1;
    currDir = dirs(1);

    for i = 2:length(dirs)
        if dirs(i) ~= currDir
            segLen = estimatePathLength(path(startIdx:(i), :));
            runs(end+1).dir = currDir; %#ok<AGROW>
            runs(end).length = segLen;
            startIdx = i;
            currDir = dirs(i);
        end
    end

    segLen = estimatePathLength(path(startIdx:(length(dirs)+1), :));
    runs(end+1).dir = currDir;
    runs(end).length = segLen;
end
function steerCmd = estimateLastSteerCmdFromPath(path)
% 从离散路径最后几步估计末段转向趋势
% 这里只是为了兼容你原有的代价接口，不追求物理精确 steer angle

    steerCmd = 0;

    if isempty(path) || size(path,1) < 3
        return;
    end

    n = size(path,1);
    i1 = max(1, n-2);
    i2 = n-1;
    i3 = n;

    yaw1 = path(i1,3);
    yaw2 = path(i2,3);
    yaw3 = path(i3,3);

    dyaw1 = wrapToPiLocal(yaw2 - yaw1);
    dyaw2 = wrapToPiLocal(yaw3 - yaw2);

    steerCmd = 0.5 * (dyaw1 + dyaw2);
end
function a = wrapToPiArrayLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end
function checkRSToolboxAvailability()
    hasRS = (exist('reedsSheppConnection', 'file') == 2 || ...
             exist('reedsSheppConnection', 'class') == 8);
    if ~hasRS
        error(['当前 MATLAB 环境未检测到 reedsSheppConnection。', ...
               '方案 A 需要 Navigation Toolbox 支持。']);
    end
end
function metrics = evaluatePlannerPerformance(goalReached, bestFinalPathDense, bestStage2Path, bestTree, bestStat, bestCandIdx, runtimeTotal)
% 评估自动泊车规划算法性能
%
% 输入:
%   goalReached        - 是否规划成功 (true/false)
%   bestFinalPathDense - 最终完整路径 [x y yaw]
%   bestStage2Path     - 第二段路径 [x y yaw]
%   bestTree           - RRT* 树
%   bestStat           - 统计信息结构体
%   bestCandIdx        - 成功使用的候选编号
%   runtimeTotal       - 总运行时间（秒）
%
% 输出:
%   metrics            - 性能指标结构体

    metrics = struct();

    % ===== 基本信息 =====
    metrics.success      = logical(goalReached);
    metrics.runtimeTotal = runtimeTotal;
    metrics.candidateIndex = [];

    % ===== 默认值，防止失败时字段缺失 =====
    metrics.pathLengthTotal   = inf;
    metrics.pathLengthStage1  = inf;
    metrics.pathLengthStage2  = inf;
    metrics.numPathPoints     = 0;
    metrics.numTreeNodes      = 0;
    metrics.numAcceptedNodes  = 0;

    metrics.failSteer         = NaN;
    metrics.failStateInvalid  = NaN;
    metrics.failPathCollision = NaN;
    metrics.failGoalConnect   = NaN;

    % ===== 若成功，则计算路径相关指标 =====
    if goalReached && ~isempty(bestFinalPathDense)
        metrics.pathLengthTotal = computePathLengthMetric(bestFinalPathDense);
        metrics.numPathPoints   = size(bestFinalPathDense, 1);
        metrics.candidateIndex  = bestCandIdx;

        if ~isempty(bestStage2Path)
            metrics.pathLengthStage2 = computePathLengthMetric(bestStage2Path);
            metrics.pathLengthStage1 = metrics.pathLengthTotal - metrics.pathLengthStage2;
        else
            metrics.pathLengthStage2 = 0;
            metrics.pathLengthStage1 = metrics.pathLengthTotal;
        end
    end

    % ===== 树规模指标 =====
    if ~isempty(bestTree)
        metrics.numTreeNodes = size(bestTree, 1);
    end

    % ===== RRT 统计 =====
    if ~isempty(bestStat)
        if isfield(bestStat, 'accepted')
            metrics.numAcceptedNodes = bestStat.accepted;
        end
        if isfield(bestStat, 'failSteer')
            metrics.failSteer = bestStat.failSteer;
        end
        if isfield(bestStat, 'failStateInvalid')
            metrics.failStateInvalid = bestStat.failStateInvalid;
        end
        if isfield(bestStat, 'failPathCollision')
            metrics.failPathCollision = bestStat.failPathCollision;
        end
        if isfield(bestStat, 'failGoalConnect')
            metrics.failGoalConnect = bestStat.failGoalConnect;
        end
    end
end
function L = computePathLengthMetric(path)
% 计算路径总长度
% 输入 path 为 N×2 或 N×3，默认只取前两列 [x y]

    if isempty(path) || size(path,1) < 2
        L = 0;
        return;
    end

    dxy = diff(path(:,1:2), 1, 1);
    L = sum(sqrt(sum(dxy.^2, 2)));
end