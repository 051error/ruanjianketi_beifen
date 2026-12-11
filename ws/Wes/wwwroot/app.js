const apiBase = '/api/tasks';
const stationsApi = '/api/stations';
const protocolApi = '/api/protocol';
let autoRefreshTimer = null;
let currentStations = [];
let currentTasks = [];
let clearedCompletedTaskIds = new Set();
let activeMonitorTab = 'tasks';

document.addEventListener('DOMContentLoaded', () => {
    const form = document.getElementById('createTaskForm');
    const autoRefreshToggle = document.getElementById('chkAutoRefresh');

    form.addEventListener('submit', handleCreateTask);
    autoRefreshToggle.addEventListener('change', handleAutoRefreshToggle);

    // 初始加载当前通信协议、地图站点与任务列表
    loadProtocolStatus();
    loadStations(false);
    loadTasks();
    loadRobots();
    updateContinuousStatus();
    startAutoRefresh();
});

async function loadProtocolStatus() {
    try {
        const res = await fetch(protocolApi);
        if (!res.ok) return;
        const data = await res.json();
        const sel = document.getElementById('selProtocol');
        const badge = document.getElementById('protoBadge');
        if (sel) sel.value = data.protocol;
        if (badge) {
            badge.textContent = `${data.protocolName}:${data.port}`;
            if (data.protocol === 'Tcp') {
                badge.style.backgroundColor = '#fef3c7';
                badge.style.color = '#b45309';
            } else if (data.protocol === 'Udp') {
                badge.style.backgroundColor = '#f3e8ff';
                badge.style.color = '#7e22ce';
            } else {
                badge.style.backgroundColor = '#e0f2fe';
                badge.style.color = '#0369a1';
            }
        }
    } catch { }
}

async function onProtocolChange(sel) {
    const proto = sel.value;
    try {
        const res = await fetch(`${protocolApi}?type=${proto}`, { method: 'POST' });
        if (res.ok) {
            const data = await res.json();
            showFeedback(`通信协议已切换为 ${data.protocolName} (端口: ${data.port})，后续下发与查询均走 ${data.protocolName}`, true);
            await loadProtocolStatus();
            await loadStations(false);
            await loadTasks();
        } else {
            showFeedback('切换通信协议失败', false);
        }
    } catch (err) {
        showFeedback(`切换通信协议异常: ${err.message}`, false);
    }
}

async function loadStations(isManual) {
    const stationCountText = document.getElementById('stationCountText');
    try {
        const res = await fetch(stationsApi);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        currentStations = await res.json();

        renderStationDropdowns(currentStations);
        if (stationCountText) {
            stationCountText.textContent = `当前地图: 共 ${currentStations.length} 个站点`;
        }
        if (isManual) {
            showFeedback(`地图站点同步成功！共载入 ${currentStations.length} 个站点`, true);
        }
    } catch (err) {
        console.warn('获取地图站点失败', err);
        if (stationCountText) {
            stationCountText.textContent = '地图站点同步失败';
        }
        if (isManual) {
            showFeedback(`同步地图站点失败: ${err.message}`, false);
        }
    }
}

function renderStationDropdowns(stations) {
    const sourceSelect = document.getElementById('sourceSelect');
    const destSelect = document.getElementById('destSelect');
    const sourcePresets = document.getElementById('sourcePresets');
    const destPresets = document.getElementById('destPresets');

    if (!stations || stations.length === 0) return;

    // 分离 Pick 与 Drop 站点
    const pickStations = stations.filter(s => (s.type || '').toLowerCase() === 'pick');
    const dropStations = stations.filter(s => (s.type || '').toLowerCase() === 'drop');

    // 为每个站点计算规范映射编号 (例如单上货区直接显示 "上货区"，卸货区规范显示 "卸货区-1", "卸货区-2"...)
    pickStations.forEach((s, idx) => {
        s.displayName = pickStations.length === 1 ? '上货区' : `上货区-${idx + 1}`;
    });
    dropStations.forEach((s, idx) => {
        s.displayName = `卸货区-${idx + 1}`;
    });

    const allForSource = pickStations.length > 0 ? pickStations : stations;
    const allForDest = dropStations.length > 0 ? dropStations : stations;

    // 下拉框直接显示规范映射编号 (如 "上货区", "卸货区-1")
    sourceSelect.innerHTML = '<option value="">-- 选择起点 --</option>' +
        allForSource.map(s => `<option value="${escapeHtml(s.displayName)}">${escapeHtml(s.displayName)}</option>`).join('');

    destSelect.innerHTML = '<option value="">-- 选择终点 --</option>' +
        allForDest.map(s => `<option value="${escapeHtml(s.displayName)}">${escapeHtml(s.displayName)}</option>`).join('');

    // 快捷链接同步显示规范编号
    if (sourcePresets) {
        const topPicks = allForSource.slice(0, 4);
        sourcePresets.innerHTML = '快捷: ' + topPicks.map(s =>
            `<a href="javascript:void(0)" onclick="setSource('${escapeHtml(s.displayName)}')">${escapeHtml(s.displayName)}</a>`
        ).join(' ');
    }

    if (destPresets) {
        const topDrops = allForDest.slice(0, 8);
        destPresets.innerHTML = '快捷: ' + topDrops.map(s =>
            `<a href="javascript:void(0)" onclick="setDest('${escapeHtml(s.displayName)}')">${escapeHtml(s.displayName)}</a>`
        ).join(' ');
    }

    // 若当前输入框为空或旧名称不在新地图中，自动预选第一个
    const sourceInput = document.getElementById('sourceInput');
    const destInput = document.getElementById('destInput');

    const sourceValid = stations.some(s => s.displayName === sourceInput.value || s.name === sourceInput.value || String(s.id) === sourceInput.value);
    if (!sourceValid && allForSource.length > 0) {
        setSource(allForSource[0].displayName);
    }

    const destValid = stations.some(s => s.displayName === destInput.value || s.name === destInput.value || String(s.id) === destInput.value);
    if (!destValid && allForDest.length > 0) {
        setDest(allForDest[0].displayName);
    }
}

function findStationByInput(val) {
    if (!val || !currentStations || currentStations.length === 0) return null;
    const trimmed = String(val).trim().toLowerCase();
    // 1. 优先匹配规范映射名 (如 "卸货区-1")
    let st = currentStations.find(s => (s.displayName || '').toLowerCase() === trimmed);
    if (st) return st;
    // 2. 匹配地图原始名称 (如 "卸货区-127")
    st = currentStations.find(s => (s.name || '').toLowerCase() === trimmed);
    if (st) return st;
    // 3. 匹配数字 ID
    st = currentStations.find(s => String(s.id) === trimmed);
    return st || null;
}

function resolveStationParam(val) {
    const st = findStationByInput(val);
    // 如果匹配到地图站点，向 RCS 提交其原始名称或 ID，确保 RCS 完全能识别
    return st ? st.name : val;
}

function onSourceSelectChange(sel) {
    if (sel.value) setSource(sel.value);
}

function onDestSelectChange(sel) {
    if (sel.value) setDest(sel.value);
}

function onSourceInputManual(val) {
    const sel = document.getElementById('sourceSelect');
    if (sel) {
        const st = findStationByInput(val);
        sel.value = st ? st.displayName : '';
    }
}

function onDestInputManual(val) {
    const sel = document.getElementById('destSelect');
    if (sel) {
        const st = findStationByInput(val);
        sel.value = st ? st.displayName : '';
    }
}

function setSource(val) {
    const st = findStationByInput(val);
    const displayVal = st ? st.displayName : val;
    document.getElementById('sourceInput').value = displayVal;
    const sel = document.getElementById('sourceSelect');
    if (sel) sel.value = displayVal;
}

function setDest(val) {
    const st = findStationByInput(val);
    const displayVal = st ? st.displayName : val;
    document.getElementById('destInput').value = displayVal;
    const sel = document.getElementById('destSelect');
    if (sel) sel.value = displayVal;
}

function formatStationDisplay(stationText) {
    const st = findStationByInput(stationText);
    if (st) {
        return escapeHtml(st.displayName || st.name);
    }
    return escapeHtml(stationText);
}

function generateRandomTask() {
    if (!currentStations || currentStations.length === 0) {
        showFeedback('暂无可用地图站点，请先点击【同步地图站点】', false);
        return;
    }

    const picks = currentStations.filter(s => (s.type || '').toLowerCase() === 'pick');
    const drops = currentStations.filter(s => (s.type || '').toLowerCase() === 'drop');

    const sourceCandidates = picks.length > 0 ? picks : currentStations;
    const destCandidates = drops.length > 0 ? drops : currentStations;

    const pick = sourceCandidates[Math.floor(Math.random() * sourceCandidates.length)];
    let dest = destCandidates[Math.floor(Math.random() * destCandidates.length)];

    // 避免起终点相同
    if (destCandidates.length > 1 && dest.id === pick.id) {
        dest = destCandidates.find(s => s.id !== pick.id) || dest;
    }

    setSource(pick.name);
    setDest(dest.name);
    document.getElementById('taskIdInput').value = '';
}

async function handleCreateTask(e) {
    e.preventDefault();

    const submitBtn = document.getElementById('btnSubmit');
    const feedback = document.getElementById('formFeedback');
    const source = document.getElementById('sourceInput').value.trim();
    const destination = document.getElementById('destInput').value.trim();
    const customTaskId = document.getElementById('taskIdInput').value.trim();

    if (!source || !destination) {
        showFeedback('请完整填写搬运起点与终点', false);
        return;
    }

    if (source.toLowerCase() === destination.toLowerCase()) {
        showFeedback('搬运起点与终点不能相同', false);
        return;
    }

    submitBtn.disabled = true;
    showFeedback('正在下发任务...', null);

    try {
        const payload = {
            source: resolveStationParam(source),
            destination: resolveStationParam(destination),
            taskId: customTaskId || null,
            taskType: 'Move'
        };

        const res = await fetch(apiBase, {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(payload)
        });

        const data = await res.json();

        if (res.ok) {
            showFeedback(`任务下发成功! TaskId: ${data.taskId}`, true);
            document.getElementById('taskIdInput').value = '';
            await loadTasks();
        } else {
            showFeedback(`创建失败: ${data.error || res.statusText}`, false);
        }
    } catch (err) {
        showFeedback(`网络或服务请求异常: ${err.message}`, false);
    } finally {
        submitBtn.disabled = false;
    }
}

function showFeedback(msg, isSuccess) {
    const feedback = document.getElementById('formFeedback');
    feedback.textContent = msg;
    feedback.className = 'form-feedback';
    if (isSuccess === true) feedback.classList.add('success');
    if (isSuccess === false) feedback.classList.add('error');
}

function switchMonitorTab(tab) {
    activeMonitorTab = tab;
    const btnTasks = document.getElementById('tabBtnTasks');
    const btnRobots = document.getElementById('tabBtnRobots');
    const contentTasks = document.getElementById('tabContentTasks');
    const contentRobots = document.getElementById('tabContentRobots');
    const taskBarActions = document.getElementById('taskBarActions');
    const robotBarActions = document.getElementById('robotBarActions');

    if (tab === 'tasks') {
        btnTasks.className = 'btn btn-sm btn-primary';
        btnRobots.className = 'btn btn-sm btn-secondary';
        contentTasks.style.display = 'block';
        contentRobots.style.display = 'none';
        taskBarActions.style.display = 'flex';
        robotBarActions.style.display = 'none';
        loadTasks();
    } else {
        btnRobots.className = 'btn btn-sm btn-primary';
        btnTasks.className = 'btn btn-sm btn-secondary';
        contentRobots.style.display = 'block';
        contentTasks.style.display = 'none';
        robotBarActions.style.display = 'flex';
        taskBarActions.style.display = 'none';
        loadRobots();
    }
}

function clearCompletedTasks() {
    const toClear = (currentTasks || []).filter(t => {
        const s = (t.status || '').toLowerCase();
        return (s === 'completed' || s === 'failed') && !clearedCompletedTaskIds.has(t.taskId);
    });

    if (toClear.length > 0) {
        toClear.forEach(t => clearedCompletedTaskIds.add(t.taskId));
    }
    renderTasks(currentTasks);
}

async function loadTasks() {
    try {
        const res = await fetch(apiBase);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        currentTasks = await res.json();
        renderTasks(currentTasks);
        updateConnStatus(true);
    } catch (err) {
        console.warn('获取任务列表失败', err);
        updateConnStatus(false, err.message);
    }
}

function renderTasks(tasks) {
    const tbody = document.getElementById('taskTableBody');
    const countText = document.getElementById('taskCountText');

    // 1. 统计数量依然基于全量任务进行计算，确保已完成条数不被清零
    const totalCount = tasks ? tasks.length : 0;
    const activeCount = (tasks || []).filter(t => {
        const s = (t.status || '').toLowerCase();
        return s === 'pending' || s === 'running';
    }).length;
    const completedCount = totalCount - activeCount;

    if (countText) {
        countText.textContent = `共 ${totalCount} 条任务 (未完成: ${activeCount} 条 | 已完成: ${completedCount} 条)`;
    }

    // 2. 表格中只呈现未被清理的任务行，缩减看板长度
    const visibleTasks = (tasks || []).filter(t => !clearedCompletedTaskIds.has(t.taskId));

    if (!visibleTasks || visibleTasks.length === 0) {
        const emptyMsg = (totalCount > 0 && activeCount === 0)
            ? '已完成任务已从看板清除，统计行已为您保留历史数据'
            : '当前暂无搬运任务，请在上方创建任务';
        tbody.innerHTML = `<tr><td colspan="7" class="empty-cell">${emptyMsg}</td></tr>`;
        return;
    }

    tbody.innerHTML = visibleTasks.map(t => {
        const statusBadge = getStatusBadge(t.status);
        const errorText = t.errorMessage ? `<span class="cell-error">${escapeHtml(t.errorMessage)}</span>` : '<span style="color: #94a3b8;">-</span>';
        const formattedTime = formatDateTime(t.updatedAt);
        const sourceHtml = formatStationDisplay(t.source);
        const destHtml = formatStationDisplay(t.destination);

        return `
            <tr>
                <td><strong>${escapeHtml(t.taskId)}</strong></td>
                <td><span class="tip-tag">${escapeHtml(t.taskType || 'Move')}</span></td>
                <td>${sourceHtml}</td>
                <td>${destHtml}</td>
                <td>${statusBadge}</td>
                <td>${errorText}</td>
                <td>${formattedTime}</td>
            </tr>
        `;
    }).join('');
}

function getStatusBadge(status) {
    const st = (status || 'Pending').toLowerCase();
    switch (st) {
        case 'pending':
            return '<span class="badge-status badge-pending">Pending 待处理</span>';
        case 'running':
            return '<span class="badge-status badge-running">Running 执行中</span>';
        case 'completed':
            return '<span class="badge-status badge-completed">Completed 已完成</span>';
        case 'failed':
            return '<span class="badge-status badge-failed">Failed 已失败</span>';
        default:
            return `<span class="badge-status">${escapeHtml(status)}</span>`;
    }
}

function formatDateTime(isoString) {
    if (!isoString) return '-';
    try {
        const d = new Date(isoString);
        return d.toLocaleTimeString('zh-CN', { hour12: false }) + '.' + String(d.getMilliseconds()).padStart(3, '0');
    } catch {
        return isoString;
    }
}

function escapeHtml(str) {
    if (!str) return '';
    return String(str)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;')
        .replace(/'/g, '&#039;');
}

function handleAutoRefreshToggle(e) {
    if (e.target.checked) {
        startAutoRefresh();
    } else {
        stopAutoRefresh();
    }
}

function startAutoRefresh() {
    stopAutoRefresh();
    autoRefreshTimer = setInterval(() => {
        loadTasks();
        loadRobots();
        updateContinuousStatus();
    }, 1000);
}

let isContinuousRunning = false;

async function toggleContinuousDispatch() {
    const btn = document.getElementById('btnToggleContinuous');
    const intervalSelect = document.getElementById('selContinuousInterval');
    const interval = parseFloat(intervalSelect.value) || 3.5;

    btn.disabled = true;
    try {
        if (!isContinuousRunning) {
            const res = await fetch(`/api/dispatch/continuous/start?interval=${interval}`, { method: 'POST' });
            if (res.ok) {
                isContinuousRunning = true;
                showFeedback(`持续派发模式已开启 (每 ${interval} 秒下发一单)`, true);
            } else {
                showFeedback('开启持续派发失败', false);
            }
        } else {
            const res = await fetch('/api/dispatch/continuous/stop', { method: 'POST' });
            if (res.ok) {
                isContinuousRunning = false;
            } else {
                showFeedback('停止持续派发失败', false);
            }
        }
        await updateContinuousStatus();
        await loadTasks();
    } catch (err) {
        showFeedback(`操作异常: ${err.message}`, false);
    } finally {
        btn.disabled = false;
    }
}

async function updateContinuousStatus() {
    try {
        const res = await fetch('/api/dispatch/continuous/status');
        if (!res.ok) return;
        const status = await res.json();
        isContinuousRunning = status.isRunning;

        const btn = document.getElementById('btnToggleContinuous');
        const badge = document.getElementById('continuousStatusBadge');

        if (status.isRunning) {
            btn.innerHTML = '⏹ 停止持续派发';
            btn.className = 'btn btn-sm btn-primary';
            btn.style.backgroundColor = '#dc2626';
            btn.style.color = '#fff';

            badge.textContent = `🟢 持续派发中 (${status.dispatchedCount} 单)`;
            badge.style.backgroundColor = '#dcfce7';
            badge.style.color = '#15803d';
        } else {
            btn.innerHTML = '▶ 开启持续派发';
            btn.className = 'btn btn-sm btn-secondary';
            btn.style.backgroundColor = '';
            btn.style.color = '';

            badge.textContent = status.dispatchedCount > 0 ? `已派发 ${status.dispatchedCount} 单 (已停止)` : '未开启';
            badge.style.backgroundColor = '#f1f5f9';
            badge.style.color = '#64748b';
        }
    } catch { }
}

function stopAutoRefresh() {
    if (autoRefreshTimer) {
        clearInterval(autoRefreshTimer);
        autoRefreshTimer = null;
    }
}

function updateConnStatus(isOnline, errMsg) {
    const indicator = document.querySelector('.status-indicator');
    const text = document.getElementById('connStatus');

    if (isOnline) {
        indicator.className = 'status-indicator live';
        text.textContent = '系统运行中';
    } else {
        indicator.className = 'status-indicator';
        text.textContent = errMsg ? `连接异常: ${errMsg}` : '离线';
    }
}

async function loadRobots() {
    const robotCountText = document.getElementById('robotCountText');
    const tabRobotBadge = document.getElementById('tabRobotBadge');
    const tbody = document.getElementById('robotTableBody');
    try {
        const res = await fetch('/api/robots');
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const data = await res.json();

        if (data.success && data.robots) {
            renderRobots(data.robots, data.activeMode);
            updateSystemMetrics(data);
            if (tabRobotBadge) {
                tabRobotBadge.textContent = `${data.totalCount}台`;
            }
            if (robotCountText) {
                robotCountText.textContent = `共 ${data.totalCount} 台机器人 (当前在线: ${data.currentOnlineRobots || 0} 台 | 模式: ${data.activeMode || '未知'})`;
            }
        } else {
            const err = data.errorMessage || '读取失败';
            if (robotCountText) robotCountText.textContent = err;
            const updateTimeEl = document.getElementById('metricsUpdateTime');
            if (updateTimeEl) {
                updateTimeEl.textContent = `❌ 同步异常: ${err}`;
                updateTimeEl.style.color = '#dc2626';
            }
        }
    } catch (err) {
        const errMsg = `通信异常: ${err.message}`;
        if (robotCountText) robotCountText.textContent = errMsg;
        const updateTimeEl = document.getElementById('metricsUpdateTime');
        if (updateTimeEl) {
            updateTimeEl.textContent = `❌ ${errMsg}`;
            updateTimeEl.style.color = '#dc2626';
        }
    }
}

function updateSystemMetrics(data) {
    if (!data) return;
    const setText = (id, text) => {
        const el = document.getElementById(id);
        if (el) el.textContent = text;
    };

    setText('metricCurrentRobots', data.currentOnlineRobots != null ? data.currentOnlineRobots : 0);
    setText('metricMaxRobots', data.maxOnlineRobots != null ? data.maxOnlineRobots : 0);

    const avgWait = data.averageTaskWaitDurationSeconds != null ? data.averageTaskWaitDurationSeconds : 0.0;
    setText('metricAvgTaskWait', avgWait.toFixed(1));

    const simTime = data.simulationTime != null ? data.simulationTime : 0.0;
    setText('metricSimTime', simTime.toFixed(1));

    setText('metricCompletedTasks', data.completedTasksCount != null ? data.completedTasksCount : 0);

    const eff = data.taskEfficiencyPerMinute != null ? data.taskEfficiencyPerMinute : 0.0;
    setText('metricEfficiency', eff.toFixed(1));
    const hourlyRate = (eff * 60).toFixed(0);
    setText('metricHourlyRate', `${hourlyRate} 件/时`);

    const robotWait = data.averageRobotWaitSeconds != null ? data.averageRobotWaitSeconds : 0.0;
    setText('metricAvgRobotWait', robotWait.toFixed(1));

    const colCount = data.totalCollisionCount != null ? data.totalCollisionCount : 0;
    setText('metricCollisionCount', colCount);
    const colBadge = document.getElementById('metricCollisionBadge');
    if (colBadge) {
        if (colCount > 0) {
            colBadge.className = 'badge-status badge-failed';
            colBadge.textContent = '异常告警';
        } else {
            colBadge.className = 'badge-status badge-completed';
            colBadge.textContent = '零碰撞安全';
        }
    }

    const now = new Date();
    const timeStr = now.toLocaleTimeString('zh-CN', { hour12: false });
    const updateTimeEl = document.getElementById('metricsUpdateTime');
    if (updateTimeEl) {
        updateTimeEl.style.color = '';
        updateTimeEl.textContent = `最后同步: ${timeStr}`;
    }
}

function renderRobots(robots, mode) {
    const tbody = document.getElementById('robotTableBody');
    if (!robots || robots.length === 0) {
        tbody.innerHTML = '<tr><td colspan="9" class="empty-cell">当前暂无活动机器人</td></tr>';
        return;
    }

    tbody.innerHTML = robots.map(r => {
        const statusBadge = getRobotStatusBadge(r.statusText);
        const taskText = r.currentExternalTaskId
            ? `<span class="tip-tag" style="background:#eff6ff;color:#1d4ed8;font-weight:600;">${escapeHtml(r.currentExternalTaskId)}</span>`
            : '<span style="color:#94a3b8;">-</span>';
        const cargoText = r.hasCargo
            ? '<span style="color:#16a34a;font-weight:bold;">载货</span>'
            : '<span style="color:#94a3b8;">空载</span>';
        const batteryColor = r.battery > 50 ? '#16a34a' : (r.battery > 20 ? '#d97706' : '#dc2626');

        return `
            <tr>
                <td><strong>#${r.id}</strong></td>
                <td>${statusBadge}</td>
                <td>(${r.gridX}, ${r.gridY})</td>
                <td>(${r.worldX.toFixed(2)}, ${r.worldY.toFixed(2)})</td>
                <td>${escapeHtml(r.targetText || '-')}</td>
                <td>${r.linearSpeed.toFixed(2)}</td>
                <td>${cargoText}</td>
                <td>${taskText}</td>
                <td><span style="color:${batteryColor};font-weight:600;">${r.battery.toFixed(0)}%</span></td>
            </tr>
        `;
    }).join('');
}

function getRobotStatusBadge(statusText) {
    const st = statusText || '空闲';
    if (st.includes('装货') || st.includes('卸货')) {
        return `<span class="badge-status" style="background:#fef3c7;color:#b45309;">${escapeHtml(st)}</span>`;
    }
    if (st.includes('前往') || st.includes('送货') || st.includes('行进')) {
        return `<span class="badge-status badge-running">${escapeHtml(st)}</span>`;
    }
    if (st.includes('等待')) {
        return `<span class="badge-status" style="background:#f1f5f9;color:#64748b;">${escapeHtml(st)}</span>`;
    }
    return `<span class="badge-status">${escapeHtml(st)}</span>`;
}
