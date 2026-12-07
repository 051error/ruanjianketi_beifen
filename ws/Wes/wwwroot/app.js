const apiBase = '/api/tasks';
const stationsApi = '/api/stations';
let autoRefreshTimer = null;
let currentStations = [];

document.addEventListener('DOMContentLoaded', () => {
    const form = document.getElementById('createTaskForm');
    const autoRefreshToggle = document.getElementById('chkAutoRefresh');

    form.addEventListener('submit', handleCreateTask);
    autoRefreshToggle.addEventListener('change', handleAutoRefreshToggle);

    // 初始加载地图站点与任务列表
    loadStations(false);
    loadTasks();
    updateContinuousStatus();
    startAutoRefresh();
});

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

    // 下拉框填充
    const allForSource = pickStations.length > 0 ? pickStations : stations;
    const allForDest = dropStations.length > 0 ? dropStations : stations;

    sourceSelect.innerHTML = '<option value="">-- 选择起点 --</option>' +
        allForSource.map(s => `<option value="${escapeHtml(s.name)}">${escapeHtml(s.name)} (ID:${s.id})</option>`).join('');

    destSelect.innerHTML = '<option value="">-- 选择终点 --</option>' +
        allForDest.map(s => `<option value="${escapeHtml(s.name)}">${escapeHtml(s.name)} (ID:${s.id})</option>`).join('');

    // 快捷链接填充 (最多展示前 4 个)
    if (sourcePresets) {
        const topPicks = allForSource.slice(0, 4);
        sourcePresets.innerHTML = '快捷: ' + topPicks.map(s =>
            `<a href="javascript:void(0)" onclick="setSource('${escapeHtml(s.name)}')">${escapeHtml(s.name)}</a>`
        ).join(' ');
    }

    if (destPresets) {
        const topDrops = allForDest.slice(0, 6);
        destPresets.innerHTML = '快捷: ' + topDrops.map(s =>
            `<a href="javascript:void(0)" onclick="setDest('${escapeHtml(s.name)}')">${escapeHtml(s.name)}</a>`
        ).join(' ');
    }

    // 若当前输入框为空或旧名称不在新地图中，自动预选第一个
    const sourceInput = document.getElementById('sourceInput');
    const destInput = document.getElementById('destInput');

    const sourceValid = stations.some(s => s.name === sourceInput.value || String(s.id) === sourceInput.value);
    if (!sourceValid && allForSource.length > 0) {
        setSource(allForSource[0].name);
    }

    const destValid = stations.some(s => s.name === destInput.value || String(s.id) === destInput.value);
    if (!destValid && allForDest.length > 0) {
        setDest(allForDest[0].name);
    }
}

function onSourceSelectChange(sel) {
    if (sel.value) setSource(sel.value);
}

function onDestSelectChange(sel) {
    if (sel.value) setDest(sel.value);
}

function setSource(val) {
    document.getElementById('sourceInput').value = val;
    const sel = document.getElementById('sourceSelect');
    if (sel) sel.value = val;
}

function setDest(val) {
    document.getElementById('destInput').value = val;
    const sel = document.getElementById('destSelect');
    if (sel) sel.value = val;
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
            source: source,
            destination: destination,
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

async function loadTasks() {
    try {
        const res = await fetch(apiBase);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const tasks = await res.json();
        renderTasks(tasks);
        updateConnStatus(true);
    } catch (err) {
        console.warn('获取任务列表失败', err);
        updateConnStatus(false, err.message);
    }
}

function renderTasks(tasks) {
    const tbody = document.getElementById('taskTableBody');
    const countText = document.getElementById('taskCountText');

    if (!tasks || tasks.length === 0) {
        tbody.innerHTML = '<tr><td colspan="7" class="empty-cell">当前暂无搬运任务，请在上方创建任务</td></tr>';
        countText.textContent = '共 0 条任务';
        return;
    }

    countText.textContent = `共 ${tasks.length} 条任务`;

    tbody.innerHTML = tasks.map(t => {
        const statusBadge = getStatusBadge(t.status);
        const errorText = t.errorMessage ? `<span class="cell-error">${escapeHtml(t.errorMessage)}</span>` : '<span style="color: #94a3b8;">-</span>';
        const formattedTime = formatDateTime(t.updatedAt);

        return `
            <tr>
                <td><strong>${escapeHtml(t.taskId)}</strong></td>
                <td><span class="tip-tag">${escapeHtml(t.taskType || 'Move')}</span></td>
                <td>${escapeHtml(t.source)}</td>
                <td>${escapeHtml(t.destination)}</td>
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
                showFeedback('持续派发模式已停止，RCS 执行完剩余任务后自动待命', true);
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
