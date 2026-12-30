// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
'use strict';
const $ = (id) => document.getElementById(id);
const canvas = $('canvas'),
    ctx = canvas.getContext('2d');
const main = document.querySelector('main'),
    dialog = $('dialog'),
    content = $('content');
const controls = [...document.querySelectorAll('#checks input')];
const visible = (name) => controls.find((input) => input.value === name)?.checked;
const icon = (name) => '<svg><use href="#i-' + name + '"/></svg>';
const radians = Math.PI / 180;
const layers = new Map();
let state = {},
    connected = false,
    mode = '',
    navMode = 'localization',
    target = null,
    following = false;
let width,
    height,
    scale = 25,
    center = [0, 0],
    autoFit = true,
    pointer = null,
    mapId = '';
let bytes = 0,
    lastRate = performance.now(),
    toastHandle,
    loading = false,
    delay = 100;
$('host').textContent = location.hostname;
$('layers').classList.toggle('collapsed', innerWidth < 960);

function toast(message) {
    $('toast').textContent = message;
    $('toast').hidden = false;
    clearTimeout(toastHandle);
    toastHandle = setTimeout(() => ($('toast').hidden = true), 3800);
}

function world(x, y) {
    return [center[0] + (x - width / 2) / scale, center[1] - (y - height / 2) / scale];
}

function screen(x, y) {
    return [width / 2 + (x - center[0]) * scale, height / 2 - (y - center[1]) * scale];
}

function transform(x, y, frame) {
    if (!frame) return [x, y];
    const [tx, ty, a] = frame;
    return [tx + x * Math.cos(a) - y * Math.sin(a), ty + y * Math.cos(a) + x * Math.sin(a)];
}

function fit() {
    autoFit = true;
    following = false;
    const m = state.layers?.map || state.layers?.preview;
    if (m) {
        const w = m.w * m.res,
            h = m.h * m.res;
        const cos = Math.abs(Math.cos(m.yaw)),
            sin = Math.abs(Math.sin(m.yaw));
        center = transform(w / 2, h / 2, [m.x, m.y, m.yaw]);
        scale = Math.min((width * 0.94) / (w * cos + h * sin), (height * 0.88) / (w * sin + h * cos));
    }
    draw();
}

function zoom(factor, x = width / 2, y = height / 2) {
    autoFit = false;
    const before = world(x, y);
    scale = Math.min(1100, Math.max(0.2, scale * factor));
    const after = world(x, y);
    center = center.map((v, i) => v + before[i] - after[i]);
    draw();
}

function resize() {
    width = canvas.clientWidth;
    height = canvas.clientHeight;
    const ratio = Math.min(devicePixelRatio, 2);
    canvas.width = width * ratio;
    canvas.height = height * ratio;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    if (autoFit) fit();
    else draw();
}

function stroke(points, color, thickness, fill = '') {
    if (!points.length) return;
    ctx.beginPath();
    for (const point of points) ctx.lineTo(...point);
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.strokeStyle = color;
    ctx.lineWidth = thickness;
    if (fill) {
        ctx.closePath();
        ctx.fillStyle = fill;
        ctx.fill();
    }
    ctx.stroke();
}

function interval(px) {
    const unit = 10 ** Math.floor(Math.log10(px / scale));
    return unit * [1, 2, 5, 10].find((v) => v * unit * scale >= px);
}

function grid() {
    const step = interval(28) * scale,
        [x, y] = screen(0, 0);
    ctx.beginPath();
    for (let i = x % step; i < width; i += step) {
        ctx.moveTo(Math.round(i) + 0.5, 0);
        ctx.lineTo(Math.round(i) + 0.5, height);
    }
    for (let j = y % step; j < height; j += step) {
        ctx.moveTo(0, Math.round(j) + 0.5);
        ctx.lineTo(width, Math.round(j) + 0.5);
    }
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#dae3ed';
    ctx.stroke();
}

function raster(name) {
    const layer = layers.get(name);
    if (!layer || !visible(name === 'preview' ? 'map' : name)) return;
    const { meta: m, data } = layer,
        odom = m.frame === 'odom';
    if (odom && !state.odom) return;
    const origin = transform(m.x, m.y, odom && state.odom);
    ctx.save();
    ctx.translate(...screen(...origin));
    ctx.rotate(-m.yaw - (odom ? state.odom[2] : 0));
    ctx.imageSmoothingEnabled = scale * m.res < 1;
    ctx.drawImage(data, 0, -m.h * m.res * scale, m.w * m.res * scale, m.h * m.res * scale);
    ctx.restore();
}

function arrow(x, y, angle, color, length, size = 5) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-angle);
    stroke(
        [
            [0, 0],
            [length, 0],
        ],
        color,
        2.2
    );
    stroke(
        [
            [length, 0],
            [length - size, -size * 0.55],
            [length - size, size * 0.55],
        ],
        color,
        1.5,
        color
    );
    ctx.restore();
}

function axes(name, [x, y, angle]) {
    const [u, v] = screen(x, y);
    const len = name === 'map' ? 36 : 25;
    arrow(u, v, angle, '#e1464b', len);
    arrow(u, v, angle + Math.PI / 2, '#06986c', len);
    ctx.beginPath();
    ctx.arc(u, v, 3.5, 0, Math.PI * 2);
    ctx.fillStyle = '#264461';
    ctx.fill();
    ctx.font = 'bold 12px monospace';
    const dx = name === 'map' ? (state.odom?.[0] > 0 ? -29 : 6) : x > 0 ? 6 : -36;
    ctx.lineWidth = 4;
    ctx.strokeStyle = 'white';
    ctx.strokeText(name, u + dx, v + 15);
    ctx.fillText(name, u + dx, v + 15);
}

function drawRobot() {
    if (!visible('robot') || !state.robot) return;
    const footprint = state.footprint;
    let points;
    if (footprint && (footprint.frame !== 'odom' || state.odom)) {
        points = footprint.points.map((p) => transform(...p, footprint.frame === 'odom' && state.odom));
    } else {
        points = [
            [-0.15, -0.25],
            [-0.15, 0.25],
            [0.15, 0.25],
            [0.15, -0.25],
        ].map((p) => transform(...p, state.robot));
    }
    const polygon = points.map((p) => screen(...p));
    stroke(polygon, 'white', 4.5, '#00c77a36');
    stroke(polygon, '#00a357', 2.5, '#00c77a22');
    arrow(...screen(...state.robot), state.robot[2], '#008e4c', Math.max(12, scale * 0.25));
}

function draw() {
    if (!width || !height) return;
    if (following && state.robot) center = state.robot.slice(0, 2);
    $('follow').classList.toggle('selected', following);
    ctx.clearRect(0, 0, width, height);
    grid();
    if (navMode === 'localization') raster('preview');
    raster('map');
    if (connected && state.live) {
        raster('global');
        raster('local');
        if (visible('cloud') && layers.has('cloud') && state.odom) {
            const { meta, data } = layers.get('cloud');
            ctx.fillStyle = '#f34224';
            const r = Math.max(1.7, scale * 0.021);
            for (let i = 0; i < data.length; i += 2) {
                const xy = transform(
                    meta.x + data[i] * meta.res,
                    meta.y + data[i + 1] * meta.res,
                    state.odom
                );
                ctx.beginPath();
                ctx.arc(...screen(...xy), r, 0, Math.PI * 2);
                ctx.fill();
            }
        }
        if (visible('path') && layers.has('path')) {
            const line = layers.get('path').data.map((p) => screen(...p));
            stroke(line, '#ffffffc9', 5);
            stroke(line, '#2463f5', 3);
        }
        if (visible('axes') && state.odom) axes('odom', state.odom);
        drawRobot();
    }
    if (visible('axes') && $('empty').hidden) axes('map', [0, 0, 0]);
    const goal = target || (connected && state.owned && state.task?.goal);
    if (goal) {
        const [u, v] = screen(...goal),
            color = mode === 'initial' ? '#009776' : '#1654f1';
        ctx.beginPath();
        ctx.arc(u, v, 7, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = 'white';
        ctx.lineWidth = 2;
        ctx.stroke();
        arrow(u, v, goal[2], color, 38, 10);
    }
    const distance = interval(48);
    $('scale').style.width = distance * scale + 'px';
    $('scale').textContent = Number(distance.toPrecision(3)) + ' m';
    const pos = pointer || center;
    $('coords').textContent = 'X ' + pos[0].toFixed(2) + '　Y ' + pos[1].toFixed(2) + ' m';
}

const touches = new Map();
let drag = null,
    pinch = null;
const span = () => {
    const [a, b] = [...touches.values()];
    return [Math.hypot(a[0] - b[0], a[1] - b[1]), (a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
};
canvas.onpointerdown = (event) => {
    const { offsetX: x, offsetY: y, pointerId } = event;
    canvas.setPointerCapture(pointerId);
    touches.set(pointerId, [x, y]);
    if (touches.size > 1) {
        drag = null;
        pinch = span();
        return;
    }
    const pick = mode && event.button === 0 && !event.shiftKey;
    drag = { x, y, center, pick };
    if (pick) setTarget([...world(x, y), 0]);
};
canvas.onpointermove = (event) => {
    const { offsetX: x, offsetY: y, pointerId } = event;
    if (touches.has(pointerId)) touches.set(pointerId, [x, y]);
    if (touches.size > 1) {
        const next = span();
        if (pinch[0] > 0) zoom(next[0] / pinch[0], next[1], next[2]);
        pinch = next;
        return;
    }
    if (drag) {
        const dx = x - drag.x,
            dy = y - drag.y;
        if (drag.pick && target) {
            setTarget([target[0], target[1], Math.atan2(-dy, dx)]);
        } else {
            following = autoFit = false;
            center = [drag.center[0] - dx / scale, drag.center[1] + dy / scale];
        }
    }
    pointer = world(x, y);
    draw();
};
canvas.onpointercancel = canvas.onpointerup = (event) => {
    touches.delete(event.pointerId);
    drag = null;
};
canvas.onpointerleave = () => {
    pointer = null;
    draw();
};
canvas.oncontextmenu = (event) => event.preventDefault();
canvas.onwheel = (event) => {
    event.preventDefault();
    zoom(Math.exp(-Math.sign(event.deltaY) * 0.22), event.offsetX, event.offsetY);
};
$('fit').onclick = fit;
$('follow').onclick = () => {
    autoFit = false;
    following = !following;
    draw();
};
$('plus').onclick = () => zoom(1.35);
$('minus').onclick = () => zoom(1 / 1.35);
$('panelToggle').onclick = () => main.classList.toggle('compact');
$('layerToggle').onclick = () => $('layers').classList.toggle('collapsed');
for (const input of controls)
    input.onchange = () => {
        draw();
        poll();
    };
$('navigation').onclick = $('mapping').onclick = (event) => {
    main.hidden = event.currentTarget === $('mapping');
    $('navigation').classList.toggle('active', !main.hidden);
    $('mapping').classList.toggle('active', main.hidden);
    if (main.hidden) setMode('');
    else poll();
};
new ResizeObserver(resize).observe(canvas);

function setTarget(pose) {
    target = pose;
    $('x').value = pose[0].toFixed(3);
    $('y').value = pose[1].toFixed(3);
    $('yaw').value = (pose[2] / radians).toFixed(1);
    draw();
}

function setMode(next) {
    mode = next;
    target = null;
    $('edit').reset();
    $('edit').hidden = $('guidance').hidden = !mode;
    $('guidance').textContent = '在地图按下选点，拖动指定朝向';
    canvas.classList.toggle('pick', !!mode);
    $('goal').classList.toggle('selected', mode === 'goal');
    $('initial').classList.toggle('selected', mode === 'initial');
    if (mode) {
        $('editTitle').textContent = mode === 'initial' ? '初始位姿' : '目标位姿';
        $('submit').textContent = mode === 'initial' ? '发送初始位姿' : '确认导航目标';
        following = false;
        $('edit').scrollIntoView({ block: 'nearest' });
    }
    draw();
}

$('edit').oninput = () => {
    const values = ['x', 'y', 'yaw'].map((id) => $(id).valueAsNumber);
    target = values.every(Number.isFinite) ? [values[0], values[1], values[2] * radians] : null;
    draw();
};
$('discard').onclick = () => setMode('');
window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && !dialog.open) setMode('');
});

function status(id, good, label, wait = '未连接') {
    $(id).textContent = good ? label : wait;
    $(id).className = good ? 'good' : '';
}

function idle() {
    return connected && !state.external && !state.busy && ['inactive', 'failed'].includes(state.stack);
}

function hint(s, active, mapping) {
    if (!connected) return '正在重新连接，已暂停控制。';
    if (s.stack === 'failed') return '启动失败，请检查导航日志及传感器。';
    if (s.stack === 'deactivating') return '正在停止导航并写入数据库，请稍候。';
    if (!active) {
        if (mapping) return '启动后创建独立地图，可在已建区域导航，停稳后可随时保存。';
        if (!s.selected) return '请在地图管理中选用已有地图，或切换到边建图边导航。';
        return '启动后将使用 RTAB-Map 自动定位，定位偏差时可手动设置初始位姿。';
    }
    if (s.busy) return '任务执行中，请保持现场安全。';
    if (!s.live) return '等待 RTAB-Map 发布实时栅格地图。';
    if (mapping && !s.tracking) return '等待建图数据与机器人位姿。';
    if (!mapping && !s.matched) return '等待 RTAB-Map 匹配，可手动设置初始位姿。';
    if (!s.allowed) return '等待速度桥在线并允许导航。';
    if (!s.canGoal) return '等待 Nav2、点云和局部代价地图就绪。';
    return mapping
        ? '正在建图，可在已知空闲区域设置目标，停稳后可保存地图。'
        : '定位成功，可在地图中设置导航目标。';
}

function update() {
    const s = state,
        running = s.stack === 'active',
        active = running || s.external || ['activating', 'deactivating'].includes(s.stack);
    if (active) navMode = s.mode || 'localization';
    const mapping = navMode === 'mapping';
    const m = s.layers?.map || (!mapping && s.layers?.preview);
    $('localization').disabled = $('slam').disabled = !idle();
    $('localization').setAttribute('aria-pressed', !mapping);
    $('slam').setAttribute('aria-pressed', mapping);
    const name = mapping ? s.working || '新建地图' : s.selected || '未选择地图';
    $('sessionName').textContent = $('sessionName').title = name;
    $('emptyTitle').textContent = mapping && !active ? '新建地图' : '等待栅格地图';
    $('emptyHint').textContent = mapping
        ? '启动后将在这里显示实时建图结果'
        : '暂无预览，请检查地图或启动导航服务';
    $('connection').className = connected ? 'good' : 'bad';
    $('connection').textContent = connected ? '服务在线' : '连接中断';
    $('badge').textContent = !connected
        ? '已断开'
        : s.busy
          ? '导航中'
          : s.canGoal
            ? '已就绪'
            : s.stack === 'failed'
              ? '启动失败'
              : active
                ? '运行中'
                : '待启动';
    $('badge').className = 'pill ' + (!connected || s.stack === 'failed' ? 'bad' : active ? 'good' : '');
    $('mapName').textContent = s.live && !running && !mapping ? '/map' : name;
    $('mapInfo').textContent = m ? m.w + ' × ' + m.h + ' · ' + +m.res.toFixed(4) + ' m/格' : '无栅格数据';
    $('source').textContent =
        connected && s.live ? '实时地图' : !connected ? '缓存' : m ? '离线预览' : '离线';
    $('source').className = 'pill' + (connected && s.live ? ' good' : '');
    $('empty').hidden = !!m;
    const external = s.external && !running;
    $('start').className = 'full ' + (running ? 'danger' : 'primary');
    const button = running
        ? '停止导航服务'
        : s.stack === 'activating'
          ? '正在启动…'
          : s.stack === 'deactivating'
            ? '正在停止…'
            : external
              ? '外部导航已接入'
              : '启动导航服务';
    if ($('start').textContent !== button) $('start').innerHTML = icon(running ? 'stop' : 'play') + button;
    $('start').disabled = running ? !connected || s.busy : !idle() || (!mapping && !s.selected);
    $('initial').hidden = mapping;
    $('initial').disabled = mapping || !connected || !s.canInit;
    $('save').hidden = !mapping;
    $('save').disabled = !connected || !running || !mapping || !s.tracking || s.busy;
    $('goal').disabled = !connected || !s.canGoal || ['activating', 'deactivating'].includes(s.stack);
    $('follow').disabled = !connected || !s.robot;
    if (mode && (!connected || $(mode).disabled)) setMode('');
    $('hint').textContent = hint(s, active, mapping);
    const pose = connected && s.live && s.robot;
    $('px').textContent = pose ? pose[0].toFixed(2) : '—';
    $('py').textContent = pose ? pose[1].toFixed(2) : '—';
    $('pa').textContent = pose ? (pose[2] / radians).toFixed(1) : '—';
    $('locLabel').textContent = mapping ? 'RTAB-Map 建图' : 'RTAB-Map 定位';
    if (mapping)
        status('loc', connected && s.tracking, '建图中', connected && s.info ? '初始化中' : '未连接');
    else status('loc', connected && s.matched, '已匹配', connected && s.info ? '匹配中' : '未连接');
    status('tf', connected && s.odom && s.robot, '正常');
    status('cloud', connected && s.cloud, (s.layers?.cloud?.count || 0) + ' 点');
    status('nav2', connected && s.nav, '已连接');
    status(
        'bridge',
        connected && s.allowed,
        '就绪',
        connected && s.bridge ? '受限 · ' + s.bridge.slice(6) : '未连接'
    );
    const t = s.task || {};
    $('task').hidden = !s.busy && (!t.state || t.state === 'idle');
    $('taskState').textContent =
        s.busy && !s.owned
            ? '外部任务'
            : {
                  pending: '等待响应',
                  running: '执行中',
                  canceling: '正在取消',
                  rejected: '已拒绝',
                  succeeded: '已到达',
                  canceled: '已取消',
                  failed: '导航失败',
                  lost: '状态未知',
              }[t.state] || '';
    $('feedback').textContent =
        !connected || t.state === 'lost'
            ? '请现场确认机器人状态'
            : s.busy && !s.owned
              ? '请使用目标的发起端控制'
              : t.remaining == null
                ? ''
                : '剩余 ' +
                  t.remaining.toFixed(2) +
                  ' m · 已用 ' +
                  t.duration +
                  ' s · 恢复 ' +
                  t.recoveries +
                  ' 次';
    const newTask = $('cancel').hidden && s.owned;
    $('cancel').hidden = !s.owned;
    if (newTask) {
        main.classList.remove('compact');
        $('task').scrollIntoView({ block: 'nearest' });
    }
    $('cancel').disabled = !connected || (t.state === 'canceling' && !s.retryCancel);
}

async function request(path, options) {
    const response = await fetch('/api/' + path, {
        signal: AbortSignal.timeout(path === 'save' ? 150000 : options ? 60000 : 3000),
        ...options,
    });
    bytes += Number(response.headers.get('content-length')) || 0;
    return response;
}

async function fetchLayer(name, meta) {
    const existing = layers.get(name);
    if (existing?.meta.rev === meta.rev) {
        existing.meta = meta;
        return;
    }
    const response = await request('layer/' + name + '?v=' + meta.rev);
    if (!response.ok) {
        if (response.status === 409 || response.status === 404) {
            existing?.data.close?.();
            layers.delete(name);
            return;
        }
        throw Error('图层请求失败');
    }
    const data =
        name === 'cloud'
            ? new Int16Array(await response.arrayBuffer())
            : name === 'path'
              ? await response.json()
              : await createImageBitmap(await response.blob());
    existing?.data.close?.();
    layers.set(name, { meta, data });
}

let nextPoll;
async function poll() {
    if (loading) return;
    clearTimeout(nextPoll);
    loading = true;
    try {
        if (document.hidden || main.hidden) {
            delay = 2000;
            return;
        }
        const response = await request('state');
        if (!response.ok) throw Error();
        const previous = state.layers?.map;
        state = await response.json();
        connected = true;
        update();
        const meta = state.layers;
        for (const [name, layer] of layers) {
            if (!meta[name]) {
                layer.data.close?.();
                layers.delete(name);
            }
        }
        await Promise.all(
            Object.entries(meta)
                .filter(([name]) => visible(name === 'preview' ? 'map' : name))
                .map(([name, item]) => fetchLayer(name, item))
        );
        const id = (state.live ? 'live' : 'preview') + (state.working || state.selected);
        const resized = meta.map && ['w', 'h', 'x', 'y', 'res'].some((k) => meta.map[k] !== previous?.[k]);
        if (mapId !== id) {
            setMode('');
            mapId = id;
            fit();
        } else if (resized && autoFit && !pointer && !mode) fit();
        else draw();
        delay = state.live || state.busy ? 245 : 1100;
    } catch {
        connected = false;
        update();
        draw();
        delay = 1500;
    } finally {
        const now = performance.now();
        if (now - lastRate > 2000) {
            $('rate').textContent = (bytes / (now - lastRate)).toFixed(1) + ' kB/s';
            bytes = 0;
            lastRate = now;
        }
        loading = false;
        nextPoll = setTimeout(poll, delay);
    }
}
document.addEventListener('visibilitychange', poll);

function element(tag, text, cls) {
    const el = document.createElement(tag);
    if (text != null) el.textContent = text;
    if (cls) el.className = cls;
    return el;
}

function button(text, action, cls = '') {
    const el = element('button', text, cls);
    el.onclick = action;
    return el;
}

let cleanup;
function popup(title, wide = false) {
    cleanup?.();
    cleanup = null;
    $('title').textContent = title;
    dialog.classList.toggle('wide', wide);
    content.replaceChildren();
    if (!dialog.open) dialog.showModal();
}
dialog.onclose = () => {
    cleanup?.();
    cleanup = null;
};
$('close').onclick = () => dialog.close();

async function api(op, data = {}, type = 'json') {
    const response = await request(op, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(data),
    });
    if (!response.ok) {
        throw Error((await response.json()).error || '请求失败');
    }
    return response[type]();
}

function failure(error) {
    const message = error.name === 'TimeoutError' ? '请求超时，请先确认当前状态' : error.message;
    if (!dialog.open) return toast(message);
    content.querySelector('.error')?.remove();
    content.append(element('div', message, 'error'));
}

function promptAction(title, detail, label, action, field = null, danger = false) {
    popup(title);
    const form = element('form');
    form.append(element('p', detail));
    let input;
    if (field) {
        input = element('input');
        input.type = 'text';
        input.placeholder = field.placeholder;
        input.value = field.value || '';
        input.autocomplete = 'off';
        input.required = true;
        form.append(input);
    }
    const submit = element('button', label, danger ? 'danger full' : 'primary full');
    form.append(submit);
    content.append(form);
    input?.focus();
    form.onsubmit = async (event) => {
        event.preventDefault();
        if (submit.disabled) return;
        submit.disabled = true;
        submit.textContent = '处理中…';
        try {
            await action(input?.value.trim());
            if (content.contains(form)) dialog.close();
            poll();
        } catch (error) {
            failure(error);
        } finally {
            submit.disabled = false;
            submit.textContent = label;
        }
    };
}

for (const [id, choice] of [
    ['localization', 'localization'],
    ['slam', 'mapping'],
]) {
    $(id).onclick = () => {
        navMode = choice;
        update();
        draw();
    };
}

$('start').onclick = () => {
    const stop = state.stack === 'active';
    const params = { mode: navMode, selected: state.selected };
    const mapping = navMode === 'mapping';
    const detail = stop
        ? '请确认机器人已停稳。将停止速度桥、TF、里程计、RTAB-Map 和 Nav2。' +
          (mapping ? '本次工作地图将保留在地图列表中。' : '')
        : (mapping
              ? '将创建独立地图并启动 RTAB-Map 建图'
              : '将加载 ' + state.selected + '.db 并启动 RTAB-Map 自动定位') +
          '，同时启动速度桥、TF、里程计和 Nav2。请确认机器人静止，传感器已连接，现场安全。';
    promptAction(
        stop ? '停止导航服务' : '启动导航服务',
        detail,
        stop ? '确认停止' : '确认启动',
        async () => {
            await api(stop ? 'stop' : 'start', stop ? {} : params);
            toast(stop ? '已请求停止导航服务' : '已请求启动，请等待节点就绪');
        },
        null,
        stop
    );
};

$('save').onclick = () => {
    const working = state.working;
    const stamp = new Date()
        .toLocaleString('sv-SE')
        .replaceAll('-', '')
        .replaceAll(':', '')
        .replace(' ', '_');
    promptAction(
        '保存地图',
        '保存当前 RTAB-Map 数据库和栅格。建图会短暂停顿，保存后自动继续。请保持机器人静止。',
        '确认保存',
        async (name) => {
            await api('save', { name, working });
            toast('地图已保存，可在地图管理中查看 ' + name);
        },
        { placeholder: '地图名称，不含 .db 后缀', value: '地图_' + stamp }
    );
};
for (const name of ['goal', 'initial']) {
    $(name).onclick = () => setMode(mode === name ? '' : name);
}
$('edit').onsubmit = (event) => {
    event.preventDefault();
    if (!target || !mode) return;
    const [x, y, yaw] = target,
        op = mode;
    promptAction(
        op === 'goal' ? '开始导航' : '手动初始化定位',
        'map 坐标 (' +
            x.toFixed(2) +
            ', ' +
            y.toFixed(2) +
            ') m，朝向 ' +
            (yaw / radians).toFixed(1) +
            '°。' +
            (op === 'goal'
                ? '机器人将开始移动，请确认现场安全并保持急停可用。'
                : '请确认与机器人当前位置一致。'),
        op === 'goal' ? '确认开始导航' : '发送初始位姿',
        async () => {
            if (op !== mode) throw Error('状态已变化，请重新选择');
            await api(op, { x, y, yaw });
            setMode('');
            toast(op === 'goal' ? '目标已提交，等待 Nav2 响应' : '初始位姿已发送，等待 RTAB-Map 匹配');
        }
    );
};
$('cancel').onclick = async () => {
    try {
        await api('cancel');
        toast('已请求取消，请确认机器人停稳');
        poll();
    } catch (error) {
        failure(error);
    }
};

function size(bytes) {
    return bytes < 1048576 ? (bytes / 1024).toFixed(1) + ' KB' : (bytes / 1048576).toFixed(1) + ' MB';
}
function time(seconds) {
    return new Date(seconds * 1000).toLocaleString('zh-CN', { hour12: false });
}
function save(blob, filename) {
    const link = element('a');
    link.href = URL.createObjectURL(blob);
    link.download = filename;
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 5000);
}

async function preview(name) {
    try {
        const blob = await api('preview', { name }, 'blob');
        popup(name + ' · 栅格预览', true);
        const img = element('img');
        img.src = URL.createObjectURL(blob);
        cleanup = () => URL.revokeObjectURL(img.src);
        const row = element('div', null, 'row');
        row.append(
            button('返回地图管理', () => maps(), 'outline'),
            button('导出 PNG', () => save(blob, name + '.png'), 'primary')
        );
        content.append(img, row);
    } catch (error) {
        failure(error);
    }
}

function changeMap(action, file, title) {
    const { name, revision, trash } = file;
    const desc = {
        select: '将用于下次启动导航。当前不会启动导航服务。',
        backup: '将创建一致的完整数据库副本。请输入新名称，可使用中文、字母、数字、短横线或下划线。',
        rename: '请输入新的地图名称。',
        archive: '移入回收站后仍可恢复，文件将继续占用磁盘。',
        restore: '将从回收站恢复此地图。',
        purge: '将从回收站永久删除此数据库，无法恢复。',
    };
    promptAction(
        title,
        name + '.db · ' + desc[action],
        action === 'archive' ? '移入回收站' : action === 'purge' ? '确认永久删除' : title,
        async (dest) => {
            await api('map', { action, name, dest, revision });
            if (action === 'select') {
                navMode = 'localization';
                return;
            }
            await maps(trash);
        },
        ['backup', 'rename'].includes(action)
            ? { placeholder: '地图名称，不含 .db 后缀', value: action === 'backup' ? name + '_copy' : name }
            : null,
        action === 'archive' || action === 'purge'
    );
}

async function maps(trash = false) {
    try {
        const { files, selected, available } = await api('maps');
        popup('地图管理', true);
        const tabs = element('div', null, 'toolbar mapTabs');
        for (const [isTrash, label] of [
            [false, '地图列表'],
            [true, '回收站'],
        ]) {
            const count = files.filter((f) => f.trash === isTrash).length;
            const tab = button(
                label + ' (' + count + ')',
                () => maps(isTrash),
                isTrash === trash ? 'selected' : ''
            );
            tab.setAttribute('aria-pressed', isTrash === trash);
            tabs.append(tab);
        }
        content.append(
            tabs,
            element(
                'p',
                '可用空间 ' +
                    (available / 1073741824).toFixed(1) +
                    ' GB · ' +
                    (trash
                        ? '回收站不会自动清空。永久删除后无法恢复。'
                        : '停止导航后可选用、重命名或删除地图。删除的地图可在回收站恢复。')
            )
        );
        const entries = files.filter((f) => f.trash === trash).sort((a, b) => b.time - a.time);
        if (!entries.length)
            content.append(element('p', trash ? '回收站为空' : '暂无地图，可选择边建图边导航创建地图。'));
        for (const file of entries) {
            const row = element('div', null, 'row entry'),
                info = element('div'),
                actions = element('div', null, 'toolbar');
            const name = file.name,
                current = name === selected && !trash,
                working = name === state.working && !trash;
            info.append(element('b', name));
            if (current || working) info.append(element('span', current ? '已选' : '建图中', 'pill good'));
            info.append(
                element(
                    'small',
                    [
                        working ? '实时写入' : file.nodes ? file.nodes + ' 节点' : '无效数据库',
                        size(file.bytes),
                        time(file.time),
                    ].join(' · ')
                )
            );
            if (!working && file.dictionary === false)
                info.append(element('small', '缺少视觉词，自动定位可能失败', 'bad'));
            const add = (action, label) => {
                const item = button(
                    label,
                    () => changeMap(action, file, label),
                    ['archive', 'purge'].includes(action) ? 'warn' : ''
                );
                item.disabled =
                    (action !== 'backup' && !idle()) ||
                    (!file.nodes && ['select', 'backup'].includes(action));
                actions.append(item);
            };
            if (trash) {
                add('restore', '恢复');
                add('purge', '永久删除');
            } else if (!working) {
                actions.append(button('预览', () => preview(name)));
                if (!current) add('select', '选用');
                add('backup', '备份');
                if (!file.builtin && !current) add('rename', '重命名');
                add('archive', '删除');
            }
            row.append(info, actions);
            content.append(row);
        }
    } catch (error) {
        failure(error);
    }
}

async function logs() {
    try {
        const files = await api('logs');
        popup('运行日志', true);
        const toolbar = element('div', null, 'toolbar'),
            records = element('div', null, 'records');
        const file = element('select'),
            level = element('select'),
            query = element('input');
        query.placeholder = '搜索事件';
        for (const f of files)
            file.add(new Option((f.id ? '历史 ' + f.id : '当前') + ' · ' + size(f.bytes), f.id));
        for (const name of ['全部级别', 'INFO', 'WARN', 'ERROR']) level.add(new Option(name));
        let lines = [],
            text = '';
        function render() {
            records.replaceChildren();
            const matches = lines.filter(
                (row) =>
                    (!level.selectedIndex || row.level === level.value) &&
                    row.message.toLowerCase().includes(query.value.toLowerCase())
            );
            for (const line of matches.slice(0, 300)) {
                const record = element('div', null, 'record');
                record.append(
                    element('time', time(line.time).replace(/^\d+\//, '')),
                    element('b', line.level, line.level === 'INFO' ? 'good' : 'bad'),
                    element('span', line.message)
                );
                records.append(record);
            }
            if (!records.childElementCount) records.append(element('p', '没有匹配记录'));
            if (matches.length > 300) records.append(element('p', '显示最近 300 条，请下载查看全部记录。'));
        }
        async function read() {
            try {
                const id = file.value;
                const result = await api('log', { id: Number(id) }, 'text');
                if (file.value !== id) return;
                text = result;
                lines = text
                    .trim()
                    .split('\n')
                    .filter(Boolean)
                    .flatMap((line) => {
                        try {
                            return [JSON.parse(line)];
                        } catch {
                            return [];
                        }
                    })
                    .reverse();
                render();
            } catch (error) {
                failure(error);
            }
        }
        file.onchange = read;
        level.onchange = query.oninput = render;
        toolbar.append(file, level, query, button('刷新', read, 'outline'));
        const foot = element('div', null, 'row foot');
        const clear = button(
            '清理历史日志',
            () =>
                promptAction(
                    '清理历史日志',
                    '将删除已轮转的 Web 事件日志，保留当前日志。此操作不可撤销。',
                    '确认清理',
                    async () => {
                        await api('clear');
                        await logs();
                    },
                    null,
                    true
                ),
            'danger'
        );
        clear.disabled = files.length <= 1;
        foot.append(
            clear,
            button(
                '下载 JSONL',
                () => save(new Blob([text]), 'navigation-' + file.value + '.jsonl'),
                'primary'
            )
        );
        content.append(toolbar, records, foot);
        await read();
    } catch (error) {
        failure(error);
    }
}
$('maps').onclick = () => maps();
$('logs').onclick = logs;
poll();
