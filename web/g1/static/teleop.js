// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
'use strict';

function createTeleop(api, toast) {
    const panel = document.getElementById('remote');
    const enable = document.getElementById('enableDrive');
    const halt = document.getElementById('halt');
    const hint = document.getElementById('driveHint');
    const pad = [...panel.querySelectorAll('[data-dir]')];
    function speedSlider(name, unit) {
        const input = document.getElementById(name + 'Speed');
        const output = document.getElementById(name + 'Value');
        input.oninput = () => {
            output.value = input.valueAsNumber.toFixed(2) + ' ' + unit;
            input.setAttribute('aria-valuetext', output.value);
        };
        input.oninput();
        return input;
    }
    const linear = speedSlider('linear', 'm/s');
    const angular = speedSlider('angular', 'rad/s');
    let press = null,
        active = false,
        ready = false,
        working = '',
        releasedAt = -Infinity,
        lastState = 0;

    function render() {
        for (const button of pad) {
            button.disabled = !ready || !enable.checked;
            button.classList.toggle('pressed', button === press?.button);
        }
        linear.disabled = angular.disabled = !!press;
        enable.disabled = !active || (!enable.checked && !ready);
        halt.disabled = !active;
        hint.textContent =
            enable.checked && !ready
                ? '等待速度桥就绪，请松开方向键。'
                : '按住移动，松开停止。遥控无自动避障。';
    }

    function sendStop(lease) {
        // A release belongs to one press. An explicit "stop" may also stop a different browser.
        api('halt', lease ? { lease } : {}, 'json', {
            keepalive: true,
            signal: AbortSignal.timeout(900),
        }).catch(() => toast('停止请求未确认，请立即核对机器人状态'));
    }

    function release(all = false) {
        const old = press;
        press = null;
        clearTimeout(old?.timer);
        // An explicit zero makes the bridge release control. Ignore readiness from the prior press.
        if (old || all) {
            releasedAt = performance.now();
            ready = false;
        }
        if (all || old?.lease) sendStop(all ? null : old.lease);
        render();
    }

    function disarm() {
        enable.checked = false;
        release();
    }

    function stopAll() {
        if (!active) return;
        enable.checked = false;
        release(true);
    }

    function permitted() {
        return (
            ready &&
            enable.checked &&
            !document.hidden &&
            !document.querySelector('dialog[open]') &&
            !panel.closest('.compact') &&
            performance.now() - lastState < 1300
        );
    }

    function failed(gesture, error) {
        if (press !== gesture) return;
        disarm();
        toast(error.name === 'TimeoutError' ? '遥控通信超时，请确认机器人停稳' : error.message);
    }

    // Never queue heartbeats. A stalled connection expires at the server and requires a new press.
    async function beat(gesture) {
        if (press !== gesture) return;
        if (!permitted()) return disarm();
        const start = performance.now();
        try {
            await api('drive', { working, lease: gesture.lease }, 'json', {
                signal: AbortSignal.timeout(210),
            });
            if (press === gesture)
                gesture.timer = setTimeout(
                    () => beat(gesture),
                    Math.max(0, 85 - (performance.now() - start))
                );
        } catch (error) {
            failed(gesture, error);
        }
    }

    async function begin(button, input) {
        if (press) return release();
        if (!permitted() || button.disabled) return;
        const gesture = { button, input };
        press = gesture;
        render();
        try {
            const speed = { linear: linear.valueAsNumber, angular: angular.valueAsNumber };
            const result = await api('arm', { working, direction: button.dataset.dir, speed }, 'json', {
                signal: AbortSignal.timeout(220),
            });
            if (press !== gesture) return sendStop(result.lease);
            gesture.lease = result.lease;
            beat(gesture);
        } catch (error) {
            failed(gesture, error);
        }
    }

    for (const button of pad) {
        button.oncontextmenu = (event) => event.preventDefault();
        button.onpointerdown = (event) => {
            if (!event.isPrimary || event.button !== 0) return;
            event.preventDefault();
            button.setPointerCapture(event.pointerId);
            begin(button, event.pointerId);
        };
        button.onpointerup =
            button.onpointercancel =
            button.onlostpointercapture =
                (event) => {
                    if (press?.input === event.pointerId) release();
                };
        button.onpointermove = (event) => {
            if (press?.input !== event.pointerId) return;
            const r = button.getBoundingClientRect();
            if (
                !event.buttons ||
                event.clientX < r.left ||
                event.clientX > r.right ||
                event.clientY < r.top ||
                event.clientY > r.bottom
            )
                release();
        };
    }
    enable.onchange = () => {
        if (!enable.checked) return release();
        panel.scrollIntoView({ block: 'nearest' });
        render();
    };
    halt.onclick = stopAll;
    window.addEventListener('keydown', (event) => {
        if (!active || document.querySelector('dialog[open]')) return;
        if (event.code === 'Space' || event.code === 'Escape') {
            event.preventDefault();
            if (!event.repeat) stopAll();
            return;
        }
        if (!enable.checked || event.ctrlKey || event.metaKey || event.altKey || event.isComposing) return;
        const button = pad.find((item) => item.dataset.key === event.code);
        if (button) {
            event.preventDefault();
            if (!event.repeat) begin(button, event.code);
        }
    });
    window.addEventListener('keyup', (event) => {
        if (press?.input === event.code) release();
    });
    window.addEventListener('blur', disarm);
    window.addEventListener('pagehide', disarm);
    document.addEventListener('visibilitychange', () => {
        if (document.hidden) disarm();
    });

    return {
        disarm,
        update(state, manualPage, connected, received) {
            panel.hidden = !manualPage;
            active = manualPage && connected && state.mode === 'manual' && state.stack === 'active';
            ready = active && state.canDrive && received - releasedAt >= 300;
            lastState = received;
            if (!active || working !== state.working || (press && !ready)) disarm();
            working = state.working;
            render();
        },
    };
}
