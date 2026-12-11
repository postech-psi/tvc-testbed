/* Experiment-video library. Selection never changes reviewed clock mappings. */
const root = document.querySelector('#all-videos');
const $ = id => root.querySelector('#' + id);
const node = (tag, text, className) => {
    const element = document.createElement(tag);
    if (text !== undefined) element.textContent = text;
    if (className) element.className = className;
    return element;
};
const mediaURL = path => {
    if (!path || !/^\/?(?:out|logs|docs|tools)\//.test(path)) return null;
    return '/' + path.replace(/^\//, '').split('/').map(encodeURIComponent).join('/');
};
const duration = seconds => {
    if (!Number.isFinite(seconds)) return '길이 미확인';
    if (seconds < 1) return seconds.toFixed(2) + '초';
    return Math.floor(seconds / 60) + ':' + String(Math.floor(seconds % 60)).padStart(2, '0');
};
const groupKey = record => record.date || 'unknown';
const dateLabel = record => record.date || record.date_label || '날짜 미확정';
let records = [], visible = [], active = null, selectedDate = 'all', request = null;
const video = $('library-player');
const finite = value => typeof value === 'number' && Number.isFinite(value);
const traceCache = new Map();
const plotColors = ['#087f79', '#d27028', '#2f67b5', '#a54270', '#7355a2', '#697e2c'];
const groupLabels = {
    attitude: '자세 · 기울기', rates: '각속도', error: '자세 추종 오차',
    gimbal: '짐벌 명령', motor: '모터 명령', thrust: '추력 명령', height: '상대 높이와 목표',
    gps_height: 'GPS 고도 변화·상승 속도', position: '수평 위치 오차·속도', rc: '조종기 입력',
    battery: '배터리', modes: 'HOLD·시험 상태', gps_quality: '항법 품질',
    saturation: '출력 한계', heading: '축 방향 회전', timing: '제어 시각',
};
const signalLabels = {
    pitch_deg: '피치 추정', pitch_target_deg: '피치 목표', yaw_deg: '요 추정', yaw_target_deg: '요 목표',
    roll_deg: '축 방향 회전각', tilt_deg: '몸체 기울기', err_x_deg: 'X축 자세 오차', err_y_deg: 'Y축 자세 오차',
    rate_x_dps: 'X축 각속도', rate_y_dps: 'Y축 각속도', rate_z_dps: '축 방향 각속도',
    rate_target_x_dps: 'X축 목표 각속도', rate_target_y_dps: 'Y축 목표 각속도',
    gimbal_inner_deg: '안쪽 짐벌 명령', gimbal_outer_deg: '바깥 짐벌 명령',
    motor_a: '위 모터 A 명령', motor_b: '아래 모터 B 명령', thrust_N: '추력 명령',
    height_m: '상대 HEIGHT', height_target_m: '적용 높이 목표', altitude_hold_target_m: '선택 높이 목표',
    throttle: '스로틀', stick_right: '오른쪽 스틱', stick_forward: '앞쪽 스틱',
    battery_V: '배터리 전압', battery_A: '배터리 전류',
    position_error_x_m: 'X 위치 오차', position_error_y_m: 'Y 위치 오차', position_error_norm_m: '수평 위치 오차',
    horizontal_speed_mps: '수평 속도', climb_mps: '상승 속도', gps_alt_change_m: 'GPS 고도 변화',
};
const groupTitle = group => group && /[가-힣]/.test(group.title || '') ? group.title : groupLabels[group?.id] || group?.title || group?.id || '미선택';
let trace = null, traceRequest = null, traceToken = 0, panels = [], frameHandle = null, queuedDraw = null, pendingSeek = null;

function videoEnd() {
    return Math.max(.01, finite(video.duration) ? video.duration : active?.duration_s || 1);
}

function lowerBound(times, target) {
    let low = 0, high = times.length;
    while (low < high) {
        const middle = (low + high) >> 1;
        if (times[middle] < target) low = middle + 1;
        else high = middle;
    }
    return low;
}

function sampleIndex(time) {
    if (!trace || time < trace.time_s[0] || time > trace.time_s.at(-1)) return -1;
    const after = lowerBound(trace.time_s, time);
    if (trace.time_s[after] === time) return after;
    const before = after - 1;
    // Do not carry an endpoint through a source-data gap or past the log end.
    if (before < 0 || after >= trace.time_s.length || trace.time_s[after] - trace.time_s[before] > .5) return -1;
    return before;
}

function stopFrames() {
    if (frameHandle === null) return;
    if (video.cancelVideoFrameCallback) video.cancelVideoFrameCallback(frameHandle);
    else cancelAnimationFrame(frameHandle);
    frameHandle = null;
}

function queuePlots() {
    if (queuedDraw !== null) return;
    queuedDraw = requestAnimationFrame(() => {queuedDraw = null; drawPlots();});
}

function runFrames() {
    stopFrames();
    const frame = () => {
        frameHandle = null;
        drawPlots();
        if (!video.paused && !video.ended) frameHandle = video.requestVideoFrameCallback ? video.requestVideoFrameCallback(frame) : requestAnimationFrame(frame);
    };
    frame();
}

function seekVideo(time) {
    const target = Math.max(0, Math.min(videoEnd(), time));
    if (!finite(target)) return;
    if (video.readyState < 1) pendingSeek = target;
    else video.currentTime = target;
    queuePlots();
}

function invalidatePlots() {
    panels.forEach(panel => {panel.dirty = true;});
    queuePlots();
}

function drawBackground(panel, width, height, scale) {
    const canvas = panel.background;
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    const context = canvas.getContext('2d');
    context.scale(scale, scale);
    context.fillStyle = '#fff';
    context.fillRect(0, 0, width, height);
    const left = 48, right = width - 12, top = 12, bottom = height - 27, end = videoEnd();
    panel.bounds = {left, right, top, bottom, end};
    const x = value => left + (right - left) * value / end;
    const offset = active.sync.offset_s;
    const times = trace.time_s;
    const first = lowerBound(times, offset), last = Math.min(times.length, lowerBound(times, offset + end) + 1);
    let minimum = Infinity, maximum = -Infinity;
    for (const key of panel.keys) for (let i = first; i < last; i++) {
        const value = trace.signals[key].values[i];
        if (finite(value)) {minimum = Math.min(minimum, value); maximum = Math.max(maximum, value);}
    }
    const available = finite(minimum);
    if (!available) {minimum = -1; maximum = 1;}
    const padding = Math.max((maximum - minimum) * .08, Math.abs(maximum) * .02, .05);
    minimum -= padding;
    maximum += padding;
    const y = value => bottom - (bottom - top) * (value - minimum) / (maximum - minimum);
    context.font = '10px "Segoe UI", "Malgun Gothic", sans-serif';
    context.fillStyle = '#edf1f4';
    const sourceStart = Math.max(0, Math.min(end, times[0] - offset));
    const sourceEnd = Math.max(0, Math.min(end, times.at(-1) - offset));
    context.fillRect(left, top, x(sourceStart) - left, bottom - top);
    context.fillRect(x(sourceEnd), top, right - x(sourceEnd), bottom - top);
    for (let tick = 0; tick <= 4; tick++) {
        const value = minimum + (maximum - minimum) * tick / 4;
        context.strokeStyle = '#e1e8ee';
        context.lineWidth = 1;
        context.beginPath();context.moveTo(left, y(value));context.lineTo(right, y(value));context.stroke();
        context.fillStyle = '#52677b';
        context.textAlign = 'right';
        context.fillText(Math.abs(value) >= 1000 ? value.toFixed(0) : value.toFixed(maximum - minimum < 3 ? 2 : 1), left - 5, y(value) + 3);
        context.textAlign = tick === 0 ? 'left' : tick === 4 ? 'right' : 'center';
        context.fillText((end * tick / 4).toFixed(end < 2 ? 2 : 1) + 's', x(end * tick / 4), height - 8);
    }
    context.save();
    context.beginPath();context.rect(left, top, right - left, bottom - top);context.clip();
    for (const [index, key] of panel.keys.entries()) {
        const values = trace.signals[key].values;
        context.strokeStyle = plotColors[index % plotColors.length];
        context.lineWidth = 1.35;
        context.setLineDash(/target|desired|reference/.test(key) ? [5, 3] : []);
        context.beginPath();
        let open = false, previousTime = null;
        for (let i = Math.max(0, first - 1); i < last; i++) {
            if (!finite(values[i]) || !finite(times[i])) {open = false; previousTime = null; continue;}
            if (previousTime !== null && (times[i] - previousTime > .5 || times[i] <= previousTime)) open = false;
            const px = x(times[i] - offset), py = y(values[i]);
            if (open) context.lineTo(px, py);
            else context.moveTo(px, py);
            open = true;previousTime = times[i];
        }
        context.stroke();
    }
    context.restore();
    context.setLineDash([]);
    if (!available) {
        context.fillStyle = '#52677b';context.textAlign = 'center';
        context.fillText('이 영상 구간에 기록된 신호가 없습니다.', (left + right) / 2, (top + bottom) / 2);
    }
    panel.dirty = false;
}

function drawPlots() {
    if (!active) return;
    const cameraTime = finite(video.currentTime) ? video.currentTime : 0;
    const offset = active.sync?.offset_s;
    $('library-time').max = String(videoEnd());
    $('library-time').value = String(cameraTime);
    $('library-sync-clock').textContent = `영상 ${cameraTime.toFixed(2)} s` + (finite(offset) ? ` / ARM ${(cameraTime + offset).toFixed(2)} s` : '');
    $('library-sync-clock').dataset.videoS = String(cameraTime);
    $('library-sync-clock').dataset.logS = finite(offset) ? String(cameraTime + offset) : '';
    if (!trace || !finite(offset)) return;
    const sample = sampleIndex(cameraTime + offset);
    for (const panel of panels) {
        if (!panel.keys.length) continue;
        const bounds = panel.canvas.getBoundingClientRect();
        const width = Math.max(200, bounds.width), height = Math.max(100, bounds.height), scale = Math.min(window.devicePixelRatio || 1, 2);
        if (panel.canvas.width !== Math.round(width * scale) || panel.canvas.height !== Math.round(height * scale)) {
            panel.canvas.width = Math.round(width * scale);panel.canvas.height = Math.round(height * scale);panel.dirty = true;
        }
        if (panel.dirty) drawBackground(panel, width, height, scale);
        const context = panel.canvas.getContext('2d');
        context.setTransform(1, 0, 0, 1, 0, 0);
        context.clearRect(0, 0, panel.canvas.width, panel.canvas.height);
        context.drawImage(panel.background, 0, 0);
        context.setTransform(scale, 0, 0, scale, 0, 0);
        const {left, right, top, bottom, end} = panel.bounds;
        const cursor = left + (right - left) * cameraTime / end;
        context.strokeStyle = '#1a2c3d';context.lineWidth = 1.5;
        context.beginPath();context.moveTo(cursor, top);context.lineTo(cursor, bottom);context.stroke();
        context.fillStyle = '#1a2c3d';
        context.beginPath();context.moveTo(cursor - 4, top);context.lineTo(cursor + 4, top);context.lineTo(cursor, top + 6);context.fill();
        for (const [key, output] of panel.readouts) {
            const value = sample >= 0 ? trace.signals[key].values[sample] : null;
            output.textContent = finite(value) ? value.toFixed(Math.abs(value) >= 100 ? 1 : 2) : '—';
        }
    }
}

function buildPanels() {
    panels = [];
    $('library-plots').replaceChildren();
    const groups = (trace.groups || []).map(group => ({...group, signals: (group.signals || []).filter(key => Array.isArray(trace.signals[key]?.values))})).filter(group => group.signals.length);
    const defaults = ['attitude', 'rates', 'gimbal'].map(id => groups.find(group => group.id === id)).filter(Boolean);
    for (const group of groups) if (defaults.length < 3 && !defaults.includes(group)) defaults.push(group);
    for (let slot = 0; slot < 3; slot++) {
        const box = node('div', undefined, 'vl-plot-panel'), label = node('label', `그래프 ${slot + 1}`, 'vl-plot-choice');
        const choose = node('select', undefined, 'vl-plot-select');
        choose.setAttribute('aria-label', `그래프 ${slot + 1} 신호 선택`);
        choose.append(new Option('표시 안 함', ''));
        for (const group of groups) choose.append(new Option(groupTitle(group), group.id));
        label.append(choose);
        const canvas = node('canvas', undefined, 'vl-log-canvas');
        canvas.setAttribute('role', 'img');
        const legend = node('div', undefined, 'vl-plot-legend');
        box.append(label, canvas, legend);
        $('library-plots').append(box);
        const panel = {canvas, background: document.createElement('canvas'), keys: [], readouts: [], dirty: true};
        const setGroup = id => {
            const group = groups.find(item => item.id === id);
            panel.keys = group?.signals || [];
            panel.readouts = [];
            panel.dirty = true;
            canvas.hidden = !group;
            legend.hidden = !group;
            canvas.setAttribute('aria-label', groupTitle(group) + ' · 영상 시각 기준 실제 기록 그래프');
            legend.replaceChildren();
            panel.keys.forEach((key, index) => {
                const item = node('span', undefined, 'vl-series');
                item.style.setProperty('--series-color', plotColors[index % plotColors.length]);
                if (/target|desired|reference/.test(key)) item.classList.add('vl-target');
                const signal = trace.signals[key], value = node('b', '—');
                item.append(node('span', signalLabels[key] || signal.label || key), value, node('span', signal.unit || '', 'vl-unit'));
                legend.append(item);panel.readouts.push([key, value]);
            });
            queuePlots();
        };
        choose.value = defaults[slot]?.id || '';
        choose.addEventListener('change', () => setGroup(choose.value));
        canvas.addEventListener('click', event => {
            if (!panel.bounds) return;
            const x = event.clientX - canvas.getBoundingClientRect().left;
            seekVideo((x - panel.bounds.left) / (panel.bounds.right - panel.bounds.left) * panel.bounds.end);
        });
        panels.push(panel);
        setGroup(choose.value);
    }
}

async function loadTrace(record, retry = false) {
    traceRequest?.abort();
    const token = ++traceToken;
    trace = null;panels = [];
    $('library-plots').replaceChildren();
    $('library-trace-content').hidden = true;
    $('library-trace-error').hidden = true;
    $('library-trace-status').textContent = '';
    $('library-sync-note').textContent = '';
    $('library-sync-clock').textContent = '';
    if (!record) return;
    const sync = record.sync, path = mediaURL(sync?.trace_path);
    if (!sync || !finite(sync.offset_s) || !path) {
        $('library-trace-status').textContent = '이 영상과 연결된 비행 기록·시각이 아직 확인되지 않았습니다. 영상은 전체 재생할 수 있습니다.';
        queuePlots();return;
    }
    const operator = sync.offset_s < 0 ? '−' : '+';
    $('library-sync-note').textContent = `영상 ${operator} ${Math.abs(sync.offset_s).toFixed(2)} s = ARM 상대 시각`
        + (finite(sync.uncertainty_s) ? ` · 시각 정렬 약 ±${sync.uncertainty_s.toFixed(2)} s` : ' · 시각 정렬 불확실성 미확인')
        + (/probable|provisional|tentative/i.test(sync.status || '') ? ' · 잠정 연결' : '');
    $('library-trace-status').textContent = '원본 비행 기록을 불러오는 중입니다.';
    const controller = new AbortController();traceRequest = controller;
    try {
        if (retry) traceCache.delete(path);
        let data = traceCache.get(path);
        if (!data) {
            const response = await fetch(path, {cache: 'no-store', signal: controller.signal});
            if (!response.ok) throw new Error(String(response.status));
            data = await response.json();
            if (!Array.isArray(data.time_s) || !data.time_s.length || !data.time_s.every(finite) || !data.signals || !Array.isArray(data.groups)) throw new Error('invalid trace');
            traceCache.set(path, data);
        }
        if (token !== traceToken || active?.id !== record.id) return;
        trace = data;
        $('library-trace-status').textContent = '';
        $('library-trace-source').textContent = data.source_label || '보존된 실제 비행 기록';
        $('library-trace-links').replaceChildren();
        for (const [source, value] of Object.entries(data.sources || {})) {
            const href = typeof value === 'string' ? mediaURL(value) : null;
            if (!href) continue;
            const link = node('a', ({pi: 'Pi 원본 기록', px4: 'Pixhawk 원본 기록', gs: '지상국 원본 기록'})[source] || source);
            link.href = href;link.target = '_blank';link.rel = 'noopener';
            $('library-trace-links').append(link);
        }
        const traceLink = node('a', '현재 그래프 자료');traceLink.href = path;traceLink.download = '';$('library-trace-links').append(traceLink);
        $('library-trace-notes').replaceChildren();
        for (const note of data.notes || []) $('library-trace-notes').append(node('li', typeof note === 'string' ? note : JSON.stringify(note)));
        $('library-trace-events').replaceChildren();
        for (const event of data.events || []) {
            const time = event.t_s - sync.offset_s;
            if (!finite(time) || time < 0 || time > videoEnd()) continue;
            const button = node('button', `${time.toFixed(1)}s · ${event.label || '기록 이벤트'}`);
            button.type = 'button';button.addEventListener('click', () => seekVideo(time));
            $('library-trace-events').append(button);
        }
        $('library-trace-content').hidden = false;
        buildPanels();
        queuePlots();
    } catch (error) {
        if (token !== traceToken || error.name === 'AbortError') return;
        $('library-trace-status').textContent = '';
        $('library-trace-error').hidden = false;
    }
}

function updateURL() {
    const url = new URL(location.href);
    if (active) url.searchParams.set('video', active.id);
    else url.searchParams.delete('video');
    if (selectedDate === 'all') url.searchParams.delete('date');
    else url.searchParams.set('date', selectedDate);
    url.hash = 'all-videos';
    history.replaceState(null, '', url);
}

function updateSelection() {
    root.querySelectorAll('[data-video-id]').forEach(button => {
        const selected = button.dataset.videoId === active?.id;
        button.setAttribute('aria-pressed', String(selected));
    });
    const index = visible.findIndex(record => record.id === active?.id);
    $('library-prev').disabled = index <= 0;
    $('library-next').disabled = index < 0 || index >= visible.length - 1;
    $('library-position').textContent = index < 0 ? '' : `${index + 1} / ${visible.length}`;
}

function select(record, writeURL = true) {
    video.pause();
    stopFrames();
    pendingSeek = null;
    active = record || null;
    $('library-viewer').hidden = !record;
    $('library-media-error').hidden = true;
    if (!record) {
        video.removeAttribute('src');
        video.removeAttribute('poster');
        video.load();
    } else {
        const playback = mediaURL(record.playback_path || record.source_path);
        const poster = mediaURL(record.poster_path);
        $('library-title').textContent = record.run ? `${record.run} · ${record.name}` : record.name;
        $('library-meta').textContent = `${dateLabel(record)} · ${duration(record.duration_s)}`;
        $('library-note').textContent = record.note || (record.run ? '' : '실험 회차 미확정 · 영상은 전체 재생할 수 있습니다.');
        $('library-note').hidden = !$('library-note').textContent;
        $('library-basis').textContent = (record.date_basis || '정확한 촬영 날짜를 확인할 근거가 아직 없습니다.')
            + (record.status ? ` · 영상·기록 연결: ${record.status}` : '');
        $('library-original').href = mediaURL(record.source_path) || '#';
        $('library-original').download = record.name;
        $('library-original').hidden = !mediaURL(record.source_path);
        const synchronized = record.synchronization_url;
        const validSync = typeof synchronized === 'string' && synchronized.startsWith('/') && !synchronized.startsWith('//');
        $('library-synchronized').hidden = !validSync;
        if (validSync) $('library-synchronized').href = synchronized;
        if (poster) video.poster = poster;
        else video.removeAttribute('poster');
        if (playback) {
            video.src = playback;
            video.load();
            $('library-player-status').textContent = '재생 버튼을 눌러 전체 영상을 확인하세요.';
        } else {
            video.removeAttribute('src');
            video.load();
            $('library-media-error').hidden = false;
        }
    }
    loadTrace(record);
    updateSelection();
    if (writeURL) updateURL();
}

function renderList(writeURL = false) {
    const query = $('library-search').value.trim().toLocaleLowerCase();
    visible = records.filter(record => (selectedDate === 'all' || groupKey(record) === selectedDate)
        && [record.name, record.run, record.date, record.date_label].filter(Boolean).join(' ').toLocaleLowerCase().includes(query));
    $('library-count').textContent = `${records.length}개 중 ${visible.length}개 표시`;
    $('library-groups').replaceChildren();
    $('library-empty').hidden = visible.length > 0;
    const groups = new Map();
    for (const record of visible) {
        const key = groupKey(record);
        if (!groups.has(key)) groups.set(key, []);
        groups.get(key).push(record);
    }
    for (const [key, items] of groups) {
        const group = node('div', undefined, 'vl-date-group');
        group.dataset.date = key;
        const title = node('h3', dateLabel(items[0]));
        title.append(node('span', `${items.length}개`, 'vl-group-count'));
        const list = node('div', undefined, 'vl-clips');
        for (const record of items) {
            const button = node('button', undefined, 'vl-clip');
            button.type = 'button';
            button.dataset.videoId = record.id;
            button.setAttribute('aria-label', `${dateLabel(record)} ${record.run || '회차 미확정'} ${record.name} ${duration(record.duration_s)} 영상 선택`);
            const preview = node('span', undefined, 'vl-preview');
            const poster = mediaURL(record.poster_path);
            if (poster) {
                const image = node('img');
                image.src = poster;
                image.alt = '';
                image.loading = 'lazy';
                image.addEventListener('error', () => preview.replaceChildren(node('span', '영상 미리보기 없음')));
                preview.append(image);
            } else preview.append(node('span', '영상 미리보기 없음'));
            const text = node('span', undefined, 'vl-clip-text');
            text.append(node('strong', record.run || '회차 미확정'), node('span', record.name, 'vl-filename'), node('small', '전체 ' + duration(record.duration_s)));
            button.append(preview, text);
            button.addEventListener('click', event => {
                select(record);
                const viewer = $('library-viewer');
                if (event.detail === 0) viewer.focus({preventScroll: true});
                viewer.scrollIntoView({block: 'start', behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth'});
            });
            list.append(button);
        }
        group.append(title, list);
        $('library-groups').append(group);
    }
    root.querySelectorAll('[data-library-date]').forEach(button => button.setAttribute('aria-pressed', String(button.dataset.libraryDate === selectedDate)));
    if (!visible.some(record => record.id === active?.id)) select(visible[0] || null, false);
    updateSelection();
    if (writeURL) updateURL();
}

function renderDates() {
    const dates = new Map();
    for (const record of records) {
        const key = groupKey(record);
        if (!dates.has(key)) dates.set(key, {label: dateLabel(record), count: 0});
        dates.get(key).count += 1;
    }
    $('library-dates').replaceChildren();
    for (const [key, info] of [['all', {label: '전체 날짜', count: records.length}], ...dates]) {
        const button = node('button', `${info.label} (${info.count})`);
        button.type = 'button';
        button.dataset.libraryDate = key;
        button.addEventListener('click', () => {selectedDate = key; renderList(true);});
        $('library-dates').append(button);
    }
}

function readLocation() {
    const params = new URLSearchParams(location.search);
    const wanted = records.find(record => record.id === params.get('video'));
    const date = params.get('date');
    selectedDate = date && records.some(record => groupKey(record) === date) ? date : 'all';
    if (wanted && selectedDate !== 'all' && groupKey(wanted) !== selectedDate) selectedDate = groupKey(wanted);
    $('library-search').value = '';
    active = null;
    renderList();
    if (wanted) select(wanted, false);
}

async function load() {
    request?.abort();
    request = new AbortController();
    video.pause();
    $('library-fetch-error').hidden = true;
    $('library-loading').hidden = false;
    $('library-reload').disabled = true;
    try {
        const response = await fetch('/api/videos', {cache: 'no-store', signal: request.signal});
        if (!response.ok) throw new Error(String(response.status));
        const data = await response.json();
        if (!Array.isArray(data.records)) throw new Error('invalid catalogue');
        records = data.records.slice().sort((a, b) => (b.date || '').localeCompare(a.date || '') || a.name.localeCompare(b.name));
        $('library-total').textContent = `보관된 실험 영상 ${records.length}개`;
        renderDates();
        readLocation();
        $('library-content').hidden = false;
    } catch (error) {
        if (error.name === 'AbortError') return;
        $('library-fetch-error').hidden = false;
        $('library-total').textContent = '영상 목록을 불러오지 못했습니다.';
    } finally {
        $('library-loading').hidden = true;
        $('library-reload').disabled = false;
    }
}

$('library-search').addEventListener('input', () => renderList(true));
$('library-clear').addEventListener('click', () => {
    $('library-search').value = '';
    selectedDate = 'all';
    renderList(true);
    $('library-search').focus();
});
$('library-prev').addEventListener('click', () => select(visible[visible.findIndex(record => record.id === active?.id) - 1]));
$('library-next').addEventListener('click', () => select(visible[visible.findIndex(record => record.id === active?.id) + 1]));
$('library-reload').addEventListener('click', load);
$('library-retry').addEventListener('click', load);
$('library-media-retry').addEventListener('click', () => {if (active) select(active, false);});
$('library-trace-retry').addEventListener('click', () => {if (active) loadTrace(active, true);});
$('library-time').addEventListener('input', () => seekVideo(Number($('library-time').value)));
video.addEventListener('loadedmetadata', () => {
    $('library-player-status').textContent = '전체 ' + duration(video.duration) + ' · 재생 및 탐색 가능';
    if (pendingSeek !== null) {const time = pendingSeek;pendingSeek = null;seekVideo(time);}
    invalidatePlots();
});
video.addEventListener('durationchange', invalidatePlots);
video.addEventListener('timeupdate', queuePlots);
video.addEventListener('seeking', queuePlots);
video.addEventListener('seeked', queuePlots);
video.addEventListener('pause', () => {stopFrames();queuePlots();});
video.addEventListener('ended', () => {stopFrames();queuePlots();});
video.addEventListener('error', () => {
    if (!active) return;
    $('library-player-status').textContent = '';
    $('library-media-error').hidden = false;
});
video.addEventListener('play', () => {
    runFrames();
    document.querySelectorAll('video').forEach(other => {if (other !== video) other.pause();});
    document.querySelectorAll('iframe').forEach(frame => {
        try {frame.contentDocument?.querySelectorAll('video').forEach(other => other.pause());}
        catch { /* Other origins do not expose their video elements. */ }
    });
});
window.addEventListener('popstate', () => {if (records.length) readLocation();});
window.addEventListener('resize', invalidatePlots);
load();
