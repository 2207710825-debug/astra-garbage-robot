const elements = {
    onlineChip: document.querySelector("#online-chip"),
    greeting: document.querySelector("#greeting"),
    robotStatus: document.querySelector("#robot-status"),
    taskDescription: document.querySelector("#task-description"),
    batteryValue: document.querySelector("#battery-value"),
    batteryFill: document.querySelector("#battery-fill"),
    primaryAction: document.querySelector("#primary-action"),
    primaryLabel: document.querySelector("#primary-label"),
    primaryIcon: document.querySelector("#primary-icon"),
    dockButton: document.querySelector("#dock-button"),
    locateButton: document.querySelector("#locate-button"),
    selectAll: document.querySelector("#select-all"),
    viewLabel: document.querySelector("#view-label"),
    mapTitle: document.querySelector("#map-title"),
    mapViewButton: document.querySelector("#map-view-button"),
    cameraViewButton: document.querySelector("#camera-view-button"),
    mapStage: document.querySelector("#map-stage"),
    cameraStage: document.querySelector("#camera-stage"),
    liveCamera: document.querySelector("#live-camera"),
    cameraEmpty: document.querySelector("#camera-empty"),
    openCamera: document.querySelector("#open-camera"),
    closeCamera: document.querySelector("#close-camera"),
    cameraLiveState: document.querySelector("#camera-live-state"),
    cameraDevice: document.querySelector("#camera-device"),
    cameraModeLabel: document.querySelector("#camera-mode-label"),
    cameraEffectCaption: document.querySelector("#camera-effect-caption"),
    robotMarker: document.querySelector("#robot-marker"),
    modeSummary: document.querySelector("#mode-summary"),
    workModeSummary: document.querySelector("#work-mode-summary"),
    suctionSummary: document.querySelector("#suction-summary"),
    todayArea: document.querySelector("#today-area"),
    todayDuration: document.querySelector("#today-duration"),
    wasteCleaned: document.querySelector("#waste-cleaned"),
    dustBinValue: document.querySelector("#dust-bin-value"),
    toast: document.querySelector("#toast"),
};

const state = {
    robot: null,
    selectedRooms: new Set(["living_room", "dining_room", "kitchen", "bedroom"]),
    initialSelectionLoaded: false,
    busy: false,
    toastTimer: null,
    routeIndex: 0,
    activeView: "map",
    cameraStream: null,
};

const roomNames = {
    living_room: "客厅",
    dining_room: "餐厅",
    kitchen: "厨房",
    bedroom: "卧室",
};

const modeLabels = {
    smart: "智能清扫",
    vacuum: "仅吸尘",
    edge: "沿边清扫",
    spot: "重点清扫",
};

const workModeLabels = {
    mapping: "建图 / 遥控",
    light_garbage: "轻度垃圾清扫",
    area_clean: "区域清扫",
    tidy: "收纳整理",
    pet_tracking: "宠物追踪",
};

const workModeStartLabels = {
    mapping: "开始建图",
    light_garbage: "开始清扫",
    area_clean: "开始区域清扫",
    tidy: "开始整理",
    pet_tracking: "开始追踪",
};

const cameraEffectCaptions = {
    mapping: "定位特征与建图网格演示",
    light_garbage: "垃圾检测框演示",
    area_clean: "区域覆盖效果演示",
    tidy: "物品与收纳点匹配演示",
    pet_tracking: "宠物 Track ID 与轨迹演示",
};

const suctionLabels = {
    quiet: "安静",
    standard: "标准",
    strong: "强力",
    max: "超强",
};

const routePoints = [
    [130, 402],
    [210, 360],
    [290, 376],
    [360, 330],
    [430, 276],
    [510, 251],
    [592, 267],
    [674, 212],
];

function setGreeting() {
    const hour = new Date().getHours();
    if (hour < 6) elements.greeting.textContent = "夜深了";
    else if (hour < 12) elements.greeting.textContent = "早上好";
    else if (hour < 18) elements.greeting.textContent = "下午好";
    else elements.greeting.textContent = "晚上好";
}

function showToast(message) {
    window.clearTimeout(state.toastTimer);
    elements.toast.textContent = message;
    elements.toast.classList.add("is-visible");
    state.toastTimer = window.setTimeout(() => {
        elements.toast.classList.remove("is-visible");
    }, 2300);
}

function setCameraMode(workMode) {
    const mode = workMode || "light_garbage";
    elements.cameraStage.dataset.mode = mode;
    elements.cameraModeLabel.textContent = workModeLabels[mode] || "轻度垃圾清扫";
    elements.cameraEffectCaption.textContent = cameraEffectCaptions[mode] || "视觉效果演示";
}

function setActiveView(view) {
    state.activeView = view;
    const showingCamera = view === "camera";
    elements.mapStage.hidden = showingCamera;
    elements.cameraStage.hidden = !showingCamera;
    document.querySelectorAll(".map-only").forEach((element) => {
        element.hidden = showingCamera;
    });
    elements.mapViewButton.classList.toggle("is-active", !showingCamera);
    elements.cameraViewButton.classList.toggle("is-active", showingCamera);
    elements.mapViewButton.setAttribute("aria-selected", String(!showingCamera));
    elements.cameraViewButton.setAttribute("aria-selected", String(showingCamera));
    elements.viewLabel.textContent = showingCamera ? "机器人视角" : "家庭地图";
    elements.mapTitle.textContent = showingCamera ? "实时摄像头" : "一楼";

    if (!showingCamera) {
        stopCamera(true);
    }
}

async function refreshCameraDevices(activeDeviceId = "") {
    if (!navigator.mediaDevices?.enumerateDevices) return;
    const devices = (await navigator.mediaDevices.enumerateDevices()).filter((device) => device.kind === "videoinput");
    elements.cameraDevice.replaceChildren();
    devices.forEach((device, index) => {
        const option = document.createElement("option");
        option.value = device.deviceId;
        option.textContent = device.label || `摄像头 ${index + 1}`;
        option.selected = Boolean(activeDeviceId && device.deviceId === activeDeviceId);
        elements.cameraDevice.append(option);
    });
    if (devices.length === 0) {
        const option = document.createElement("option");
        option.value = "";
        option.textContent = "未发现摄像头";
        elements.cameraDevice.append(option);
    }
    elements.cameraDevice.disabled = devices.length < 2;
}

async function startCamera(deviceId = "") {
    if (!navigator.mediaDevices?.getUserMedia) {
        showToast("当前浏览器不支持摄像头，请使用新版 Edge 或 Chrome");
        return;
    }

    stopCamera(true);
    const videoConstraints = deviceId
        ? { deviceId: { exact: deviceId }, width: { ideal: 1280 }, height: { ideal: 720 } }
        : { facingMode: { ideal: "environment" }, width: { ideal: 1280 }, height: { ideal: 720 } };

    elements.openCamera.disabled = true;
    elements.cameraLiveState.querySelector("b").textContent = "正在请求摄像头权限";
    try {
        const stream = await navigator.mediaDevices.getUserMedia({ video: videoConstraints, audio: false });
        state.cameraStream = stream;
        elements.liveCamera.srcObject = stream;
        await elements.liveCamera.play();
        const activeTrack = stream.getVideoTracks()[0];
        const activeDeviceId = activeTrack.getSettings().deviceId || deviceId;
        await refreshCameraDevices(activeDeviceId);
        elements.cameraEmpty.hidden = true;
        elements.closeCamera.hidden = false;
        elements.cameraLiveState.classList.add("is-live");
        elements.cameraLiveState.querySelector("b").textContent = "摄像头已开启";
        showToast("摄像头已开启，画面仅在本地预览");
    } catch (error) {
        elements.cameraEmpty.hidden = false;
        elements.cameraLiveState.classList.remove("is-live");
        elements.cameraLiveState.querySelector("b").textContent = "摄像头未开启";
        showToast("无法打开摄像头，请允许权限并确认设备未被占用");
    } finally {
        elements.openCamera.disabled = false;
    }
}

function stopCamera(silent = false) {
    state.cameraStream?.getTracks().forEach((track) => track.stop());
    state.cameraStream = null;
    elements.liveCamera.srcObject = null;
    elements.cameraEmpty.hidden = false;
    elements.closeCamera.hidden = true;
    elements.cameraLiveState.classList.remove("is-live");
    elements.cameraLiveState.querySelector("b").textContent = "摄像头未开启";
    if (!silent) showToast("摄像头已关闭");
}

function renderRoomSelection() {
    document.querySelectorAll("[data-room]").forEach((element) => {
        const isSelected = state.selectedRooms.has(element.dataset.room);
        element.classList.toggle("is-selected", isSelected);
        element.setAttribute("aria-pressed", String(isSelected));
    });
    elements.selectAll.textContent = state.selectedRooms.size === 4 ? "取消全选" : "全屋";
}

function toggleRoom(room) {
    if (state.selectedRooms.has(room)) {
        state.selectedRooms.delete(room);
    } else {
        state.selectedRooms.add(room);
    }
    renderRoomSelection();
}

function roomDescription(roomIds) {
    const names = roomIds.map((room) => roomNames[room]).filter(Boolean);
    if (names.length === 4) return "全屋";
    return names.join(" · ") || "未选择房间";
}

function setButtonState(status) {
    const isReturning = status === "returning";
    elements.primaryAction.disabled = state.busy || isReturning;
    elements.dockButton.disabled = state.busy || status === "docked" || isReturning;

    if (status === "cleaning") {
        elements.primaryLabel.textContent = "暂停清扫";
        elements.primaryIcon.setAttribute("d", "M8 6h3v12H8Zm5 0h3v12h-3Z");
    } else if (status === "paused") {
        elements.primaryLabel.textContent = "继续清扫";
        elements.primaryIcon.setAttribute("d", "m9 6 9 6-9 6Z");
    } else if (isReturning) {
        elements.primaryLabel.textContent = "正在回充";
        elements.primaryIcon.setAttribute("d", "M5 12h14m-6-6 6 6-6 6");
    } else {
        elements.primaryLabel.textContent = workModeStartLabels[state.robot?.work_mode] || "开始清扫";
        elements.primaryIcon.setAttribute("d", "m9 6 9 6-9 6Z");
    }
}

function renderRobot(robot) {
    state.robot = robot;
    elements.onlineChip.classList.toggle("is-offline", !robot.online);
    elements.onlineChip.querySelector("span").textContent = robot.online ? "机器人在线" : "机器人离线";
    elements.robotStatus.textContent = robot.status_label;
    elements.batteryValue.textContent = `${robot.battery}%`;
    elements.batteryFill.style.width = `${robot.battery}%`;
    elements.mapStage.dataset.status = robot.status;
    setCameraMode(robot.work_mode);
    elements.modeSummary.textContent = robot.mode_label;
    elements.workModeSummary.textContent = robot.work_mode_label || workModeLabels[robot.work_mode] || "轻度垃圾清扫";
    elements.suctionSummary.textContent = robot.suction_label;
    elements.todayArea.textContent = robot.today.area_m2.toFixed(1);
    elements.todayDuration.textContent = robot.today.duration_min;
    elements.wasteCleaned.textContent = robot.today.waste_cleaned;
    elements.dustBinValue.textContent = robot.consumables.dust_bin < 15 ? "建议清理" : "充足";

    if (!state.initialSelectionLoaded || ["cleaning", "paused"].includes(robot.status)) {
        state.selectedRooms = new Set(robot.selected_rooms);
        state.initialSelectionLoaded = true;
        renderRoomSelection();
    }

    document.querySelectorAll("[data-mode]").forEach((button) => {
        button.classList.toggle("is-active", button.dataset.mode === robot.mode);
    });
    document.querySelectorAll("[data-suction]").forEach((button) => {
        button.classList.toggle("is-active", button.dataset.suction === robot.suction);
    });

    document.querySelectorAll("[data-work-mode]").forEach((button) => {
        const active = button.dataset.workMode === robot.work_mode;
        button.classList.toggle("is-active", active);
        button.setAttribute("aria-pressed", String(active));
    });

    const workLabel = workModeLabels[robot.work_mode] || "轻度垃圾清扫";
    if (robot.status === "cleaning" && robot.task) {
        elements.taskDescription.textContent = robot.work_mode === "pet_tracking"
            ? `宠物追踪中 · 保持安全跟随距离`
            : `${roomDescription(robot.task.rooms)} · ${workLabel} · 已完成 ${robot.task.progress}%`;
    } else if (robot.status === "paused" && robot.task) {
        elements.taskDescription.textContent = `${roomDescription(robot.task.rooms)} · ${workLabel} · 点击继续完成任务`;
    } else if (robot.status === "returning") {
        elements.taskDescription.textContent = "正在规划最短路线返回充电座";
    } else if (robot.status === "docked") {
        elements.taskDescription.textContent = `${workLabel} · 已在充电座，随时可以开始`;
        elements.robotMarker.setAttribute("transform", "translate(130 402)");
        state.routeIndex = 0;
    } else {
        elements.taskDescription.textContent = `${workLabel} · 设备状态正常，等待任务`;
    }

    setButtonState(robot.status);
}

async function fetchStatus() {
    try {
        const response = await fetch("/api/robot/status", { cache: "no-store" });
        const data = await response.json();
        if (!response.ok || !data.ok) throw new Error(data.error || "无法读取机器人状态");
        renderRobot(data.robot);
    } catch (error) {
        elements.onlineChip.classList.add("is-offline");
        elements.onlineChip.querySelector("span").textContent = "连接中断";
        showToast(error.message);
    }
}

async function sendCommand(action, extra = {}) {
    if (state.busy) return;
    state.busy = true;
    if (state.robot) setButtonState(state.robot.status);

    try {
        const response = await fetch("/api/robot/command", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action, ...extra }),
        });
        const data = await response.json();
        if (!response.ok || !data.ok) throw new Error(data.error || "操作未完成");
        renderRobot(data.robot);
        if (data.message) showToast(data.message);
    } catch (error) {
        showToast(error.message);
    } finally {
        state.busy = false;
        if (state.robot) setButtonState(state.robot.status);
    }
}

async function handlePrimaryAction() {
    const status = state.robot?.status;
    if (status === "cleaning") {
        await sendCommand("pause");
        return;
    }
    if (status === "paused") {
        await sendCommand("resume");
        return;
    }
    if (state.selectedRooms.size === 0) {
        showToast("请先在地图上选择至少一个房间");
        return;
    }
    await sendCommand("start", {
        rooms: [...state.selectedRooms],
        work_mode: state.robot?.work_mode,
    });
}

async function updatePreferences(changes) {
    const mode = changes.mode || state.robot?.mode || "smart";
    const suction = changes.suction || state.robot?.suction || "standard";
    const workMode = changes.work_mode || state.robot?.work_mode || "light_garbage";
    await sendCommand("set_preferences", { mode, suction, work_mode: workMode });
}

function animateRobot() {
    if (!state.robot) return;

    if (state.robot.status === "cleaning") {
        state.routeIndex = (state.routeIndex + 1) % routePoints.length;
        const [x, y] = routePoints[state.routeIndex];
        elements.robotMarker.setAttribute("transform", `translate(${x} ${y})`);
    } else if (state.robot.status === "returning") {
        state.routeIndex = Math.max(0, state.routeIndex - 1);
        const [x, y] = routePoints[state.routeIndex];
        elements.robotMarker.setAttribute("transform", `translate(${x} ${y})`);
    }
}

document.querySelectorAll(".map-room, .room-chip").forEach((element) => {
    element.addEventListener("click", () => toggleRoom(element.dataset.room));
    element.addEventListener("keydown", (event) => {
        if (event.key === "Enter" || event.key === " ") {
            event.preventDefault();
            toggleRoom(element.dataset.room);
        }
    });
});

elements.selectAll.addEventListener("click", () => {
    state.selectedRooms = state.selectedRooms.size === 4
        ? new Set()
        : new Set(Object.keys(roomNames));
    renderRoomSelection();
});

elements.primaryAction.addEventListener("click", handlePrimaryAction);
elements.dockButton.addEventListener("click", () => sendCommand("dock"));
elements.locateButton.addEventListener("click", () => sendCommand("locate"));

document.querySelectorAll("[data-work-mode]").forEach((button) => {
    button.addEventListener("click", async () => {
        await updatePreferences({ work_mode: button.dataset.workMode });
        setActiveView("camera");
    });
});

elements.mapViewButton.addEventListener("click", () => setActiveView("map"));
elements.cameraViewButton.addEventListener("click", () => setActiveView("camera"));
elements.openCamera.addEventListener("click", () => startCamera());
elements.closeCamera.addEventListener("click", () => stopCamera());
elements.cameraDevice.addEventListener("change", () => startCamera(elements.cameraDevice.value));

document.querySelectorAll(".mode-option[data-mode]").forEach((button) => {
    button.addEventListener("click", () => updatePreferences({ mode: button.dataset.mode }));
});

document.querySelectorAll("[data-suction]").forEach((button) => {
    button.addEventListener("click", () => updatePreferences({ suction: button.dataset.suction }));
});

document.querySelectorAll(".nav-item:not(.is-active), .mobile-nav button:not(.is-active), .schedule-card button").forEach((button) => {
    button.addEventListener("click", () => showToast("该页面将在接入机器人后开放"));
});

setGreeting();
renderRoomSelection();
setActiveView("map");
fetchStatus();
window.setInterval(fetchStatus, 2000);
window.setInterval(animateRobot, 1300);
window.addEventListener("beforeunload", () => stopCamera(true));
