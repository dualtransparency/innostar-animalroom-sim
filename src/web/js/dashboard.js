(function () {
  const $ = (id) => document.getElementById(id);
  const ros = new Rosbridge();
  const hz = { status: [] };
  const WHEELS = [
    { id: "FL", name: "前左" },
    { id: "FR", name: "前右" },
    { id: "RL", name: "后左" },
    { id: "RR", name: "后右" },
  ];
  const COUNTS_PER_REV = 4096;

  const last = {
    pos: [0, 0, 0, 0],
    prevPos: [null, null, null, null],
    rpm: [0, 0, 0, 0],
    hubDeg: [0, 0, 0, 0],
    steer: [0, 0, 0, 0],
    axleOk: [true, true],
  };
  let lastFrame = performance.now();
  let nodePollTimer = null;

  // 已知节点中文名；未收录时用词根猜测
  const NODE_META = {
    svtrobo_swerve_node: { zh: "底盘控制", core: true },
    steering_position_node: { zh: "转向角反馈", core: true },
    zlac8015d_rpm_node: { zh: "轮毂反馈", core: true },
    system_health_node: { zh: "系统健康汇总", core: true },
    lift_state_node: { zh: "升降杆状态", core: true },
    hall_rs485_controller_node: { zh: "霍尔升降控制", core: false },
    motor_serial_integrated_node: { zh: "升降电机串口", core: false },
    vinci_servo_feedback_node: { zh: "舵机反馈", core: false },
    vinci_servo_feedback_node_init: { zh: "舵机反馈(初始化)", core: false },
    ps2_teleop_node: { zh: "PS2 遥控", core: false },
    f710_teleop_node: { zh: "F710 遥控", core: false },
    multimode_teleop_node: { zh: "多模遥控", core: false },
    amazing_hand_node: { zh: "Amazing 灵巧手", core: false },
    linker_hand_sdk: { zh: "Linker 灵巧手", core: false },
    linker_hand_sdk_left: { zh: "Linker 灵巧手(左)", core: false },
    linker_hand_sdk_right: { zh: "Linker 灵巧手(右)", core: false },
    linker_hand_advanced_o6: { zh: "Linker 手 O6", core: false },
    linker_hand_advanced_l6: { zh: "Linker 手 L6", core: false },
    linker_hand_advanced_l7: { zh: "Linker 手 L7", core: false },
    linker_hand_advanced_l10: { zh: "Linker 手 L10", core: false },
    linker_hand_advanced_g20: { zh: "Linker 手 G20", core: false },
    linker_hand_collect_l7: { zh: "Linker 手采集 L7", core: false },
    rosbridge_websocket: { zh: "WebSocket 桥接", core: false },
    rosapi: { zh: "ROS 接口服务", core: false },
    rosapi_params: { zh: "参数接口服务", core: false },
    robot_state_publisher: { zh: "机器人状态发布", core: false },
    joint_state_publisher: { zh: "关节状态发布", core: false },
    joint_state_publisher_gui: { zh: "关节状态 GUI", core: false },
    transform_listener_impl: { zh: "坐标变换监听", core: false },
    static_transform_publisher: { zh: "静态坐标变换", core: false },
    rviz2: { zh: "RViz 可视化", core: false },
    foxglove_bridge: { zh: "Foxglove 桥接", core: false },
    teleop_twist_keyboard: { zh: "键盘遥控", core: false },
    teleop_twist_joy: { zh: "手柄遥控", core: false },
    joy_node: { zh: "手柄输入", core: false },
    joy: { zh: "手柄输入", core: false },
  };

  const TOKEN_ZH = {
    rosbridge: "ROS桥接",
    websocket: "WebSocket",
    rosapi: "ROS接口",
    params: "参数",
    param: "参数",
    teleop: "遥控",
    twist: "速度指令",
    keyboard: "键盘",
    joy: "手柄",
    gamepad: "手柄",
    steering: "转向",
    steer: "转向",
    position: "位置",
    feedback: "反馈",
    health: "健康",
    system: "系统",
    status: "状态",
    state: "状态",
    lift: "升降",
    hall: "霍尔",
    servo: "舵机",
    motor: "电机",
    wheel: "轮",
    hub: "轮毂",
    rpm: "转速",
    swerve: "舵轮底盘",
    chassis: "底盘",
    robot: "机器人",
    hand: "灵巧手",
    linker: "Linker",
    amazing: "Amazing",
    camera: "相机",
    image: "图像",
    depth: "深度",
    lidar: "激光雷达",
    imu: "惯导",
    gps: "定位",
    nav: "导航",
    map: "地图",
    slam: "建图",
    controller: "控制器",
    control: "控制",
    driver: "驱动",
    bridge: "桥接",
    server: "服务",
    client: "客户端",
    launch: "启动",
    publisher: "发布",
    subscriber: "订阅",
    listener: "监听",
    transform: "坐标变换",
    static: "静态",
    joint: "关节",
    serial: "串口",
    can: "CAN",
    rs485: "RS485",
    integrated: "集成",
    multimode: "多模",
    calibrator: "标定",
    zero: "零位",
    fault: "故障",
    debug: "调试",
    test: "测试",
    demo: "演示",
    gui: "界面",
    web: "网页",
    vinci: "Vinci",
    zlac8015d: "ZLAC轮毂",
    svtrobo: "SVT",
    node: "",
    init: "初始化",
    left: "左",
    right: "右",
    front: "前",
    rear: "后",
    advanced: "高级",
    collect: "采集",
    sdk: "SDK",
  };

  function shortNodeName(full) {
    const s = String(full || "");
    const slash = s.lastIndexOf("/");
    return slash >= 0 ? s.slice(slash + 1) : s;
  }

  function guessNodeZh(name) {
    const known = NODE_META[name];
    if (known && known.zh) return { zh: known.zh, core: !!known.core, known: true };

    let base = name.replace(/^_+/, "");
    // launch_ros / ros2cli 临时节点
    if (/^launch_ros_/.test(base)) {
      return { zh: "Launch 临时节点", core: false, known: false };
    }
    if (/^_?ros2cli_/.test(base) || /^_ros2cli/.test(name)) {
      return { zh: "命令行工具", core: false, known: false };
    }

    const parts = base.replace(/_node$/i, "").split(/[_-]+/).filter(Boolean);
    const words = [];
    parts.forEach(function (p) {
      const key = p.toLowerCase();
      if (Object.prototype.hasOwnProperty.call(TOKEN_ZH, key)) {
        const t = TOKEN_ZH[key];
        if (t) words.push(t);
      } else if (/^[a-z]+$/i.test(p) && p.length <= 12) {
        words.push(p.toUpperCase());
      } else {
        words.push(p);
      }
    });
    let zh = words.join("").trim() || name;
    if (zh && !/节点$/.test(zh) && /_node$/i.test(name)) zh += "节点";
    return { zh: zh, core: false, known: false };
  }

  function nodeLabel(full) {
    return guessNodeZh(shortNodeName(full)).zh;
  }

  function renderNodes(nodes) {
    const list = $("nodeList");
    const count = $("nodeCount");
    if (!list || !count) return;
    const arr = (nodes || [])
      .map(String)
      .filter(Boolean)
      .sort(function (a, b) {
        return nodeLabel(a).localeCompare(nodeLabel(b), "zh");
      });
    count.textContent = String(arr.length);
    if (!arr.length) {
      list.innerHTML = '<li class="node-empty">无节点</li>';
      return;
    }
    list.innerHTML = arr
      .map(function (n) {
        const name = shortNodeName(n);
        const info = guessNodeZh(name);
        const cls =
          (info.core ? " core" : "") + (info.known ? "" : " guessed");
        return (
          '<li class="' +
          cls.trim() +
          '" title="' +
          n.replace(/"/g, "&quot;") +
          '">' +
          '<span class="node-zh">' +
          info.zh +
          "</span>" +
          '<span class="node-id">' +
          name +
          "</span>" +
          "</li>"
        );
      })
      .join("");
  }

  function setNodesIdle(text) {
    const list = $("nodeList");
    const count = $("nodeCount");
    if (count) count.textContent = "0";
    if (list) list.innerHTML = '<li class="node-empty">' + text + "</li>";
  }

  function stopNodePoll() {
    if (nodePollTimer) {
      clearInterval(nodePollTimer);
      nodePollTimer = null;
    }
  }

  function pollNodes() {
    ros
      .callService("/rosapi/nodes", "rosapi_msgs/srv/Nodes", {})
      .then(function (values) {
        renderNodes((values && values.nodes) || []);
      })
      .catch(function () {
        setNodesIdle("查询失败");
      });
  }

  function startNodePoll() {
    stopNodePoll();
    pollNodes();
    nodePollTimer = setInterval(pollNodes, 2000);
  }

  function tireSvg(id, prefix) {
    const p = prefix || "";
    const g1 = "rg" + p + id;
    const g2 = "rim" + p + id;
    const g3 = "arr" + p + id;
    return (
      '<svg class="tire-svg" viewBox="0 0 120 120" aria-hidden="true">' +
      "<defs>" +
      '<radialGradient id="' + g1 + '" cx="50%" cy="45%" r="55%">' +
      '<stop offset="0%" stop-color="#3a4555"/>' +
      '<stop offset="55%" stop-color="#1a222c"/>' +
      '<stop offset="100%" stop-color="#0b1016"/>' +
      "</radialGradient>" +
      '<radialGradient id="' + g2 + '" cx="40%" cy="35%" r="65%">' +
      '<stop offset="0%" stop-color="#8adfff"/>' +
      '<stop offset="45%" stop-color="#2a6f8a"/>' +
      '<stop offset="100%" stop-color="#143040"/>' +
      "</radialGradient>" +
      '<linearGradient id="' + g3 + '" x1="0" y1="0" x2="0" y2="1">' +
      '<stop offset="0%" stop-color="#5eead4"/>' +
      '<stop offset="100%" stop-color="#22d3ee"/>' +
      "</linearGradient>" +
      "</defs>" +
      '<g id="steer' + p + id + '" transform="rotate(0 60 60)">' +
      '<circle cx="60" cy="60" r="54" fill="url(#' + g1 + ')" stroke="#5a6a7a" stroke-width="1.2"/>' +
      '<g stroke="#0a0e14" stroke-width="3.5" stroke-linecap="round" opacity="0.85">' +
      '<path d="M60 8v7"/><path d="M60 105v7"/><path d="M8 60h7"/><path d="M105 60h7"/>' +
      '<path d="M22 22l5 5"/><path d="M93 93l5 5"/><path d="M98 22l-5 5"/><path d="M27 93l-5 5"/>' +
      "</g>" +
      '<circle cx="60" cy="60" r="34" fill="url(#' + g2 + ')" stroke="#9ae8ff" stroke-width="1.4"/>' +
      '<circle cx="60" cy="60" r="28" fill="none" stroke="rgba(180,240,255,0.25)" stroke-width="1"/>' +
      '<g id="hub' + p + id + '" transform="rotate(0 60 60)">' +
      '<g stroke="#c8f4ff" stroke-width="2.4" stroke-linecap="round" opacity="0.9">' +
      '<line x1="60" y1="60" x2="60" y2="34"/>' +
      '<line x1="60" y1="60" x2="82.5" y2="73"/>' +
      '<line x1="60" y1="60" x2="37.5" y2="73"/>' +
      "</g>" +
      '<polygon points="60,30 54,42 66,42" fill="url(#' + g3 + ')" stroke="#0b2030" stroke-width="0.8"/>' +
      '<circle cx="60" cy="60" r="7" fill="#1a3040" stroke="#7cf0ff" stroke-width="1.6"/>' +
      '<circle cx="60" cy="60" r="2.8" fill="#7cf0ff"/>' +
      "</g></g></svg>"
    );
  }

  function buildWheels() {
    $("wheels").innerHTML = WHEELS.map(function (w) {
      return (
        '<article class="wheel" id="card' + w.id + '">' +
        "<header>" + w.name + " <small>" + w.id + "</small></header>" +
        '<div class="wheel-viz">' + tireSvg(w.id, "") + "</div>" +
        '<div class="num" id="t' + w.id + '">—</div>' +
        '<div class="unit">温度</div>' +
        '<div class="wheel-meta">' +
        "<div>电流 <b id=\"i" + w.id + "\">—</b></div>" +
        "<div>位置 <b id=\"p" + w.id + "\">—</b></div>" +
        "</div>" +
        '<div class="wheel-st ok" id="st' + w.id + '"><i></i> 正常</div>' +
        "</article>"
      );
    }).join("");

    $("steers").innerHTML = WHEELS.map(function (w) {
      return (
        '<article class="wheel" id="scard' + w.id + '">' +
        "<header>" + w.name + " <small>" + w.id + "</small></header>" +
        '<div class="wheel-viz">' + tireSvg(w.id, "S") + "</div>" +
        '<div class="num" id="sa' + w.id + '">—</div>' +
        '<div class="unit">转向角</div>' +
        "</article>"
      );
    }).join("");
  }

  function fmt(n, d) {
    if (n === undefined || n === null || Number.isNaN(Number(n))) return "—";
    return Number(n).toFixed(d);
  }

  function fmtInt(n) {
    if (n === undefined || n === null || Number.isNaN(Number(n))) return "—";
    return String(Math.round(Number(n)));
  }

  function measureHz(buf) {
    const now = performance.now();
    buf.push(now);
    while (buf.length && now - buf[0] > 2000) buf.shift();
    if (buf.length < 2) return "—";
    return ((buf.length - 1) / ((now - buf[0]) / 1000)).toFixed(1);
  }

  function tickClock() {
    const d = new Date();
    const p = (n) => String(n).padStart(2, "0");
    $("clock").textContent =
      d.getFullYear() + "-" + p(d.getMonth() + 1) + "-" + p(d.getDate()) +
      " " + p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
  }

  function setOnline(state) {
    const badge = $("onlineBadge");
    const text = $("onlineText");
    if (state === "open") {
      badge.className = "badge-online";
      text.textContent = "在线";
    } else if (state === "connecting") {
      badge.className = "badge-wait";
      text.textContent = "连接中";
    } else {
      badge.className = "badge-offline";
      text.textContent = "离线";
    }
  }

  function refreshHub() {
    WHEELS.forEach(function (w, i) {
      const hubDeg = last.hubDeg[i];
      const steerDeg = (Number(last.steer[i]) || 0) * (180 / Math.PI);

      const hub = $("hub" + w.id);
      const steer = $("steer" + w.id);
      if (hub) hub.setAttribute("transform", "rotate(" + hubDeg.toFixed(1) + " 60 60)");
      if (steer) steer.setAttribute("transform", "rotate(" + steerDeg.toFixed(1) + " 60 60)");

      // 转向卡片：整轮只跟舵角转
      const sHub = $("hubS" + w.id);
      const sSteer = $("steerS" + w.id);
      if (sHub) sHub.setAttribute("transform", "rotate(0 60 60)");
      if (sSteer) sSteer.setAttribute("transform", "rotate(" + steerDeg.toFixed(1) + " 60 60)");

      const sa = $("sa" + w.id);
      if (sa) sa.textContent = steerDeg.toFixed(1) + "°";
      const a = $("a" + w.id);
      if (a) a.textContent = steerDeg.toFixed(1) + "°";
    });
  }

  function animate() {
    const now = performance.now();
    const dt = Math.min(0.05, (now - lastFrame) / 1000);
    lastFrame = now;
    let moving = false;
    for (let i = 0; i < 4; i++) {
      if (Math.abs(last.rpm[i]) > 0.3) {
        last.hubDeg[i] += (last.rpm[i] / 60) * 360 * dt;
        moving = true;
      }
    }
    if (moving) refreshHub();
    requestAnimationFrame(animate);
  }

  function parsePart(raw) {
    const text = String(raw || "").trim();
    const m = text.match(/^(升降|转向|轮毂)\s*[:：]\s*(.*)$/);
    const name = m ? m[1] : "";
    const rest = m ? m[2].trim() : text;
    const ok = rest === "正常";
    let detail = "";
    if (!ok && rest) {
      if (rest.indexOf("故障") === 0) {
        const dm = rest.match(/^故障\s*[\(（]([\s\S]+)[\)）]\s*$/);
        detail = dm
          ? dm[1]
          : rest.replace(/^故障/, "").replace(/^[\(（]|[\)）]$/g, "").trim();
      } else {
        detail = rest;
      }
    }
    return { name: name, ok: ok, bad: !ok && !!rest, detail: detail };
  }

  function parseSystem(s) {
    const parts = String(s || "")
      .split("|")
      .map((x) => x.trim())
      .filter(Boolean);
    const faults = [];
    let anyOk = false;
    parts.forEach((p) => {
      const part = parsePart(p);
      if (part.ok) anyOk = true;
      if (part.bad) faults.push(part);
    });

    const overall = $("overallBadge");
    const card = $("faultCard");
    const main = $("faultMain");
    const list = $("faultList");

    if (faults.length) {
      overall.className = "overall-badge bad";
      overall.textContent = "故障";
      card.className = "card fault-card bad";
      main.hidden = true;
      list.hidden = false;
      list.innerHTML = faults
        .map(
          (f) =>
            '<div class="fault-item"><div class="fault-title">⚠ ' +
            f.name +
            "系统故障</div>" +
            (f.detail ? '<div class="fault-detail">' + f.detail + "</div>" : "") +
            "</div>"
        )
        .join("");
    } else if (anyOk || s) {
      overall.className = "overall-badge ok";
      overall.textContent = "正常";
      card.className = "card fault-card ok";
      main.hidden = false;
      main.innerHTML = "<i></i> 系统正常";
      list.hidden = true;
      list.innerHTML = "";
    } else {
      overall.className = "overall-badge wait";
      overall.textContent = "等待数据";
      card.className = "card fault-card ok";
      main.hidden = false;
      main.innerHTML = "<i></i> 系统正常";
      list.hidden = true;
    }
  }

  function axleOk(text) {
    const t = String(text || "").trim();
    return !t || t === "无故障" || t.indexOf("无故障") >= 0;
  }

  function setWheelStatus() {
    WHEELS.forEach((w, i) => {
      const ok = last.axleOk[i < 2 ? 0 : 1];
      const card = $("card" + w.id);
      const st = $("st" + w.id);
      if (!card || !st) return;
      card.classList.toggle("bad", !ok);
      st.className = "wheel-st " + (ok ? "ok" : "bad");
      st.innerHTML = ok ? "<i></i> 正常" : "<i></i> 故障";
    });
  }

  function onHubFaultName(msg) {
    const s = (msg && msg.data) || "";
    const parts = String(s).split(";");
    let front = "";
    let rear = "";
    parts.forEach((p) => {
      const t = p.trim();
      if (t.indexOf("前桥") === 0) front = t.replace(/^前桥\s*/, "");
      if (t.indexOf("后桥") === 0) rear = t.replace(/^后桥\s*/, "");
    });
    last.axleOk = [axleOk(front), axleOk(rear)];
    setWheelStatus();
  }

  function setCode(wrapId, valId, stId, raw) {
    const n = Number(raw);
    const ok = !n;
    $(wrapId).className = ok ? "" : "bad";
    $(valId).className = ok ? "" : "bad";
    $(valId).textContent = Number.isFinite(n) ? String(Math.round(n)) : "—";
    $(stId).className = ok ? "ok" : "bad";
    $(stId).textContent = ok ? "正常" : "故障";
  }

  function onHubStatus(msg) {
    const d = (msg && msg.data) || [];
    if (d.length < 14) return;
    $("hzStatus").textContent = measureHz(hz.status);
    WHEELS.forEach((w, i) => {
      $("t" + w.id).textContent = fmt(d[i], 1) + "°C";
      $("i" + w.id).textContent = fmt(d[8 + i], 2) + " A";
    });
    $("tdFront").textContent = fmt(d[4], 1);
    $("tdRear").textContent = fmt(d[5], 1);
    $("vFront").textContent = fmt(d[6], 1);
    $("vRear").textContent = fmt(d[7], 1);
    setCode("fcFrontWrap", "fcFront", "fcFrontSt", d[12]);
    setCode("fcRearWrap", "fcRear", "fcRearSt", d[13]);
    if (Number(d[12])) last.axleOk[0] = false;
    if (Number(d[13])) last.axleOk[1] = false;
    setWheelStatus();
    $("lastUpdate").textContent = new Date().toLocaleTimeString();
  }

  function onPosition(msg) {
    const d = (msg && msg.data) || [];
    if (d.length < 4) return;
    for (let i = 0; i < 4; i++) {
      const p = Number(d[i]) || 0;
      if (last.prevPos[i] !== null && Math.abs(last.rpm[i]) < 0.3) {
        last.hubDeg[i] += ((p - last.prevPos[i]) / COUNTS_PER_REV) * 360;
      }
      last.prevPos[i] = p;
      last.pos[i] = p;
      $("p" + WHEELS[i].id).textContent = fmtInt(p);
    }
    refreshHub();
  }

  function onRpm(msg) {
    const d = (msg && msg.data) || [];
    if (d.length < 4) return;
    last.rpm = [d[0], d[1], d[2], d[3]].map(Number);
  }

  function onSteering(msg) {
    const d = (msg && msg.data) || [];
    if (d.length < 4) return;
    last.steer = [d[0], d[1], d[2], d[3]].map(Number);
    refreshHub();
  }

  function onCmd(msg) {
    const lin = (msg && msg.linear) || {};
    const ang = (msg && msg.angular) || {};
    $("cmdVx").textContent = fmt(lin.x != null ? lin.x : 0, 2);
    $("cmdVy").textContent = fmt(lin.y != null ? lin.y : 0, 2);
    $("cmdWz").textContent = fmt(ang.z != null ? ang.z : 0, 2);
  }

  function onSpeedScale(msg) {
    let v = msg && msg.data;
    if (v !== undefined && v !== null && typeof v === "object" && "data" in v) {
      v = v.data;
    }
    if (v === undefined || v === null || Number.isNaN(Number(v))) {
      return;
    }
    const n = Number(v);
    $("speedScale").textContent = (n * 100).toFixed(0) + "%";
    $("speedScaleBar").style.width = Math.max(0, Math.min(100, n * 100)) + "%";
  }

  function subscribeAll() {
    const latched = {
      durability: "transient_local",
      reliability: "reliable",
      history: "keep_last",
      depth: 1,
    };
    ros.subscribe("/robot_fault_name", "std_msgs/msg/String", (msg) =>
      parseSystem((msg && msg.data) || "")
    );
    ros.subscribe("/all_hub_status", "std_msgs/msg/Float64MultiArray", onHubStatus);
    ros.subscribe("/all_wheel_position", "std_msgs/msg/Float64MultiArray", onPosition);
    ros.subscribe("/all_hub_fault_name", "std_msgs/msg/String", onHubFaultName);
    ros.subscribe("/all_wheel_rpm", "std_msgs/msg/Float64MultiArray", onRpm);
    ros.subscribe("/all_steering_angles", "std_msgs/msg/Float64MultiArray", onSteering);
    ros.subscribe("/svtrobot_cmd", "geometry_msgs/msg/Twist", onCmd);
    // 默认 QoS + 锁存各订一次：兼容 rosbridge 对 transient_local 支持不全
    ros.subscribe("/teleop_speed_scale", "std_msgs/msg/Float32", onSpeedScale);
    ros.subscribe("/teleop_speed_scale", "std_msgs/msg/Float32", onSpeedScale, latched);
  }

  function connect() {
    const url = $("wsUrl").value.trim() || "ws://127.0.0.1:9090";
    localStorage.setItem("svtrobo_ws", url);
    ros.connect(url);
  }

  ros.onStatus = function (state) {
    setOnline(state);
    if (state === "open") {
      subscribeAll();
      startNodePoll();
    } else {
      stopNodePoll();
      setNodesIdle(state === "connecting" ? "连接中…" : "未连接");
    }
  };

  $("wsUrl").addEventListener("change", connect);
  $("wsUrl").addEventListener("keydown", (e) => {
    if (e.key === "Enter") {
      e.target.blur();
      connect();
    }
  });

  const saved = localStorage.getItem("svtrobo_ws");
  if (saved) $("wsUrl").value = saved;
  const q = new URLSearchParams(location.search).get("ws");
  if (q) $("wsUrl").value = q;

  buildWheels();
  requestAnimationFrame(animate);
  tickClock();
  setInterval(tickClock, 1000);
  setTimeout(connect, 250);
})();
