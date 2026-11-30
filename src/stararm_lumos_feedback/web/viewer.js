import * as THREE from "./vendor/three.module.min.js";

// Coordinates are URDF metres/radians, with Z up. Solid approximations are
// explicitly schematic; actual URDF visuals, when available, replace them.
const V = (a = [0, 0, 0]) => new THREE.Vector3(...a);
const finiteSix = q => Array.isArray(q) && q.length === 6 && q.every(Number.isFinite);
const metal = color => new THREE.MeshStandardMaterial({ color, metalness: .58, roughness: .34 });
const Y = V([0, 1, 0]);
const clockMs = () => typeof performance !== "undefined" ? performance.now() : Date.now();


// Display only. Magnitude selects heat; the signed reading stays visible.
// Missing or stale telemetry never becomes a zero-torque measurement.
export function torqueVisual(value, fresh = false, scale = 5) {
  if (!fresh || !Number.isFinite(value)) return {value: null, ratio: 0, color: "#92a29e", level: null};
  const ratio = Math.min(1, Math.abs(value) / (Number.isFinite(scale) && scale > 0 ? scale : 5));
  const colors = [[57, 120, 246], [214, 155, 53], [220, 77, 77]];
  const segment = ratio < .5 ? 0 : 1, amount = segment === 0 ? ratio * 2 : (ratio - .5) * 2;
  const color = "#" + colors[segment].map((channel, i) => Math.round(channel + (colors[segment + 1][i] - channel) * amount).toString(16).padStart(2, "0")).join("");
  return {value, ratio, color, level: ratio < .5 ? "low" : ratio < .8 ? "medium" : "high"};
}

export function labelColumns(width, height, labelWidth, labelHeight) {
  const positions = [];
  for (const indices of [[0, 1, 2], [3, 4, 5, 6]]) {
    const left = indices[0] === 0, minimum = Math.min(68, Math.max(8, height - labelHeight - 12));
    const maximum = Math.max(minimum, height - 36 - labelHeight);
    const gap = Math.min(labelHeight + 10, (maximum - minimum) / (indices.length - 1));
    const start = minimum + (maximum - minimum - gap * (indices.length - 1)) / 2;
    indices.forEach((index, row) => { positions[index] = {x: left ? 14 : width - labelWidth - 14, y: start + row * gap, left}; });
  }
  return positions;
}


// Clip a homogeneous line before perspective division. A visible floor grid
// must not disappear merely because one endpoint lies behind the camera.
export function clipProjectedLine(start, end, width, height) {
  if (![start, end].every(value => Array.isArray(value) && value.length === 4 && value.every(Number.isFinite))) return null;
  let lower = 0, upper = 1;
  for (let axis = 0; axis < 3; axis++) for (const sign of [-1, 1]) {
    const a = start[3] + sign * start[axis], b = end[3] + sign * end[axis];
    if (a < 0 && b < 0) return null;
    if ((a < 0) !== (b < 0)) {
      const crossing = a / (a - b);
      if (a < 0) lower = Math.max(lower, crossing);
      else upper = Math.min(upper, crossing);
      if (lower > upper) return null;
    }
  }
  const project = amount => {
    const value = start.map((entry, index) => entry + (end[index] - entry) * amount);
    return value[3] > 1e-9 ? [(value[0] / value[3] + 1) * width / 2, (1 - value[1] / value[3]) * height / 2] : null;
  };
  const a = project(lower), b = project(upper);
  return a && b ? [a, b] : null;
}

const viewerCopy = {
  zh: {metric:"力矩",measured:"实测力矩",residual:"剩余力矩",filtered:"剩余力矩（滤后）",metricLabel:"力矩显示",modelUnavailable:"模型补偿不可用",gripperMotor:"夹爪电机（不做六轴补偿）",scale:"颜色量程",axes:"坐标轴",labels:"标注",orbit:"拖动旋转 · 滚轮缩放",magnitude:"扭矩绝对值",waiting:"等待关节数据",stale:"非实时数据",missing:"无数据",low:"低",medium:"中",high:"高",names:["底座回转","肩部","肘部","前臂旋转","腕部俯仰","腕部旋转","夹爪"]},
  en: {metric:"Torque",measured:"Measured torque",residual:"Residual torque",filtered:"Residual torque (filtered)",metricLabel:"Torque display",modelUnavailable:"Model compensation unavailable",gripperMotor:"Gripper motor (no arm compensation)",scale:"Color scale",axes:"Axes",labels:"Labels",orbit:"Drag to orbit · Scroll to zoom",magnitude:"Torque magnitude",waiting:"Waiting for joint data",stale:"Not live data",missing:"No data",low:"Low",medium:"Medium",high:"High",names:["Base","Shoulder","Elbow","Forearm","Wrist pitch","Wrist roll","Gripper"]},
};

// Presentation only. Interpolate between received measurements with one poll
// of delay; never predict a future motor position or wrap a bounded joint.
export class PoseTimeline {
  constructor(delayMs = 200, maxGapMs = 700) {
    this.delayMs = delayMs;
    this.maxGapMs = maxGapMs;
    this.samples = [];
  }

  clear() { this.samples.length = 0; }

  push(q, opening, time) {
    const previous = this.samples.at(-1);
    if (!finiteSix(q) || !Number.isFinite(opening) || !Number.isFinite(time) ||
        previous && time <= previous.time) return false;
    if (previous && time - previous.time > this.maxGapMs) this.clear();
    this.samples.push({ q: [...q], opening, time });
    // Enough history for a delayed frame, without retaining session telemetry.
    while (this.samples.length > 6) this.samples.shift();
    return true;
  }

  sample(now) {
    if (!this.samples.length) return null;
    const time = now - this.delayMs, last = this.samples.at(-1);
    let left = this.samples[0];
    if (time <= left.time) return { q: [...left.q], opening: left.opening };
    for (const right of this.samples.slice(1)) {
      if (time <= right.time) {
        const amount = Math.max(0, Math.min(1, (time - left.time) / (right.time - left.time)));
        return {
          q: left.q.map((value, index) => value + (right.q[index] - value) * amount),
          opening: left.opening + (right.opening - left.opening) * amount,
        };
      }
      left = right;
    }
    return { q: [...last.q], opening: last.opening };
  }

  pending(now) {
    if (this.samples.length < 2) return false;
    const time = now - this.delayMs, pose = this.sample(now);
    return this.samples.some(sample => sample.time > time &&
      (sample.opening !== pose.opening || sample.q.some((value, index) => value !== pose.q[index])));
  }
}

function origin(object, value = {}) {
  object.position.copy(V(value.xyz));
  const [r = 0, p = 0, y = 0] = value.rpy ?? [];
  object.quaternion.setFromEuler(new THREE.Euler(r, p, y, "ZYX"));
}

function cylinderBetween(parent, start, end, radius, material) {
  const delta = end.clone().sub(start), length = delta.length();
  if (length < .002) return null;
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 24), material);
  mesh.position.copy(start).add(end).multiplyScalar(.5);
  mesh.quaternion.setFromUnitVectors(Y, delta.normalize());
  mesh.castShadow = mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function box(parent, size, at, material) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(...size), material);
  mesh.position.copy(V(at));
  mesh.castShadow = mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

function stlGeometry(buffer) {
  const view = new DataView(buffer);
  const count = buffer.byteLength >= 84 ? view.getUint32(80, true) : 0;
  let vertices;
  if (count > 0 && 84 + count * 50 <= buffer.byteLength) {
    if (count > 600000) throw new Error("Mesh triangle limit exceeded");
    vertices = new Float32Array(count * 9);
    for (let i = 0; i < count; i++) {
      const start = 84 + i * 50 + 12;
      for (let j = 0; j < 9; j++) vertices[i * 9 + j] = view.getFloat32(start + j * 4, true);
    }
  } else {
    const text = new TextDecoder().decode(buffer), values = [];
    const pattern = /vertex\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)/g;
    for (const match of text.matchAll(pattern)) {
      values.push(Number(match[1]), Number(match[2]), Number(match[3]));
      if (values.length > 600000 * 9) throw new Error("Mesh triangle limit exceeded");
    }
    if (!values.length || values.length % 9) throw new Error("Invalid STL mesh");
    vertices = new Float32Array(values);
  }
  if (!vertices.every(Number.isFinite)) throw new Error("Non-finite mesh coordinates");
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(vertices, 3));
  geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  return geometry;
}

export class LumosViewer {
  constructor(canvas, model) {
    if (!canvas || !model || !Array.isArray(model.joints)) throw new Error("Viewer model/canvas missing");
    this.canvas = canvas;
    this.model = model;
    this.links = new Map();
    this.joints = new Map();
    this.labels = [];
    this.heatMeshes = [];
    this.axisHelpers = [];
    this.heatScale = 5;
    this.torqueMetric = "measured";
    this.showAnnotations = true;
    this.cpuLabels = [];
    this.cpuGeometryCache = new WeakMap();
    this.cpuObjectFaces = new WeakMap();
    this.cpuMaterialColors = new WeakMap();
    this.controlsBound = new WeakSet();
    this.meshLoaded = 0;
    this.meshFailed = 0;
    this.meshErrors = [];
    this.realMeshModel = model.geometry_source === "urdf_meshes";
    this.meshExpected = (model.links ?? []).reduce((total, link) => total + (link.visuals ?? []).filter(visual => visual.geometry?.type === "mesh").length, 0);
    this.interacted = false;
    this.poseTimeline = new PoseTimeline();
    this.poseLive = false;
    this.azimuth = Math.atan2(-.98, .82);
    this.elevation = .303;
    this.target = new THREE.Vector3(0, 0, .3);
    this.distance = 1.4;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xfafbfc);
    this.camera = new THREE.PerspectiveCamera(38, 1, .005, 50);
    this.camera.up.set(0, 0, 1);
    this.robot = new THREE.Group();
    this.scene.add(this.robot);
    this.materials = {
      teal: metal(0x376bd3), dark: metal(0x293849), silver: metal(0xbdcbd1),
      black: metal(0x182534), accent: metal(0x6c9df4), pad: metal(0x536274),
    };
    this.available = false;
    try {
      this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false, powerPreference: "high-performance" });
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.75));
      this.renderer.outputColorSpace = THREE.SRGBColorSpace;
      this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
      this.renderer.toneMappingExposure = 1.35;
      this.renderer.shadowMap.enabled = true;
      this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      this.available = true;
    } catch (error) {
      this.error = error;
      this.renderer = null;
    }
    canvas.addEventListener("webglcontextlost", event => {
      event.preventDefault();
      this.useSoftwareRenderer("context_lost");
    });
    if (!this.renderer) this.useSoftwareRenderer("webgl_unavailable");
    this.buildEnvironment();
    this.buildRobot();
    this.buildAnnotations();
    this.update(finiteSix(model.preview_q) ? model.preview_q : [.25, 1.05, -1.65, .6, 0, 0], .6);
    this.fit();
    this.controls();
    this.resize();
    if (typeof ResizeObserver !== "undefined") {
      this.observer = new ResizeObserver(() => this.resize());
      this.observer.observe(this.canvas);
    }
    this.initialized = true;
    this.canvas.dataset.viewer = this.available ? "three" : "cpu";
    this.ready = Promise.all(this.loading).then(() => {
      this.meshReady = true;
      this.updateTargetPose();
      if (!this.interacted) this.fit();
      this.render();
      this.notifyStatus();
      return this;
    });
  }

  get geometrySource() {
    if (this.realMeshModel) {
      if (this.meshFailed) return this.meshLoaded ? "incomplete_meshes" : "mesh_error";
      if (!this.meshExpected) return "mesh_error";
      return this.meshLoaded === this.meshExpected ? "urdf_meshes" : "loading_meshes";
    }
    if (!this.meshLoaded) return "urdf_schematic";
    return this.meshFailed ? "mixed" : "urdf_meshes";
  }

  notifyStatus() {
    this.canvas.dispatchEvent(new CustomEvent("lumos-viewer-status", { detail: {
      webgl_available: this.available, geometry_source: this.geometrySource,
      renderer: this.available ? "webgl" : "cpu", fallback_reason: this.fallbackReason ?? null,
      mesh_loaded_count: this.meshLoaded, mesh_failed_count: this.meshFailed,
      mesh_expected_count: this.meshExpected, mesh_errors: this.meshErrors,
    } }));
  }

  buildEnvironment() {
    this.scene.add(new THREE.HemisphereLight(0xf2f7ff, 0x687586, 2.8));
    const key = new THREE.DirectionalLight(0xffffff, 3.4);
    key.position.set(1.4, -1.3, 2.4);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    Object.assign(key.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1, near: .1, far: 6 });
    key.shadow.bias = -.0003;
    this.scene.add(key);
    const rim = new THREE.DirectionalLight(0xb5cfff, 1.5);
    rim.position.set(-1.5, 1.5, 1);
    this.scene.add(rim);
    // Match the reference view: receive shadows without an opaque grey plate.
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(4, 4), new THREE.ShadowMaterial({
      opacity: .12, depthWrite: false, polygonOffset: true,
      polygonOffsetFactor: 1, polygonOffsetUnits: 1,
    }));
    floor.position.z = -.045;
    floor.receiveShadow = true;
    this.scene.add(floor);
    const grid = new THREE.GridHelper(2, 40, 0xd4deed, 0xe9eef5);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -.044;
    // Unlit grid colors must stay visible under the mesh exposure/tone mapper.
    grid.material.toneMapped = false;
    grid.material.depthWrite = false;
    this.scene.add(grid);
    const axes = new THREE.AxesHelper(.1);
    axes.position.set(.11, -.11, -.042);
    axes.visible = false;
    this.axisHelpers.push(axes);
    this.scene.add(axes);
  }

  buildRobot() {
    this.loading = [];
    const sourceLinks = this.model.links ?? [];
    const names = new Set(sourceLinks.map(link => link.name));
    for (const joint of this.model.joints) { names.add(joint.parent); names.add(joint.child); }
    for (const name of names) this.links.set(name, new THREE.Group());
    const order = this.model.joint_order ?? this.model.joints.filter(j => j.type !== "fixed").slice(0, 6).map(j => j.name);
    this.order = order;
    for (const joint of this.model.joints) {
      const parent = this.links.get(joint.parent), child = this.links.get(joint.child);
      if (!parent || !child || parent === child) continue;
      const base = new THREE.Group(), motion = new THREE.Group();
      origin(base, joint.origin);
      base.add(motion);
      motion.add(child);
      parent.add(base);
      const axis = V(joint.axis ?? [0, 0, 1]);
      if (!axis.lengthSq()) axis.set(0, 0, 1);
      axis.normalize();
      this.joints.set(joint.name, { ...joint, base, motion, axis });
      const index = order.indexOf(joint.name);
      if (index >= 0) {
        if (!this.realMeshModel) {
          const motor = new THREE.Mesh(new THREE.CylinderGeometry(.043 - index * .003, .043 - index * .003, .046, 32), this.materials.dark);
          motor.quaternion.setFromUnitVectors(Y, axis);
          motor.castShadow = true;
          child.add(motor);
          const cap = new THREE.Mesh(new THREE.CylinderGeometry(.035 - index * .0025, .035 - index * .0025, .05, 32), this.materials.silver);
          cap.quaternion.copy(motor.quaternion);
          child.add(cap);
          const ring = new THREE.Mesh(new THREE.TorusGeometry(.036 - index * .0025, .0032, 8, 40), this.materials.teal);
          ring.quaternion.setFromUnitVectors(V([0, 0, 1]), axis);
          ring.position.copy(axis).multiplyScalar(.027);
          child.add(ring);
        }
        this.addLabel(base, `J${index + 1}`, [0, 0, 0], index);
        const helper = new THREE.AxesHelper(.055);
        helper.visible = false;
        helper.userData.presentationOnly = true;
        base.add(helper);
        this.axisHelpers.push(helper);
      }
    }
    const rootName = this.model.root ?? sourceLinks[0]?.name ?? [...names][0];
    const root = this.links.get(rootName);
    if (root) this.robot.add(root);
    for (const [name, group] of this.links) {
      const schematic = this.realMeshModel ? null : new THREE.Group();
      if (schematic) group.add(schematic);
      const children = this.model.joints.filter(j => j.parent === name);
      for (const child of schematic ? children : []) {
        const endpoint = V(child.origin?.xyz);
        const length = endpoint.length();
        if (length < .008) continue;
        const radius = Math.min(.035, Math.max(.018, length * .09));
        cylinderBetween(schematic, V(), endpoint, radius, this.materials.teal);
        cylinderBetween(schematic, endpoint.clone().multiplyScalar(.15), endpoint.clone().multiplyScalar(.85), radius * 1.06, this.materials.silver);
        cylinderBetween(schematic, endpoint.clone().multiplyScalar(.22), endpoint.clone().multiplyScalar(.78), radius * 1.08, this.materials.teal);
      }
      if (schematic && name === rootName) {
        cylinderBetween(schematic, V([0, 0, -.04]), V([0, 0, .01]), .085, this.materials.dark);
        cylinderBetween(schematic, V([0, 0, -.012]), V([0, 0, .012]), .07, this.materials.silver);
      }
      const link = sourceLinks.find(link => link.name === name);
      const visuals = link?.visuals ?? [];
      if (visuals.length) {
        const jobs = visuals.map(visual => this.addVisual(group, visual, name));
        const loaded = Promise.all(jobs).then(results => {
          if (schematic && results.every(Boolean)) schematic.visible = false;
        });
        this.loading.push(loaded);
      }
    }
    const final = this.joints.get(order[5]);
    this.toolParent = final ? this.links.get(final.child) : root;
    if (this.realMeshModel) {
      if (this.toolParent) this.addLabel(this.toolParent, "J7", [.085, 0, .015], 6);
    } else this.buildGripper();
  }

  async addVisual(parent, visual, name) {
    const geometry = visual.geometry ?? {}, holder = new THREE.Group();
    origin(holder, visual.origin);
    let material = /base/i.test(name) ? this.materials.dark : this.materials.silver;
    const rgba = visual.color;
    if (Array.isArray(rgba) && rgba.length >= 3 && rgba.every(Number.isFinite)) {
      const channels = rgba.map(value => Math.max(0, Math.min(1, value)));
      material = metal(new THREE.Color().setRGB(channels[0], channels[1], channels[2], THREE.SRGBColorSpace));
      material.opacity = channels[3] ?? 1;
      material.transparent = material.opacity < 1;
      material.depthWrite = !material.transparent;
    }
    try {
      let shape;
      if (geometry.type === "mesh") {
        const url = new URL(geometry.url, window.location.href);
        if (url.origin !== window.location.origin) throw new Error("Mesh URL must be local");
        const response = await fetch(url);
        if (!response.ok) throw new Error("Mesh unavailable");
        shape = stlGeometry(await response.arrayBuffer());
        holder.scale.copy(V(geometry.scale ?? [1, 1, 1]));
        if (![holder.scale.x, holder.scale.y, holder.scale.z].every(value => Number.isFinite(value) && value > 0)) throw new Error("Invalid mesh scale");
        if (shape.boundingBox.getSize(V()).multiply(holder.scale).length() > 5) throw new Error("Mesh metre scale inconsistent");
        shape.userData.importedMesh = true;
        this.meshLoaded++;
      } else if (geometry.type === "box") {
        shape = new THREE.BoxGeometry(...geometry.size);
      } else if (geometry.type === "sphere") {
        shape = new THREE.SphereGeometry(geometry.radius, 24, 16);
      } else if (geometry.type === "cylinder") {
        shape = new THREE.CylinderGeometry(geometry.radius, geometry.radius, geometry.length, 32);
        shape.rotateX(Math.PI / 2); // URDF cylinders have their axis along local Z.
        shape.userData.cpuPreserveGeometry = true;
      } else return false;
      const mesh = new THREE.Mesh(shape, material.clone());
      const index = this.axisForLink(name);
      this.heatMeshes.push({mesh, index, baseColor:mesh.material.color.clone()});
      if (this.heatValues) this.applyHeat();
      mesh.castShadow = mesh.receiveShadow = true;
      holder.add(mesh);
      parent.add(holder);
      this.render();
      this.notifyStatus();
      return true;
    } catch (error) {
      this.meshFailed++;
      this.meshErrors.push({ link: name, reason: error.message || "Mesh unavailable" });
      this.notifyStatus();
      return false;
    }
  }

  buildGripper() {
    if (!this.toolParent) return;
    const group = new THREE.Group();
    this.toolParent.add(group);
    this.tool = group;
    const tip = Number.isFinite(this.model.tip_offset_m) ? this.model.tip_offset_m : .17334;
    // TypeLJ's TCP is along link6 +X; finger opening is along local Y.
    cylinderBetween(group, V(), V([.042, 0, 0]), .028, this.materials.silver);
    box(group, [.074, .059, .045], [.069, 0, 0], this.materials.teal);
    box(group, [.017, .105, .03], [.108, 0, 0], this.materials.dark);
    this.fingers = [-1, 1].map(sign => {
      const finger = new THREE.Group();
      const length = Math.max(.025, tip - .112);
      box(finger, [length, .01, .019], [.112 + length / 2, 0, 0], this.materials.silver);
      box(finger, [.014, .011, .021], [tip - .008, 0, 0], this.materials.pad);
      box(finger, [.023, .023, .026], [.113, 0, 0], this.materials.black);
      group.add(finger);
      return { sign, group: finger };
    });
    const tcp = new THREE.Mesh(new THREE.SphereGeometry(.004, 12, 8), new THREE.MeshBasicMaterial({ color: 0xf7cc76 }));
    tcp.position.x = tip;
    group.add(tcp);
    this.addLabel(group, "J7", [.085, 0, .015], 6);
  }

  addLabel(parent, text, position, index) {
    // Both renderers project these exact URDF joint anchors.
    this.cpuLabels.push({ parent, text, position: V(position), index });
  }

  axisForLink(name) {
    const index = this.order.findIndex(jointName => this.joints.get(jointName)?.child === name);
    if (index >= 0) return index;
    if ((this.model.gripper_joints ?? []).some(mapping => this.joints.get(mapping.name)?.child === name)) return 6;
    return -1;
  }

  buildAnnotations() {
    if (typeof document === "undefined" || !document.getElementById) return;
    this.annotationLayer = document.getElementById("poseLabels");
    this.annotationLines = document.getElementById("poseLines");
    if (!this.annotationLayer || !this.annotationLines) return;
    this.annotationLayer.replaceChildren(); this.annotationLines.replaceChildren();
    this.annotationElements = this.cpuLabels.map(anchor => {
      const label = document.createElement("div");
      label.className = "pose-force-label unavailable";
      const text = document.createElement("span"), axis = document.createElement("span"), level = document.createElement("small");
      axis.className = "pose-force-axis"; axis.textContent = anchor.text; text.append(axis, level);
      const reading = document.createElement("span"), value = document.createElement("b"), unit = document.createElement("em");
      value.textContent = "—"; unit.textContent = "Nm"; reading.append(value, unit); label.append(text, reading);
      const line = document.createElementNS("http://www.w3.org/2000/svg", "path");
      this.annotationLayer.append(label); this.annotationLines.append(line);
      return {anchor, label, level, value, line};
    });
    const scale = document.getElementById("poseHeatScale");
    scale?.addEventListener("change", () => {
      this.heatScale = Number(scale.value);
      this.updateHeat(this.torqueData, this.poseLive, this.language); this.render();
    });
    document.getElementById("poseTorqueMetric")?.addEventListener("change", event => {
      this.torqueMetric = ["residual", "filtered"].includes(event.target.value) ? event.target.value : "measured";
      this.updateHeat(this.torqueData, this.poseLive, this.language); this.render();
    });
    document.getElementById("poseAxes")?.addEventListener("change", event => {
      this.axisHelpers.forEach(helper => { helper.visible = event.target.checked; }); this.render();
    });
    document.getElementById("poseAnnotations")?.addEventListener("change", event => {
      this.showAnnotations = event.target.checked; this.positionAnnotations(); this.render();
    });
  }

  updateHeat(data = {}, fresh, language) {
    this.torqueData = Object.fromEntries(["measuredNm", "currentMeasuredNm", "residualNm", "filteredResidualNm"].map(key =>
      [key, Array.isArray(data[key]) ? data[key].slice(0, 7) : null]));
    this.torqueData.modelValid = data.modelValid === true;
    this.language = language === "en" ? "en" : "zh";
    const copy = viewerCopy[this.language];
    const compensated = this.torqueMetric !== "measured";
    const values = this.torqueData[{measured:"measuredNm",residual:"residualNm",filtered:"filteredResidualNm"}[this.torqueMetric]];
    const available = fresh && (!compensated || this.torqueData.modelValid);
    this.heatValues = Array.from({length:7}, (_, index) => {
      // J7 has no arm dynamics subtraction. Its raw motor reading remains
      // independent when the arm model is unavailable; never invent a filter.
      if (index === 6 && this.torqueMetric === "residual") {
        return torqueVisual((this.torqueData.currentMeasuredNm ?? this.torqueData.measuredNm)?.[6], fresh, this.heatScale);
      }
      return torqueVisual(values?.[index], available, this.heatScale);
    });
    this.applyHeat();
    if (typeof document !== "undefined" && document.querySelectorAll) {
      for (const element of document.querySelectorAll("[data-viewer-i18n]")) element.textContent = copy[element.dataset.viewerI18n] ?? "";
      const maximum = document.getElementById("poseScaleMax"), status = document.getElementById("poseTorqueStatus");
      if (maximum) maximum.textContent = `${this.heatScale} Nm`;
      if (status) status.textContent = !fresh ? values ? copy.stale : copy.waiting :
        !available ? copy.modelUnavailable : !this.heatValues.some(value => value.value !== null) ? copy.missing : `Lumos ${copy[this.torqueMetric]} · Nm`;
      const metric = document.getElementById("poseTorqueMetric");
      if (metric) { metric.value = this.torqueMetric; metric.setAttribute("aria-label", copy.metricLabel); }
      const scale = document.getElementById("poseHeatScale");
      if (scale) scale.setAttribute("aria-label", copy.scale);
    }
    for (const item of this.annotationElements ?? []) {
      const visual = this.heatValues[item.anchor.index], available = visual.value !== null;
      item.label.style.setProperty("--heat", visual.color); item.line.style.setProperty("--heat", visual.color);
      item.value.textContent = available ? visual.value.toFixed(2) : "—";
      item.level.textContent = available ? copy[visual.level] : fresh ? copy.missing : copy.stale;
      item.label.classList.toggle("unavailable", !available);
      const name = compensated && item.anchor.index === 6 ? copy.gripperMotor : copy.names[item.anchor.index];
      item.label.setAttribute("title", name);
      item.label.setAttribute("aria-label", `${item.anchor.text} ${name} · ${copy[this.torqueMetric]} · ${available ? visual.value.toFixed(2) + " Nm" : fresh ? copy.missing : copy.stale}`);
    }
  }

  applyHeat() {
    for (const {mesh, index, baseColor} of this.heatMeshes) {
      const visual = this.heatValues?.[index];
      mesh.material.color.copy(baseColor);
      if (visual?.value !== null && visual?.value !== undefined) {
        mesh.material.color.lerp(new THREE.Color(visual.color), .15 + visual.ratio * .35);
        mesh.material.emissive?.set(visual.color); mesh.material.emissiveIntensity = .1;
      } else {
        mesh.material.emissive?.set(0x000000); mesh.material.emissiveIntensity = 0;
      }
      this.cpuMaterialColors.delete(mesh.material);
    }
  }

  positionAnnotations() {
    if (!this.annotationLayer || !this.annotationLines) return;
    this.annotationLayer.hidden = this.annotationLines.hidden = !this.showAnnotations;
    if (!this.showAnnotations) return;
    const width = this.canvas.clientWidth || this.canvas.width, height = this.canvas.clientHeight || this.canvas.height;
    const first = this.annotationElements[0]?.label;
    const labelWidth = first?.offsetWidth || 105, labelHeight = first?.offsetHeight || 43;
    const positions = labelColumns(width, height, labelWidth, labelHeight);
    this.robot.updateMatrixWorld(true);
    for (const item of this.annotationElements) {
      const position = positions[item.anchor.index];
      item.label.style.transform = `translate(${position.x}px,${position.y}px)`;
      const projected = item.anchor.parent.localToWorld(item.anchor.position.clone()).project(this.camera);
      const visible = Math.abs(projected.x) <= 1 && Math.abs(projected.y) <= 1 && Math.abs(projected.z) <= 1;
      const pointX = (projected.x + 1) * width / 2, pointY = (1 - projected.y) * height / 2;
      const startX = position.left ? position.x + labelWidth : position.x, startY = position.y + labelHeight / 2;
      item.line.setAttribute("d", `M ${startX} ${startY} L ${startX + (position.left ? 12 : -12)} ${startY} L ${pointX.toFixed(1)} ${pointY.toFixed(1)}`);
      item.line.style.opacity = visible ? ".3" : "0";
    }
  }

  // Target coordinates are already URDF radians, just like q. Reuse the exact
  // loaded visual geometry with an independent transform tree and no labels.
  buildTargetRobot() {
    if (this.targetRobot || !this.meshReady) return;
    const material = new THREE.MeshBasicMaterial({
      color: 0x38d8ee, opacity: .32, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1,
    });
    const clones = new Map();
    const copy = source => {
      if (source.isSprite || source.userData.presentationOnly) return null;
      const object = source.clone(false);
      clones.set(source, object);
      if (object.isMesh) {
        object.material = material;
        object.castShadow = object.receiveShadow = false;
        object.renderOrder = 1;
      }
      for (const child of source.children) {
        const cloned = copy(child);
        if (cloned) object.add(cloned);
      }
      return object;
    };
    this.targetRobot = copy(this.robot);
    this.targetRobot.name = "calibrated-target";
    this.targetRobot.visible = false;
    this.targetJoints = new Map([...this.joints].map(([name, joint]) => [
      name, { ...joint, motion: clones.get(joint.motion) },
    ]));
    this.targetFingers = this.fingers?.map(finger => ({ ...finger, group: clones.get(finger.group) }));
    this.scene.add(this.targetRobot);
  }

  applyPose(joints, fingers, q, fraction) {
    this.order.forEach((name, index) => {
      const joint = joints.get(name);
      if (!joint) return;
      if (joint.type === "prismatic") joint.motion.position.copy(joint.axis).multiplyScalar(q[index]);
      else joint.motion.quaternion.setFromAxisAngle(joint.axis, q[index]);
    });
    const width = Number.isFinite(this.model.gripper_width_m) ? this.model.gripper_width_m : .08;
    fingers?.forEach(finger => { finger.group.position.y = finger.sign * (fraction * width / 2 + .005); });
    for (const mapping of this.model.gripper_joints ?? []) {
      const joint = joints.get(mapping.name);
      if (!joint || !Number.isFinite(mapping.closed) || !Number.isFinite(mapping.open)) continue;
      const position = mapping.closed + (mapping.open - mapping.closed) * fraction;
      if (joint.type === "prismatic") joint.motion.position.copy(joint.axis).multiplyScalar(position);
      else joint.motion.quaternion.setFromAxisAngle(joint.axis, position);
    }
  }

  updateTargetPose() {
    if (this.lastTargetQ) this.buildTargetRobot();
    if (!this.targetRobot) return;
    this.targetRobot.visible = Boolean(this.lastTargetQ);
    if (this.lastTargetQ) this.applyPose(this.targetJoints, this.targetFingers, this.lastTargetQ, this.lastOpening);
    this.targetRobot.updateMatrixWorld(true);
  }

  update(q, opening, targetUrdfRad6 = null, presentation = {}) {
    if (!finiteSix(q)) q = finiteSix(this.model.preview_q) ? this.model.preview_q : [0, 0, 0, 0, 0, 0];
    const fraction = Number.isFinite(opening) ? Math.max(0, Math.min(1, opening)) : .6;
    const target = finiteSix(targetUrdfRad6) ? targetUrdfRad6 : null;
    const targetUnchanged = target === null ? !this.lastTargetQ : this.lastTargetQ && target.every((value, i) => value === this.lastTargetQ[i]);
    const poseUnchanged = this.lastQ && q.every((value, i) => value === this.lastQ[i]) && fraction === this.lastOpening;
    const live = presentation.live === true;
    const heatSignature = JSON.stringify([live, presentation.measuredNm, presentation.currentMeasuredNm, presentation.residualNm, presentation.filteredResidualNm, presentation.modelValid, presentation.language, this.heatScale, this.torqueMetric]);
    const heatChanged = heatSignature !== this.heatSignature;
    if (heatChanged) {
      this.heatSignature = heatSignature;
      this.updateHeat(presentation, live, presentation.language);
    }
    const wasLive = this.poseLive;
    this.poseLive = live;
    if (live) this.poseTimeline.push(q, fraction, presentation.sampleTime ?? clockMs());
    else this.poseTimeline.clear();
    if (poseUnchanged && targetUnchanged && live === wasLive && !this.poseTimeline.pending(clockMs())) { if (heatChanged) this.render(); return; }
    this.lastQ = [...q];
    this.lastTargetQ = target ? [...target] : null;
    this.lastOpening = fraction;
    // References and stale/last poses must stay exact. The first live sample
    // also snaps directly, so a reference is never animated as a measurement.
    if (!live || !wasLive) this.applyPose(this.joints, this.fingers, q, fraction);
    this.updateTargetPose();
    this.robot.updateMatrixWorld(true);
    this.render();
  }

  fit() {
    this.robot.updateMatrixWorld(true);
    const bounds = new THREE.Box3().setFromObject(this.robot);
    if (this.targetRobot?.visible) bounds.union(new THREE.Box3().setFromObject(this.targetRobot));
    if (bounds.isEmpty()) { this.target.set(0, 0, .25); this.fitDistance = 1.3; }
    else {
      bounds.getCenter(this.target);
      const span = Math.max(bounds.getSize(V()).length(), .45);
      this.fitDistance = Math.max(.8, span / (2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2))) * 1.25);
    }
    this.distance = this.fitDistance;
    this.cameraPosition();
  }

  cameraPosition() {
    const horizontal = this.distance * Math.cos(this.elevation);
    this.camera.position.set(
      this.target.x + horizontal * Math.cos(this.azimuth),
      this.target.y + horizontal * Math.sin(this.azimuth),
      this.target.z + this.distance * Math.sin(this.elevation),
    );
    this.camera.lookAt(this.target);
    this.camera.updateMatrixWorld();
  }

  reset() {
    this.interacted = false;
    this.azimuth = Math.atan2(-.98, .82); this.elevation = .303;
    this.fit(); this.render();
  }

  controls() {
    if (this.controlsBound.has(this.canvas)) return;
    this.controlsBound.add(this.canvas);
    this.canvas.style.touchAction = "none";
    let drag = null;
    this.canvas.addEventListener("pointerdown", event => {
      drag = { x: event.clientX, y: event.clientY, id: event.pointerId };
      this.canvas.setPointerCapture?.(event.pointerId);
    });
    this.canvas.addEventListener("pointermove", event => {
      if (!drag || drag.id !== event.pointerId) return;
      this.interacted = true;
      this.azimuth -= (event.clientX - drag.x) * .008;
      this.elevation = Math.max(.06, Math.min(1.42, this.elevation + (event.clientY - drag.y) * .006));
      drag.x = event.clientX; drag.y = event.clientY;
      this.cameraPosition(); this.render();
    });
    const release = () => { drag = null; };
    this.canvas.addEventListener("pointerup", release);
    this.canvas.addEventListener("pointercancel", release);
    this.canvas.addEventListener("wheel", event => {
      event.preventDefault(); this.interacted = true;
      this.distance = Math.max(.25, Math.min((this.fitDistance || 1.4) * 4, this.distance * Math.exp(event.deltaY * .001)));
      this.cameraPosition(); this.render();
    }, { passive: false });
    this.canvas.addEventListener("dblclick", () => this.reset());
  }

  resize() {
    const width = Math.max(1, this.canvas.clientWidth || this.canvas.width || 900);
    const height = Math.max(1, this.canvas.clientHeight || Math.round(width * .6));
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    if (this.renderer) this.renderer.setSize(width, height, false);
    else {
      const ratio = Math.min(window.devicePixelRatio || 1, 1.5);
      const pixelsX = Math.round(width * ratio), pixelsY = Math.round(height * ratio);
      if (this.canvas.width !== pixelsX) this.canvas.width = pixelsX;
      if (this.canvas.height !== pixelsY) this.canvas.height = pixelsY;
    }
    this.render();
  }

  render() {
    if (!this.camera || !this.robot || this.framePending) return;
    this.framePending = true;
    const draw = frameTime => {
      this.framePending = false;
      const now = Number.isFinite(frameTime) ? frameTime : clockMs();
      // Exact STL surfaces are expensive in the software fallback. Keep its
      // work bounded instead of filling the main thread with 60 CPU frames.
      if (typeof requestAnimationFrame === "function" && !this.renderer && this.poseLive && now < (this.nextCpuFrameAt ?? 0) && this.poseTimeline.pending(now)) {
        this.render();
        return;
      }
      const started = clockMs();
      if (this.poseLive) {
        const pose = this.poseTimeline.sample(now);
        if (pose) this.applyPose(this.joints, this.fingers, pose.q, pose.opening);
      }
      this.cameraPosition();
      if (this.renderer) {
        try { this.renderer.render(this.scene, this.camera); }
        catch (error) {
          this.error = error;
          this.useSoftwareRenderer("webgl_render_failed");
          this.renderFallback();
        }
      } else this.renderFallback();
      this.positionAnnotations();
      if (!this.renderer) this.nextCpuFrameAt = now + Math.max(1000 / 24, (clockMs() - started) * 1.4);
      // Independent from the hardware loop. Stop once the last received pose
      // is reached; a missing packet can never generate continuing motion.
      if (typeof requestAnimationFrame === "function" && this.poseLive && this.poseTimeline.pending(now)) this.render();
    };
    if (typeof requestAnimationFrame === "function") requestAnimationFrame(draw);
    else draw();
  }

  useSoftwareRenderer(reason = "requested") {
    if (this.cpuContext) return;
    const previousRenderer = this.renderer;
    this.renderer = null;
    this.available = false;
    this.fallbackReason = reason;
    try { previousRenderer?.dispose(); } catch (_) { /* The GPU context can already be gone. */ }
    let context = null;
    try { context = this.canvas.getContext("2d", { alpha: false }); } catch (_) { /* WebGL owns it. */ }
    if (!context) {
      // A canvas that ever acquired WebGL cannot acquire a 2D context, even
      // after context loss. Preserve its public ID/layout while replacing only
      // the backing surface; the app looks up the canvas by ID.
      const previous = this.canvas, replacement = previous.cloneNode(false);
      previous.replaceWith(replacement);
      this.canvas = replacement;
      context = replacement.getContext("2d", { alpha: false });
      this.observer?.disconnect();
      this.observer?.observe(replacement);
    }
    this.cpuContext = context;
    this.canvas.dataset.viewer = "cpu";
    if (this.initialized) {
      this.controls();
      this.resize();
      this.notifyStatus();
    }
  }

  cpuGeometry(original) {
    if (this.cpuGeometryCache.has(original)) return this.cpuGeometryCache.get(original);
    let geometry = original;
    const p = original.parameters ?? {};
    // Complete low-poly surfaces, rather than dropping individual faces and
    // leaving holes. World transforms and metre dimensions remain identical.
    if (original.type === "CylinderGeometry") {
      geometry = new THREE.CylinderGeometry(p.radiusTop, p.radiusBottom, p.height, 12, 1, p.openEnded, p.thetaStart, p.thetaLength);
      // A URDF cylinder visual may already have a baked axis rotation. Use the
      // original geometry in that case; schematic cylinders are unmodified.
      if (original.userData?.cpuPreserveGeometry) geometry = original;
    } else if (original.type === "TorusGeometry") {
      geometry = new THREE.TorusGeometry(p.radius, p.tube, 5, 18, p.arc);
    } else if (original.type === "SphereGeometry") {
      geometry = new THREE.SphereGeometry(p.radius, 12, 8, p.phiStart, p.phiLength, p.thetaStart, p.thetaLength);
    }
    // Imported STL surfaces remain exact in CPU mode, regardless of triangle
    // count. A bounding-box proxy would erase the actual robot's contour.
    const positions = geometry.attributes.position.array;
    const indices = geometry.index?.array ?? Uint32Array.from({ length: positions.length / 3 }, (_, i) => i);
    const normals = new Float32Array(indices.length);
    for (let i = 0; i < indices.length; i += 3) {
      const a = indices[i] * 3, b = indices[i + 1] * 3, c = indices[i + 2] * 3;
      const abx = positions[b] - positions[a], aby = positions[b + 1] - positions[a + 1], abz = positions[b + 2] - positions[a + 2];
      const acx = positions[c] - positions[a], acy = positions[c + 1] - positions[a + 1], acz = positions[c + 2] - positions[a + 2];
      const nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
      const length = Math.hypot(nx, ny, nz) || 1;
      normals[i] = nx / length; normals[i + 1] = ny / length; normals[i + 2] = nz / length;
    }
    const cached = { positions, indices, normals, projected: new Float64Array(positions.length), geometry };
    this.cpuGeometryCache.set(original, cached);
    return cached;
  }

  cpuTriangles(width, height) {
    const result = [], viewProjection = new THREE.Matrix4().multiplyMatrices(this.camera.projectionMatrix, this.camera.matrixWorldInverse);
    this.robot.updateMatrixWorld(true);
    const light = V([1.4, -1.3, 2.4]).normalize();
    const collect = object => {
      if (!object.isMesh || !object.geometry?.attributes?.position) return;
      const cached = this.cpuGeometry(object.geometry);
      const { positions, projected, indices, normals } = cached;
      // Current and target meshes share geometry, but each projected face must
      // retain its own coordinates/material until the painter pass completes.
      if (!this.cpuObjectFaces.has(object)) this.cpuObjectFaces.set(object, Array.from({ length: indices.length / 3 }, () => ({})));
      const faces = this.cpuObjectFaces.get(object);
      const transform = new THREE.Matrix4().multiplyMatrices(viewProjection, object.matrixWorld).elements;
      const normalMatrix = new THREE.Matrix3().getNormalMatrix(object.matrixWorld).elements;
      for (let i = 0; i < positions.length; i += 3) {
        const x = positions[i], y = positions[i + 1], z = positions[i + 2];
        const w = transform[3] * x + transform[7] * y + transform[11] * z + transform[15];
        if (w <= .005) { projected[i + 2] = Infinity; continue; }
        projected[i] = ((transform[0] * x + transform[4] * y + transform[8] * z + transform[12]) / w + 1) * width / 2;
        projected[i + 1] = (1 - (transform[1] * x + transform[5] * y + transform[9] * z + transform[13]) / w) * height / 2;
        projected[i + 2] = (transform[2] * x + transform[6] * y + transform[10] * z + transform[14]) / w;
      }
      const material = Array.isArray(object.material) ? object.material[0] : object.material;
      if (!this.cpuMaterialColors.has(material)) {
        const color = (material.color ?? new THREE.Color(0xb8cad2)).clone().convertLinearToSRGB();
        const rgb = [color.r * 255, color.g * 255, color.b * 255];
        const palette = Array.from({ length: 97 }, (_, level) => `rgb(${rgb.map(channel => Math.min(255, Math.round(channel * level / 96))).join(",")})`);
        this.cpuMaterialColors.set(material, palette);
      }
      const palette = this.cpuMaterialColors.get(material);
      for (let i = 0; i < indices.length; i += 3) {
        const a = indices[i] * 3, b = indices[i + 1] * 3, c = indices[i + 2] * 3;
        const za = projected[a + 2], zb = projected[b + 2], zc = projected[c + 2];
        if (!(za >= -1 && za <= 1 && zb >= -1 && zb <= 1 && zc >= -1 && zc <= 1)) continue;
        const ax = projected[a], ay = projected[a + 1], bx = projected[b], by = projected[b + 1], cx = projected[c], cy = projected[c + 1];
        const area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if (area >= -.04) continue; // Perspective front faces are clockwise in canvas Y-down coordinates.
        const nx = normals[i], ny = normals[i + 1], nz = normals[i + 2];
        let x = normalMatrix[0] * nx + normalMatrix[3] * ny + normalMatrix[6] * nz;
        let y = normalMatrix[1] * nx + normalMatrix[4] * ny + normalMatrix[7] * nz;
        let z = normalMatrix[2] * nx + normalMatrix[5] * ny + normalMatrix[8] * nz;
        const length = Math.hypot(x, y, z) || 1;
        x /= length; y /= length; z /= length;
        const shade = .45 + .45 * Math.max(0, x * light.x + y * light.y + z * light.z) + .12 * Math.max(0, z);
        const face = faces[i / 3];
        face.depth = (za + zb + zc) / 3;
        face.ax = ax; face.ay = ay; face.bx = bx; face.by = by; face.cx = cx; face.cy = cy;
        face.color = palette[Math.max(0, Math.min(96, Math.round(shade * 96)))];
        face.alpha = material.opacity ?? 1;
        result.push(face);
      }
    };
    this.robot.traverseVisible(collect);
    if (this.targetRobot?.visible) {
      this.targetRobot.updateMatrixWorld(true);
      this.targetRobot.traverseVisible(collect);
    }
    result.sort((a, b) => b.depth - a.depth);
    return result;
  }

  renderFallback() {
    const context = this.cpuContext;
    if (!context || typeof context.clearRect !== "function") return;
    this.cameraPosition();
    const width = this.canvas.width, height = this.canvas.height;
    const triangles = this.cpuTriangles(width, height);
    const background = context.createLinearGradient(0, 0, 0, height);
    background.addColorStop(0, "#fafbfc"); background.addColorStop(1, "#f2f6fb");
    context.fillStyle = background; context.fillRect(0, 0, width, height);
    const project = point => {
      const value = point.clone().project(this.camera);
      return value.z >= -1 && value.z <= 1 ? [(value.x + 1) * width / 2, (1 - value.y) * height / 2] : null;
    };
    const viewProjection = new THREE.Matrix4().multiplyMatrices(this.camera.projectionMatrix, this.camera.matrixWorldInverse);
    const line = (start, end) => {
      const a = new THREE.Vector4(start.x, start.y, start.z, 1).applyMatrix4(viewProjection).toArray();
      const b = new THREE.Vector4(end.x, end.y, end.z, 1).applyMatrix4(viewProjection).toArray();
      const clipped = clipProjectedLine(a, b, width, height);
      if (!clipped) return;
      context.beginPath(); context.moveTo(...clipped[0]); context.lineTo(...clipped[1]); context.stroke();
    };
    context.lineWidth = 1;
    for (let i = -20; i <= 20; i++) {
      context.strokeStyle = i % 5 === 0 ? "#d4deed" : "#e9eef5";
      line(V([i * .05, -1, -.043]), V([i * .05, 1, -.043]));
      line(V([-1, i * .05, -.043]), V([1, i * .05, -.043]));
    }
    context.lineJoin = "round";
    context.lineWidth = .65;
    for (const face of triangles) {
      context.globalAlpha = face.alpha;
      context.fillStyle = context.strokeStyle = face.color;
      context.beginPath(); context.moveTo(face.ax, face.ay); context.lineTo(face.bx, face.by); context.lineTo(face.cx, face.cy); context.closePath();
      context.fill(); context.stroke();
    }
    context.globalAlpha = 1;
    const font = Math.max(14, Math.min(23, width * .018));
    context.font = `600 ${font}px system-ui, sans-serif`;
    context.textAlign = "center"; context.textBaseline = "middle";
    const placedLabels = [];
    for (const label of this.annotationLayer || !this.showAnnotations ? [] : this.cpuLabels) {
      const position = project(label.parent.localToWorld(label.position.clone()));
      if (!position) continue;
      const [anchorX, anchorY] = position, textWidth = context.measureText(label.text).width;
      const halfWidth = textWidth / 2 + 10, halfHeight = font * .7;
      let x = anchorX, y = anchorY, chosen = false;
      for (const row of [0, -1, 1, -2, 2, -3, 3]) {
        for (const column of [0, 1, -1, 2, -2]) {
          const candidateX = anchorX + column * (halfWidth * 2 + 12);
          const candidateY = anchorY + row * (halfHeight * 2 + 7);
          if (candidateX - halfWidth < 6 || candidateX + halfWidth > width - 6 ||
              candidateY - halfHeight < height * .14 || candidateY + halfHeight > height - 20) continue;
          if (placedLabels.some(box => Math.abs(box.x - candidateX) < box.halfWidth + halfWidth + 5 &&
              Math.abs(box.y - candidateY) < box.halfHeight + halfHeight + 5)) continue;
          x = candidateX; y = candidateY; chosen = true; break;
        }
        if (chosen) break;
      }
      placedLabels.push({x, y, halfWidth, halfHeight});
      if (Math.hypot(x - anchorX, y - anchorY) > 3) {
        context.strokeStyle = "rgba(52,97,171,.4)"; context.lineWidth = 1;
        context.beginPath(); context.moveTo(anchorX, anchorY); context.lineTo(x, y); context.stroke();
      }
      context.fillStyle = "rgba(255,255,255,.94)";
      context.strokeStyle = "rgba(70,111,182,.35)";
      context.lineWidth = 1;
      context.beginPath();
      if (context.roundRect) context.roundRect(x - textWidth / 2 - 10, y - font * .7, textWidth + 20, font * 1.4, 7);
      else context.rect(x - textWidth / 2 - 10, y - font * .7, textWidth + 20, font * 1.4);
      context.fill(); context.stroke(); context.fillStyle = "#233f6c"; context.fillText(label.text, x, y);
    }
    for (const helper of this.axisHelpers) {
      if (!helper.visible) continue;
      helper.updateWorldMatrix(true, false);
      const start = helper.localToWorld(V());
      for (const [axis, color] of [[[.055,0,0],"#ee5555"],[[0,.055,0],"#46a36d"],[[0,0,.055],"#4d84df"]]) {
        context.strokeStyle = color; context.lineWidth = 1.5; line(start, helper.localToWorld(V(axis)));
      }
    }
    this.cpuTriangleCount = triangles.length;
  }
}

window.LumosViewer = LumosViewer;
window.dispatchEvent(new Event("lumos-viewer-ready"));
