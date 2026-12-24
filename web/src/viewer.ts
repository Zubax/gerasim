// The 3D view: rendering, camera, and conversion between the screen and the world.

import {
  AmbientLight,
  Box3,
  BoxGeometry,
  BufferAttribute,
  BufferGeometry,
  Color,
  DirectionalLight,
  DoubleSide,
  Group,
  LineBasicMaterial,
  LineSegments,
  InstancedBufferAttribute,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  PerspectiveCamera,
  PlaneGeometry,
  PointsNodeMaterial,
  Scene,
  SphereGeometry,
  Sprite,
  Vector3,
  WebGPURenderer,
} from "three/webgpu";
import { instancedBufferAttribute, shapeCircle } from "three/tsl";
import type { ItemMesh, Vec3 } from "./model.ts";
import { Navigation } from "./navigation.ts";
import { POSE_SIZE, type RenderMesh } from "./protocol.ts";

export interface BodyView {
  group: Group;
  /** What the body consists of; the group also contains the marks that are shown on it. */
  meshes: Mesh[];
  materials: MeshStandardMaterial[];
  /** Radius of the bounding sphere about the origin of the group. */
  radius: number;
  origin: Vec3;
}

/** Number of contacts that can be displayed. */
const MAX_CONTACTS = 4096;
const HIGHLIGHT = new Color(0x2f7dff);

export class Viewer {
  readonly navigation: Navigation;
  readonly canvas: HTMLCanvasElement;
  readonly bodies = new Map<number, BodyView>();
  readonly camera = new PerspectiveCamera(40, 1, 0.1, 20000);
  onFrame: (dt: number) => void = () => {};
  /** Width of the area on the right that is covered with something, pixels. */
  obscured: () => number = () => 0;
  private readonly scene = new Scene();
  private readonly renderer: WebGPURenderer;
  private readonly sun = new DirectionalLight(0xffffff, 2.6);
  private readonly contacts: Sprite;
  private readonly contactPoints = new InstancedBufferAttribute(new Float32Array(3 * MAX_CONTACTS), 3);
  private readonly centerMark = makeCenterMark();
  private needsRender = true;
  private needsShadows = true;
  private lastFrame = 0;

  constructor(private readonly container: HTMLElement) {
    this.renderer = new WebGPURenderer({ antialias: true, reversedDepthBuffer: true });
    this.canvas = this.renderer.domElement;
    container.append(this.canvas);
    this.camera.up.set(0, 0, 1);

    this.scene.background = new Color(0xe9edf2);
    this.scene.add(new AmbientLight(0xdfe8f5, 1.5));
    const fill = new DirectionalLight(0xcfe0ff, 0.7);
    fill.position.set(-1, 0.6, 0.5);
    this.scene.add(fill, this.sun, this.sun.target);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0005;
    this.sun.shadow.normalBias = 0.05;
    this.sun.shadow.autoUpdate = false;

    const ground = new Mesh(new PlaneGeometry(8000, 8000), new MeshStandardMaterial({ color: 0xdde2e9, roughness: 1 }));
    ground.receiveShadow = true;
    ground.position.z = -0.05;
    this.scene.add(ground, grid(10, 500, 0xc3cad4), grid(100, 2000, 0xa3adba));

    // `Points` are always one pixel in size.
    const material = new PointsNodeMaterial({ color: 0xe5383b, size: 8, sizeAttenuation: false, depthTest: false });
    material.positionNode = instancedBufferAttribute(this.contactPoints);
    material.opacityNode = shapeCircle();
    material.transparent = true;
    this.contacts = new Sprite(material);
    this.contacts.frustumCulled = false;
    this.contacts.visible = false;
    this.contacts.renderOrder = 10;
    this.scene.add(this.contacts);

    this.scene.add(this.centerMark);
    this.navigation = new Navigation(this.camera, this.canvas, () => this.invalidate());
    this.navigation.look(new Vector3(180, -260, 190), new Vector3());
    new ResizeObserver(() => this.resize()).observe(container);
  }

  /** Name of the graphics interface in use. */
  get backend(): string {
    return "isWebGPUBackend" in this.renderer.backend ? "WebGPU" : "WebGL";
  }

  async start(): Promise<void> {
    await this.renderer.init();
    this.renderer.shadowMap.enabled = true;
    this.resize();
    this.renderer.setAnimationLoop((time) => {
      const dt = Math.min((time - this.lastFrame) / 1000, 0.1);
      this.lastFrame = time;
      this.onFrame(dt);
      if (!this.needsRender) return;
      this.needsRender = false;
      if (this.needsShadows) this.updateShadows();
      this.centerMark.position.copy(this.navigation.center);
      this.centerMark.scale.setScalar(this.pixelSize(this.navigation.center));
      this.renderer.render(this.scene, this.camera);
    });
  }

  /** Requests rendering of the next frame; nothing is drawn while nothing changes. */
  invalidate(): void {
    this.needsRender = true;
  }

  addBody(id: number, origin: Vec3): void {
    const group = new Group();
    this.scene.add(group);
    this.bodies.set(id, { group, meshes: [], materials: [], radius: 0, origin });
  }

  addMesh(id: number, mesh: RenderMesh, detail: boolean): void {
    const body = this.bodies.get(id);
    if (!body) return;
    const geometry = new BufferGeometry();
    geometry.setAttribute("position", new BufferAttribute(mesh.positions, 3));
    geometry.setAttribute("normal", new BufferAttribute(mesh.normals, 4, true));
    geometry.setAttribute("color", new BufferAttribute(mesh.colors, 4, true));
    geometry.setIndex(new BufferAttribute(mesh.indices, 1));
    const material = new MeshStandardMaterial({ vertexColors: true, roughness: 0.55, metalness: 0.05 });
    if (mesh.surface) material.side = DoubleSide;
    if (mesh.transparent) Object.assign(material, { transparent: true, depthWrite: false });
    const object = new Mesh(geometry, material);
    object.position.set(...body.origin);
    object.castShadow = !detail;
    object.receiveShadow = !detail;
    geometry.computeBoundingSphere();
    const { center, radius } = geometry.boundingSphere!;
    body.radius = Math.max(body.radius, center.clone().add(object.position).length() + radius);
    material.emissive.copy(body.materials[0]?.emissive ?? new Color(0));
    body.materials.push(material);
    body.group.add(object);
    body.meshes.push(object);
    this.needsShadows = true;
    this.invalidate();
  }

  removeBody(id: number): void {
    const body = this.bodies.get(id);
    if (!body) return;
    body.group.removeFromParent();
    body.group.traverse((o) => {
      if (o instanceof Mesh) {
        o.geometry.dispose();
        (o.material as MeshStandardMaterial).dispose();
      }
    });
    this.bodies.delete(id);
    this.needsShadows = true;
    this.invalidate();
  }

  updatePoses(poses: Float32Array): void {
    for (const [id, { group }] of this.bodies) {
      const p = poses.subarray(id * POSE_SIZE, (id + 1) * POSE_SIZE);
      group.position.set(p[0]!, p[1]!, p[2]!);
      group.quaternion.set(p[3]!, p[4]!, p[5]!, p[6]!);
    }
    this.needsShadows = true;
    this.invalidate();
  }

  setHighlight(id: number, level: number): void {
    const emissive = HIGHLIGHT.clone().multiplyScalar(level);
    this.bodies.get(id)?.materials.forEach((m) => m.emissive.copy(emissive));
    this.invalidate();
  }

  setVisible(id: number, visible: boolean): void {
    const body = this.bodies.get(id);
    if (body) body.group.visible = visible;
    this.needsShadows = true;
    this.invalidate();
  }

  /** Shows the points; the ones that do not fit are omitted. */
  setContacts(points: Float32Array): void {
    const shown = points.subarray(0, 3 * MAX_CONTACTS);
    this.contactPoints.array.set(shown);
    this.contactPoints.needsUpdate = true;
    this.contacts.count = shown.length / 3;
    this.contacts.visible = shown.length > 0;
    this.invalidate();
  }

  /**
   * Makes a colored overlay of a face, lifted above it by the given distance; the matrix maps the item to the body.
   */
  makeFaceOverlay(body: number, mesh: ItemMesh, face: number, matrix: Matrix4, lift: number, color: number): () => void {
    const group = this.bodies.get(body)?.group;
    if (!group) return () => {};
    const geometry = new BufferGeometry();
    geometry.setAttribute("position", new BufferAttribute(mesh.positions.map((x, i) => x + lift * mesh.normals[i]!), 3));
    const indices = mesh.indices.slice(mesh.faceStarts[face]! * 3, mesh.faceStarts[face + 1]! * 3);
    geometry.setIndex(new BufferAttribute(indices, 1));
    const material = new MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.75,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
      side: 2,
    });
    const overlay = new Mesh(geometry, material);
    overlay.matrixAutoUpdate = false;
    overlay.matrix.copy(matrix);
    overlay.renderOrder = 5;
    group.add(overlay);
    this.invalidate();
    return () => {
      overlay.removeFromParent();
      geometry.dispose();
      material.dispose();
      this.invalidate();
    };
  }

  /** Draws a line through the point, visible through everything; all parameters are in the frame of the body. */
  makeAxis(body: number, point: Vec3, direction: Vec3, length: number, color: number): () => void {
    const group = this.bodies.get(body)?.group;
    if (!group) return () => {};
    const [p, d] = [new Vector3(...point), new Vector3(...direction).multiplyScalar(length / 2)];
    const geometry = new BufferGeometry().setFromPoints([p.clone().sub(d), p.clone().add(d)]);
    const material = new LineBasicMaterial({ color, depthTest: false, transparent: true });
    const line = new LineSegments(geometry, material);
    line.renderOrder = 11;
    group.add(line);
    this.invalidate();
    return () => {
      line.removeFromParent();
      geometry.dispose();
      material.dispose();
      this.invalidate();
    };
  }

  /** Size of a pixel, mm, at the distance of the given point. */
  pixelSize(point: Vector3): number {
    const height = 2 * point.distanceTo(this.camera.position) * Math.tan(((this.camera.fov / 2) * Math.PI) / 180);
    return height / this.canvas.clientHeight;
  }

  private visible(): number[] {
    return [...this.bodies].filter(([, { group }]) => group.visible).map(([id]) => id);
  }

  toWorld(body: number, point: Vec3): Vector3 {
    return this.bodies.get(body)!.group.localToWorld(new Vector3(...point));
  }

  /** Points the camera at the given bodies, or at all visible ones. If they are falling, at where they land. */
  fit(ids: Iterable<number> = this.visible(), falling = false): void {
    const box = new Box3();
    const boxes: Box3[] = [];
    for (const id of ids) {
      const body = this.bodies.get(id);
      if (!body) continue;
      // The pose may be newer than what has been drawn.
      body.group.updateWorldMatrix(true, true);
      const own = new Box3();
      body.meshes.forEach((m) => own.expandByObject(m));
      if (own.isEmpty()) continue;
      boxes.push(own);
      box.union(own);
    }
    if (box.isEmpty()) return;
    const drop = falling ? Math.max(box.min.z, 0) : 0;
    const center = box.getCenter(new Vector3());
    // Find how far the camera has to be to see every corner.
    const vertical = Math.tan(((this.camera.fov / 2) * Math.PI) / 180);
    const horizontal = vertical * this.camera.aspect;
    const inverse = this.camera.quaternion.clone().invert();
    // The camera is going to be moved aside such that the center is in the middle of what is left of the view.
    const covered = Math.min(this.obscured() / this.canvas.clientWidth, 0.5);
    const distances = boxes.flatMap(({ min, max }) =>
      Array.from({ length: 8 }, (_, k) => {
        const corner = new Vector3(k & 1 ? max.x : min.x, k & 2 ? max.y : min.y, k & 4 ? max.z : min.z);
        const p = corner.sub(center).applyQuaternion(inverse);
        const [left, right] = [p.z - p.x / horizontal, p.z * (1 - 2 * covered) + p.x / horizontal];
        return Math.max(p.z + Math.abs(p.y) / vertical, left / (1 - covered), right / (1 - covered));
      }),
    );
    center.z -= drop;
    const direction = this.camera.getWorldDirection(new Vector3());
    const distance = 1.1 * Math.max(...distances);
    this.navigation.look(center.clone().addScaledVector(direction, -distance), center, distance * horizontal * covered);
  }

  private resize(): void {
    const { clientWidth: width, clientHeight: height } = this.container;
    if (!width || !height) return;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.invalidate();
  }

  /** Fits the shadow map around the bodies. */
  private updateShadows(): void {
    this.needsShadows = false;
    const views = [...this.bodies.values()].filter((b) => b.group.visible);
    const center = new Vector3();
    views.forEach((b) => center.addScaledVector(b.group.position, 1 / views.length));
    const radius = Math.max(50, ...views.map((b) => b.group.position.distanceTo(center) + b.radius));
    // Do not let the resolution fluctuate as the bodies move.
    const size = 1.2 ** Math.ceil(Math.log(radius * 1.2) / Math.log(1.2));
    const camera = this.sun.shadow.camera;
    Object.assign(camera, { left: -size, right: size, top: size, bottom: -size, near: 1, far: size * 4 });
    camera.updateProjectionMatrix();
    this.sun.target.position.copy(center);
    this.sun.position.copy(center).add(new Vector3(0.35, -0.45, 0.85).normalize().multiplyScalar(size * 2));
    this.sun.shadow.needsUpdate = true;
  }
}

/** Marks the center of rotation: three axes and a ball, sized in pixels, visible through everything. */
function makeCenterMark(): Group {
  const mark = new Group();
  const add = (geometry: BufferGeometry, color: number) => {
    const mesh = new Mesh(geometry, new MeshBasicMaterial({ color, depthTest: false, transparent: true }));
    mesh.renderOrder = 20 + mark.children.length;
    mesh.frustumCulled = false;
    mark.add(mesh);
  };
  add(new BoxGeometry(34, 2, 2), 0xd62828);
  add(new BoxGeometry(2, 34, 2), 0x2a9134);
  add(new BoxGeometry(2, 2, 34), 0x1d4ed8);
  add(new SphereGeometry(4.5, 16, 12), 0xf2a900);
  return mark;
}

/** Horizontal grid with the given step. */
function grid(step: number, extent: number, color: number): LineSegments {
  const points: number[] = [];
  for (let x = -extent; x <= extent; x += step) {
    points.push(x, -extent, 0, x, extent, 0, -extent, x, 0, extent, x, 0);
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(new Float32Array(points), 3));
  return new LineSegments(geometry, new LineBasicMaterial({ color }));
}
