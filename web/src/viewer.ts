// The 3D view: rendering, camera, and conversion between the screen and the world.

import {
  AmbientLight,
  Box3,
  BoxGeometry,
  BufferAttribute,
  BufferGeometry,
  Color,
  DirectionalLight,
  Group,
  ClippingGroup,
  LineBasicMaterial,
  LineSegments,
  type LineBasicNodeMaterial,
  InstancedBufferAttribute,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  type OrthographicCamera,
  type MeshStandardNodeMaterial,
  Object3D,
  type PerspectiveCamera,
  type Plane,
  PlaneGeometry,
  Quaternion,
  PointsNodeMaterial,
  Scene,
  Sphere,
  SphereGeometry,
  Sprite,
  Vector3,
  WebGPURenderer,
} from "three/webgpu";
import { instancedBufferAttribute, shapeCircle } from "three/tsl";
import { type CutPlane, type Look, edgeMaterial, hatchOf, partMaterial, sectionMaterial, setHighlight } from "./materials.ts";
import type { ItemMesh, Vec3 } from "./model.ts";
import { Navigation } from "./navigation.ts";
import { POSE_SIZE, type RenderMesh } from "./protocol.ts";
import { type Range, gather, rangesOf } from "./render.ts";
import { slice } from "./section.ts";

/** How far the surfaces and the edges made by a cut are from the planes, mm. */
const INSET = 1e-3;
/** If there are about this many translucent parts, those of the same piece are not sorted, because it would be slow. */
const MAX_SORTED = 500;
const DEFAULT_LOOK: Look = { opacity: 1, highlight: 0, cuts: [], outlines: [] };
/** The edges of the parts that affect the simulation although they are hidden. */
const GHOST_LOOK: Look = { ...DEFAULT_LOOK, opacity: 0.35, highlight: 1 };
/** The edges of what has been cut away; they have to be told from the grid and from the other edges. */
const REMAINS_LOOK: Look = { ...GHOST_LOOK, opacity: 0.8 };
/** They are displayed if the body has moved by this distance, mm, during the last moments, ms. */
const GHOST_MOTION = 0.05;
const GHOST_TIME = 700;

interface Layer {
  mesh: RenderMesh;
  detail: boolean;
  ranges: Range[];
  /** All of the triangles and all of the edges. */
  geometry: BufferGeometry;
  edges: BufferGeometry;
}

/** Where several parts are cut by a plane. */
interface SectionView {
  cut: CutPlane;
  /** The other planes that cut the same parts. */
  others: CutPlane[];
  parts: Set<number>;
  surface: Mesh<BufferGeometry, MeshStandardNodeMaterial>;
  outline: LineSegments<BufferGeometry, LineBasicNodeMaterial>;
  /** The positions of the plane and of the body that it was made for. */
  state: string;
}

/** A part as it is known to the simulation. */
export interface Solid {
  mesh: ItemMesh;
  /** To the coordinates of the file. */
  matrix: Matrix4;
}

/** Some parts of a file that move as a whole. A body consists of one or several of these. */
export interface PieceView {
  group: Group;
  /** The parts that have an inside. */
  solids: ReadonlyMap<number, Solid>;
  sections: SectionView[];
  layers: Layer[];
  /** The visible parts; the group also contains the marks that are shown on it. */
  meshes: Mesh<BufferGeometry, MeshStandardNodeMaterial>[];
  outlines: LineSegments<BufferGeometry, LineBasicNodeMaterial>[];
  /** The edges of what has been cut away, which are displayed even if the others are not. */
  remains: LineSegments<BufferGeometry, LineBasicNodeMaterial>[];
  /** What contains the above. */
  content: Object3D;
  /** What is cut is not in the group; the matrices are relative to it. */
  cut: { object: Object3D; matrix: Matrix4 }[];
  styles: ReadonlyMap<number, Look>;
  /** Bounding boxes of the parts in the coordinates of the file. */
  boxes: Map<number, Box3>;
  /** The edges of the hidden parts, which are visible while the body is moving. */
  ghost: Group | null;
  /** When it has last moved, and where it was. */
  motion: { time: number; position: Vector3; rotation: Quaternion };
  /** In the coordinates of the file, which are those of the group. */
  sphere: Sphere;
  /** Identifier of the body in the simulation, and the placement of the file in its frame. */
  body: number;
  place: { position: Vector3; rotation: Quaternion };
}

/** Number of contacts that can be displayed. */
const MAX_CONTACTS = 4096;

export class Viewer {
  readonly navigation: Navigation;
  readonly canvas: HTMLCanvasElement;
  readonly pieces = new Map<number, PieceView>();
  onFrame: (dt: number) => void = () => {};
  /** Functions to be called right before drawing. */
  readonly beforeRender: (() => void)[] = [];
  private readonly scene = new Scene();
  private readonly renderer: WebGPURenderer;
  /** Casts the shadows. */
  private readonly sun = new DirectionalLight(0xffffff, 0.9);
  /** Follows the camera, so there is no dark side. */
  private readonly headlight = new DirectionalLight(0xffffff, 1.7);
  private readonly contacts: Sprite;
  private readonly contactPoints = new InstancedBufferAttribute(new Float32Array(3 * MAX_CONTACTS), 3);
  private readonly centerMark = makeCenterMark();
  private readonly grid = new Group();
  private edgesShown = true;
  /** Identifier of the body that is in the hand. */
  held: number | null = null;
  onLost = () => {};
  /** It is only called once, because the same is going to happen in every frame. */
  onError = (_message: string) => {};
  private needsRender = true;
  private needsShadows = true;
  private lastFrame = 0;

  constructor(private readonly container: HTMLElement) {
    this.renderer = new WebGPURenderer({ antialias: true, reversedDepthBuffer: true });
    this.canvas = this.renderer.domElement;
    container.append(this.canvas);

    this.scene.background = new Color(0xe9edf2);
    this.scene.add(new AmbientLight(0xf2f5fa, 1.7), this.sun, this.sun.target, this.headlight);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0005;
    this.sun.shadow.normalBias = 0.05;
    this.sun.shadow.autoUpdate = false;

    const ground = new Mesh(new PlaneGeometry(8000, 8000), new MeshStandardMaterial({ color: 0xdde2e9, roughness: 1 }));
    ground.receiveShadow = true;
    ground.position.z = -0.05;
    this.grid.add(grid(10, 500, 0xc3cad4), grid(100, 2000, 0xa3adba));
    this.scene.add(ground, this.grid);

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
    this.navigation = new Navigation(this.canvas, () => this.invalidate());
    this.navigation.depthBehind = () =>
      Math.max(...[...this.pieces.values()].map((piece) => piece.sphere.radius - this.navigation.depth(centerOf(piece))));
    this.navigation.look(new Vector3(180, -260, 190), new Vector3());
    new ResizeObserver(() => this.resize()).observe(container);
  }

  /** What draws all of this. */
  get graphics(): string {
    const { device, gl } = this.renderer.backend as { device?: GPUDevice; gl?: WebGL2RenderingContext };
    const { vendor, architecture } = device?.adapterInfo ?? {};
    if (device) return `WebGPU, ${vendor} ${architecture}`;
    // The name of the graphics card is not available otherwise.
    const info = gl?.getExtension("WEBGL_debug_renderer_info");
    return `WebGL, ${gl?.getParameter(info ? info.UNMASKED_RENDERER_WEBGL : gl.RENDERER)}`;
  }

  private report(message: string): void {
    console.error(message);
    this.onError(message);
    this.onError = () => {};
  }

  get camera(): PerspectiveCamera | OrthographicCamera {
    return this.navigation.camera;
  }

  async start(): Promise<void> {
    await this.renderer.init().catch((e: Error) => {
      throw new Error(`the graphics do not work: ${e.message}`);
    });
    // The renderer has to stop too.
    const stop = this.renderer.onDeviceLost;
    this.renderer.onDeviceLost = (info) => {
      stop.call(this.renderer, info);
      this.onLost();
    };
    // This is an object despite what the types say.
    this.renderer.onError = (error: unknown) => this.report((error as { message: string }).message);
    // Only WebGL needs this.
    this.renderer.debug.onShaderError = (gl, program) => this.report(gl.getProgramInfoLog(program) || "invalid shader");
    this.renderer.shadowMap.enabled = true;
    this.resize();
    this.renderer.setAnimationLoop((time) => {
      const dt = Math.min((time - this.lastFrame) / 1000, 0.1);
      this.lastFrame = time;
      this.onFrame(dt);
      this.updateGhosts();
      if (!this.needsRender) return;
      this.needsRender = false;
      if (this.needsShadows) this.updateShadows();
      this.centerMark.position.copy(this.navigation.center);
      this.centerMark.scale.setScalar(this.pixelSize(this.navigation.center));
      this.navigation.update();
      this.headlight.position.set(-0.35, 0.45, 1).applyQuaternion(this.camera.quaternion);
      for (const piece of this.pieces.values()) {
        piece.sections.forEach((s) => updateSection(piece, s));
        piece.group.updateMatrix();
        for (const { object, matrix } of piece.cut) object.matrix.multiplyMatrices(piece.group.matrix, matrix);
      }
      this.beforeRender.forEach((f) => f());
      this.renderer.render(this.scene, this.camera);
    });
  }

  get showGrid(): boolean {
    return this.grid.visible;
  }

  set showGrid(value: boolean) {
    this.grid.visible = value;
    this.invalidate();
  }

  /** Requests rendering of the next frame; nothing is drawn while nothing changes. */
  invalidate(): void {
    this.needsRender = true;
  }

  /** The planes that cut the bodies have changed. */
  cutsMoved(): void {
    this.needsShadows = true;
    this.invalidate();
  }

  /** For whatever does not belong to any body. */
  add(object: Object3D): void {
    this.scene.add(object);
    this.invalidate();
  }

  /** Adds a piece of a body; the matrix maps the coordinates of the file to the frame of the body. */
  addPiece(id: number, body: number, matrix: Matrix4, solids: ReadonlyMap<number, Solid>): void {
    const [group, content] = [new Group(), new Group()];
    group.add(content);
    this.scene.add(group);
    const lists = { layers: [], meshes: [], outlines: [], remains: [], sections: [], cut: [], styles: new Map<number, Look>(), boxes: new Map<number, Box3>() };
    const motion = { time: -Infinity, position: new Vector3(NaN), rotation: new Quaternion() };
    const place = { position: new Vector3(), rotation: new Quaternion() };
    matrix.decompose(place.position, place.rotation, new Vector3());
    this.pieces.set(id, { group, content, sphere: new Sphere(), body, place, solids, ghost: null, motion, ...lists });
  }

  addMesh(id: number, mesh: RenderMesh, detail: boolean): void {
    const piece = this.pieces.get(id);
    if (!piece) return;
    const [geometry, edges] = [new BufferGeometry(), new BufferGeometry()];
    geometry.setAttribute("position", new BufferAttribute(mesh.positions, 3));
    geometry.setAttribute("normal", new BufferAttribute(mesh.normals, 4, true));
    geometry.setAttribute("color", new BufferAttribute(mesh.colors, 4, true));
    geometry.setIndex(new BufferAttribute(mesh.indices, 1));
    geometry.computeBoundingSphere();
    edges.setAttribute("position", geometry.getAttribute("position"));
    edges.setIndex(new BufferAttribute(mesh.edges, 1));
    edges.boundingSphere = geometry.boundingSphere;
    piece.sphere.union(geometry.boundingSphere!);
    const layer: Layer = { mesh, detail, ranges: rangesOf(mesh), geometry, edges };
    const p = new Vector3();
    for (const { part, vertices } of layer.ranges) {
      let box = piece.boxes.get(part);
      if (!box) piece.boxes.set(part, (box = new Box3()));
      for (let i = vertices[0]; i < vertices[1]; i++) box.expandByPoint(p.fromArray(mesh.positions, i * 3));
    }
    piece.layers.push(layer);
    this.display(piece, [layer]);
  }

  /** Changes the look of the parts; the ones that are not given are opaque. */
  setStyles(id: number, styles: ReadonlyMap<number, Look>): void {
    const piece = this.pieces.get(id);
    if (!piece) return;
    // Highlighting everything is frequent and does not need new geometry.
    const parts = [...piece.boxes.keys()];
    const rest = (map: ReadonlyMap<number, Look>, part: number) => {
      const { opacity, cuts, outlines } = map.get(part) ?? DEFAULT_LOOK;
      return { opacity, cuts: [cuts, ...outlines] };
    };
    const same = (a: ReturnType<typeof rest>, b: typeof a) =>
      a.opacity === b.opacity &&
      a.cuts.length === b.cuts.length &&
      a.cuts.every((list, i) => list.length === b.cuts[i]!.length && list.every((c, k) => c === b.cuts[i]![k]));
    const levels = new Set(parts.flatMap((p) => [piece.styles, styles].map((s, i) => `${i}:${s.get(p)?.highlight ?? 0}`)));
    const isUniform = levels.size === 2 && parts.every((p) => same(rest(piece.styles, p), rest(styles, p)));
    piece.styles = styles;
    if (isUniform) {
      const level = styles.get(parts[0]!)?.highlight ?? 0;
      const sections = piece.sections.flatMap((s) => [s.surface, s.outline]);
      for (const { material } of [...piece.meshes, ...piece.outlines, ...sections]) setHighlight(material, level);
      return this.invalidate();
    }
    this.clear(piece);
    this.display(piece, piece.layers);
  }

  /** Contain the objects that are cut by the same planes. */
  private readonly cutGroups = new Map<string, ClippingGroup>();

  /**
   * Adds an object to a body and cuts it. Every clipping group has its own shaders, and it takes a while to make them,
   * so the bodies share these groups, and the objects have to be moved separately.
   */
  private place(piece: PieceView, object: Object3D, cuts: CutPlane[]): void {
    if (!cuts.length) return void piece.content.add(object);
    const key = cuts.map((c) => this.numberOf(c)).join();
    let group = this.cutGroups.get(key);
    if (!group) {
      group = new ClippingGroup();
      group.clippingPlanes = cuts.map((c) => c.plane);
      group.clipShadows = true;
      this.cutGroups.set(key, group);
      this.scene.add(group);
    }
    group.add(object);
    object.updateMatrix();
    object.matrixAutoUpdate = false;
    piece.cut.push({ object, matrix: object.matrix.clone() });
  }

  private readonly cutNumbers = new Map<CutPlane, number>();

  private numberOf(cut: CutPlane): number {
    let number = this.cutNumbers.get(cut);
    if (number === undefined) this.cutNumbers.set(cut, (number = this.cutNumbers.size));
    return number;
  }

  /** Some of the triangles or of the edges; returns nothing if there are none. The attributes are shared. */
  private subset(piece: PieceView, layer: Layer, parts: ReadonlySet<number>, key: "indices" | "edges"): BufferGeometry | null {
    const chosen = layer.ranges.filter((r) => parts.has(r.part));
    if (!chosen.length || !layer.mesh[key].length) return null;
    const geometry = key === "edges" ? layer.edges : layer.geometry;
    if (chosen.length === layer.ranges.length) return geometry;
    const part = new BufferGeometry();
    for (const [name, attribute] of Object.entries(geometry.attributes)) part.setAttribute(name, attribute);
    part.setIndex(new BufferAttribute(gather(layer.mesh[key], chosen.map((r) => r[key])), 1));
    part.boundingSphere = geometry.boundingSphere;
    if (parts.size === 1) {
      part.boundingSphere = piece.boxes.get(chosen[0]!.part)!.getBoundingSphere(new Sphere());
    }
    return part;
  }

  /** Reminds of the hidden parts that are moving or are held. */
  private updateGhosts(): void {
    const now = performance.now();
    for (const piece of this.pieces.values()) {
      const isWanted = piece.body === this.held || now - piece.motion.time < GHOST_TIME;
      if (isWanted === (piece.ghost?.visible ?? false)) continue;
      piece.ghost ??= this.makeGhost(piece);
      piece.ghost.visible = isWanted;
      if (piece.ghost.children.length) this.invalidate();
    }
  }

  private makeGhost(piece: PieceView): Group {
    const ghost = new Group();
    const hidden = new Set([...piece.styles].filter(([, look]) => look.opacity <= 0).map(([part]) => part));
    const material = edgeMaterial(GHOST_LOOK);
    for (const layer of hidden.size ? piece.layers.filter((l) => !l.detail) : []) {
      const edges = this.subset(piece, layer, hidden, "edges");
      if (edges) ghost.add(new LineSegments(edges, material));
    }
    piece.group.add(ghost);
    return ghost;
  }

  private clearGhost(piece: PieceView): void {
    const own = new Set(piece.layers.map((l) => l.edges));
    for (const { geometry, material } of (piece.ghost?.children ?? []) as LineSegments<BufferGeometry, LineBasicNodeMaterial>[]) {
      material.dispose();
      if (!own.has(geometry)) disposeIndex(geometry);
    }
    piece.ghost?.removeFromParent();
    piece.ghost = null;
  }

  /** Makes the objects for the parts that look the same. */
  private display(piece: PieceView, layers: Layer[]): void {
    const looks = new Map<string, { look: Look; parts: Set<number> }>();
    const parts = [...piece.boxes.keys()];
    const isTranslucent = (part: number) => (piece.styles.get(part) ?? DEFAULT_LOOK).opacity < 1;
    // These have to be drawn from the farthest to the nearest one, so each of them is an object.
    const sorted = parts.filter(isTranslucent).length * this.pieces.size <= MAX_SORTED;
    for (const part of parts) {
      const look = piece.styles.get(part) ?? DEFAULT_LOOK;
      if (look.opacity <= 0) continue;
      const key = [sorted && look.opacity < 1 ? part : "", look.opacity, look.highlight, ...[look.cuts, ...look.outlines].map((list) => list.map((c) => this.numberOf(c)).join("+"))].join();
      const entry = looks.get(key);
      if (entry) entry.parts.add(part);
      else looks.set(key, { look, parts: new Set([part]) });
    }
    for (const { look, parts } of looks.values()) {
      const container = new Group();
      for (const layer of layers) {
        const { mesh, detail } = layer;
        const surface = this.subset(piece, layer, parts, "indices");
        if (!surface) continue;
        const object = new Mesh(surface, partMaterial(mesh.transparent, mesh.surface, look));
        object.castShadow = !detail && look.opacity === 1;
        object.receiveShadow = !detail;
        container.add(object);
        piece.meshes.push(object);
        const edges = this.subset(piece, layer, parts, "edges");
        if (!edges) continue;
        const outline = new LineSegments(edges, edgeMaterial(look));
        outline.visible = this.edgesShown;
        outline.renderOrder = 1;
        container.add(outline);
        piece.outlines.push(outline);
      }
      if (container.children.length) this.place(piece, container, look.cuts);
      for (const layer of look.outlines.length ? layers.filter((l) => !l.detail) : []) {
        const edges = this.subset(piece, layer, parts, "edges");
        if (!edges) continue;
        for (const cuts of look.outlines) {
          const remains = new LineSegments(edges, edgeMaterial(REMAINS_LOOK));
          this.place(piece, remains, cuts);
          piece.remains.push(remains);
        }
      }
    }
    // The sections do not depend on the layers.
    for (const { look, parts } of layers === piece.layers ? looks.values() : []) {
      const solids = [...parts].filter((p) => piece.solids.has(p));
      const isClear = (part: number) => [...colorOf(piece, part)][3]! < 0xffff;
      const sections = [false, true].flatMap((clear) => {
        const solid = new Set(solids.filter((p) => isClear(p) === clear));
        return solid.size ? look.cuts.map((cut) => ({ cut, solid, clear })) : [];
      });
      for (const { cut, solid, clear } of sections) {
        const surface = new Mesh(new BufferGeometry(), sectionMaterial(look, clear));
        const outline = new LineSegments(new BufferGeometry(), edgeMaterial(look));
        outline.material.visible = this.edgesShown;
        surface.receiveShadow = true;
        surface.frustumCulled = outline.frustumCulled = false;
        outline.renderOrder = 1;
        // The other planes cut these too.
        const container = new Group();
        container.add(surface, outline);
        const others = look.cuts.filter((c) => c !== cut);
        this.place(piece, container, others);
        piece.sections.push({ cut, others, parts: solid, surface, outline, state: "" });
      }
    }
    this.needsShadows = true;
    this.invalidate();
  }

  /** Removes everything that `display` has made. */
  private clear(piece: PieceView): void {
    this.clearGhost(piece);
    const own = new Set(piece.layers.flatMap((l) => [l.geometry, l.edges]));
    for (const { geometry, material } of [...piece.meshes, ...piece.outlines, ...piece.remains]) {
      material.dispose();
      if (!own.has(geometry)) disposeIndex(geometry);
    }
    for (const { geometry, material } of piece.sections.flatMap((s) => [s.surface, s.outline])) {
      material.dispose();
      geometry.dispose();
    }
    piece.meshes = [];
    piece.outlines = [];
    piece.remains = [];
    piece.sections = [];
    piece.content.clear();
    piece.cut.forEach(({ object }) => object.removeFromParent());
    piece.cut = [];
    for (const [key, group] of this.cutGroups) {
      if (group.children.length) continue;
      group.removeFromParent();
      this.cutGroups.delete(key);
    }
  }

  get showEdges(): boolean {
    return this.edgesShown;
  }

  set showEdges(show: boolean) {
    this.edgesShown = show;
    for (const { outlines, sections } of this.pieces.values()) {
      for (const o of outlines) o.visible = show;
      for (const s of sections) s.outline.material.visible = show;
    }
    this.invalidate();
  }

  removePiece(id: number): void {
    const piece = this.pieces.get(id);
    if (!piece) return;
    this.clear(piece);
    piece.layers.forEach(({ geometry, edges }) => {
      disposeIndex(edges);
      geometry.dispose();
    });
    piece.group.removeFromParent();
    this.pieces.delete(id);
    this.needsShadows = true;
    this.invalidate();
  }

  updatePoses(poses: Float32Array): void {
    for (const { group, motion, sphere, body, place } of this.pieces.values()) {
      const p = poses.subarray(body * POSE_SIZE, (body + 1) * POSE_SIZE);
      group.quaternion.set(p[3]!, p[4]!, p[5]!, p[6]!).normalize();
      group.position.copy(place.position).applyQuaternion(group.quaternion);
      group.position.add(new Vector3(p[0]!, p[1]!, p[2]!));
      group.quaternion.multiply(place.rotation);
      const { position, rotation } = motion;
      const reach = sphere.center.length() + Math.max(sphere.radius, 0);
      const distance = group.position.distanceTo(position) + group.quaternion.angleTo(rotation) * reach;
      if (distance < GHOST_MOTION) continue;
      // The body does not move when it appears.
      if (!Number.isNaN(distance)) motion.time = performance.now();
      position.copy(group.position);
      rotation.copy(group.quaternion);
    }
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
   * Makes a colored overlay of a face, lifted above it by the given distance; the matrix maps the item to the file.
   */
  makeFaceOverlay(piece: number, mesh: ItemMesh, face: number, matrix: Matrix4, lift: number, color: number, cuts: Plane[], through: boolean): () => void {
    const group = this.pieces.get(piece)?.group;
    if (!group) return () => {};
    const geometry = new BufferGeometry();
    geometry.setAttribute("position", new BufferAttribute(mesh.positions.map((x, i) => x + lift * mesh.normals[i]!), 3));
    const indices = mesh.indices.slice(mesh.faceStarts[face]! * 3, mesh.faceStarts[face + 1]! * 3);
    geometry.setIndex(new BufferAttribute(indices, 1));
    const material = new MeshBasicMaterial({
      color,
      transparent: true,
      opacity: through ? 0.5 : 0.75,
      depthTest: !through,
      depthWrite: !through,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
      side: 2,
    });
    const overlay = new Mesh(geometry, material);
    overlay.matrixAutoUpdate = false;
    overlay.matrix.copy(matrix);
    overlay.renderOrder = through ? 10 : 5;
    const container = new ClippingGroup();
    container.clippingPlanes = cuts;
    container.add(overlay);
    group.add(container);
    this.invalidate();
    return () => {
      container.removeFromParent();
      geometry.dispose();
      material.dispose();
      this.invalidate();
    };
  }

  /** Draws a line through the point, visible through everything; all parameters are in the coordinates of the file. */
  makeAxis(piece: number, point: Vec3, direction: Vec3, length: number, color: number): () => void {
    const group = this.pieces.get(piece)?.group;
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
    return this.navigation.viewHeight(point) / this.canvas.clientHeight;
  }

  toWorld(piece: number, point: Vec3): Vector3 {
    return this.pieces.get(piece)!.group.localToWorld(new Vector3(...point));
  }

  /** Bounding boxes in the world of the given parts of a piece, or of all of them, except for the invisible ones. */
  boxes(id: number, parts?: ReadonlySet<number>): Box3[] {
    const piece = this.pieces.get(id);
    if (!piece) return [];
    // The pose may be newer than what has been drawn.
    piece.group.updateWorldMatrix(true, true);
    return this.shownParts(piece, parts).map(([, box]) => box.clone().applyMatrix4(piece.group.matrixWorld));
  }

  /** How far along the direction in the world the visible ones of the given parts extend. */
  extents(id: number, direction: Vector3, parts?: ReadonlySet<number>): [number, number][] {
    const piece = this.pieces.get(id);
    if (!piece) return [];
    const place = piece.group.matrixWorld.clone().compose(piece.group.position, piece.group.quaternion, new Vector3(1, 1, 1));
    return this.shownParts(piece, parts).map(([part, box]): [number, number] => {
      const solid = piece.solids.get(part);
      const matrix = solid ? place.clone().multiply(solid.matrix) : place;
      // The direction and the offset in the coordinates of the item.
      const e = matrix.elements;
      const [x, y, z, offset] = [0, 4, 8, 12].map((k) => e[k]! * direction.x + e[k + 1]! * direction.y + e[k + 2]! * direction.z) as [number, number, number, number];
      let [min, max] = [Infinity, -Infinity];
      const { positions: p } = solid?.mesh ?? { positions: cornersOf(box) };
      for (let i = 0; i < p.length; i += 3) {
        const along = p[i]! * x + p[i + 1]! * y + p[i + 2]! * z;
        if (along < min) min = along;
        if (along > max) max = along;
      }
      return [min + offset, max + offset];
    });
  }

  /** The boxes in the coordinates of the file. */
  private shownParts(piece: PieceView, parts?: ReadonlySet<number>): [number, Box3][] {
    const isShown = (part: number) => (parts?.has(part) ?? true) && (piece.styles.get(part) ?? DEFAULT_LOOK).opacity > 0;
    return [...piece.boxes].filter(([part]) => isShown(part));
  }

  /** Points the camera at the given boxes, or at everything visible. If it is falling, at where it lands. */
  fit(boxes = [...this.pieces.keys()].flatMap((id) => this.boxes(id)), falling = false): void {
    const box = boxes.reduce((union, b) => union.union(b), new Box3());
    if (box.isEmpty()) return;
    const drop = falling ? Math.max(box.min.z, 0) : 0;
    const center = box.getCenter(new Vector3());
    // Find how far the camera has to be to see every corner.
    const inverse = this.camera.quaternion.clone().invert();
    const distances = boxes.flatMap(({ min, max }) =>
      Array.from({ length: 8 }, (_, k) => {
        const corner = new Vector3(k & 1 ? max.x : min.x, k & 2 ? max.y : min.y, k & 4 ? max.z : min.z);
        return this.navigation.distanceToFit(corner.sub(center).applyQuaternion(inverse));
      }),
    );
    center.z -= drop;
    this.navigation.retreat(center, 1.1 * distances.reduce((a, b) => Math.max(a, b), 0));
  }

  private resize(): void {
    const { clientWidth: width, clientHeight: height } = this.container;
    if (!width || !height) return;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.invalidate();
  }

  /** Fits the shadow map around the bodies. */
  private updateShadows(): void {
    this.needsShadows = false;
    const views = [...this.pieces.values()].filter((b) => b.meshes.length > 0);
    const center = new Vector3();
    const centers = views.map(centerOf);
    centers.forEach((c) => center.addScaledVector(c, 1 / views.length));
    const radius = Math.max(50, ...views.map((b, i) => centers[i]!.distanceTo(center) + b.sphere.radius));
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

/** In the world. The sphere is empty while there is nothing to be displayed. */
function centerOf({ group, sphere }: PieceView): Vector3 {
  return sphere.center.clone().applyQuaternion(group.quaternion).add(group.position);
}

/** The attributes are shared with other geometries, so they have to be left alone. */
function disposeIndex(geometry: BufferGeometry): void {
  for (const name of Object.keys(geometry.attributes)) geometry.deleteAttribute(name);
  geometry.dispose();
}

/** Cuts the parts again if the body or the plane has moved. */
function updateSection(piece: PieceView, section: SectionView): void {
  const { cut, others, parts, surface, outline } = section;
  piece.group.updateWorldMatrix(true, false);
  const state = `${[cut, ...others].map((c) => c.version)} ${piece.group.matrixWorld.elements.join()}`;
  if (state === section.state) return;
  section.state = state;
  const local = cut.plane.clone().applyMatrix4(piece.group.matrixWorld.clone().invert());
  // Another plane at the same place must not cut the surface away.
  local.constant -= INSET;
  const lists = { positions: [] as number[], colors: [] as number[], hatches: [] as number[], indices: [] as number[], edges: [] as number[] };
  for (const part of parts) {
    if (!piece.boxes.get(part)?.intersectsPlane(local)) continue;
    const { mesh, matrix } = piece.solids.get(part)!;
    // The items may be scaled.
    const plane = local.clone().applyMatrix4(matrix.clone().invert());
    const result = slice(mesh, plane.normal.toArray(), plane.constant);
    const first = lists.positions.length / 3;
    const [color, hatch, p] = [colorOf(piece, part), hatchOf(part), new Vector3()];
    for (let i = 0; i < result.positions.length; i += 3) {
      lists.positions.push(...p.fromArray(result.positions, i).applyMatrix4(matrix).toArray());
      lists.colors.push(...color);
      lists.hatches.push(...hatch);
    }
    if (matrix.determinant() < 0) result.indices.reverse();
    for (const i of result.indices) lists.indices.push(first + i);
    for (const i of result.edges) lists.edges.push(first + i);
  }
  surface.geometry.dispose();
  outline.geometry.dispose();
  const [geometry, edges] = [new BufferGeometry(), new BufferGeometry()];
  surface.visible = outline.visible = lists.positions.length > 0;
  if (surface.visible) {
    const count = lists.positions.length / 3;
    // It faces what has been removed.
    const normal = local.normal.toArray().map((x) => -x);
    geometry.setAttribute("position", new BufferAttribute(new Float32Array(lists.positions), 3));
    geometry.setAttribute("normal", new BufferAttribute(new Float32Array(count * 3).map((_, i) => normal[i % 3]!), 3));
    geometry.setAttribute("color", new BufferAttribute(new Uint16Array(lists.colors), 4, true));
    geometry.setAttribute("hatch", new BufferAttribute(new Uint8Array(lists.hatches), 4, true));
    geometry.setIndex(lists.indices);
    // The sections meet there. The lines are slightly inside, otherwise the other planes would cut them away.
    const toLocal = piece.group.matrixWorld.clone().invert();
    for (const { plane } of others) {
      const across = plane.clone().applyMatrix4(toLocal);
      if (Math.abs(across.normal.dot(local.normal)) > 1 - 1e-6) continue;
      across.constant -= INSET;
      addRidge(lists, across);
    }
    edges.setAttribute("position", new BufferAttribute(new Float32Array(lists.positions), 3));
    edges.setIndex(lists.edges);
  }
  surface.geometry = geometry;
  outline.geometry = edges;
}

/** Adds the edges where the plane crosses the triangles. */
function addRidge({ positions, indices, edges }: { positions: number[]; indices: number[]; edges: number[] }, plane: Plane): void {
  const corners = [new Vector3(), new Vector3(), new Vector3()];
  for (let i = 0; i < indices.length; i += 3) {
    corners.forEach((c, k) => c.fromArray(positions, indices[i + k]! * 3));
    const heights = corners.map((c) => plane.distanceToPoint(c));
    const ends = corners.flatMap((c, k) => {
      const [a, b] = [heights[k]!, heights[(k + 1) % 3]!];
      return a < 0 !== b < 0 ? [c.clone().lerp(corners[(k + 1) % 3]!, a / (a - b))] : [];
    });
    if (ends.length !== 2) continue;
    for (const end of ends) edges.push(positions.push(...end.toArray()) / 3 - 1);
  }
}

/** Color of the first triangle of the part. */
function colorOf({ layers }: PieceView, part: number): Iterable<number> {
  for (const { mesh, ranges, detail } of layers) {
    const range = detail ? undefined : ranges.find((r) => r.part === part);
    if (!range || range.indices[0] === range.indices[1]) continue;
    const vertex = mesh.indices[range.indices[0]]!;
    return mesh.colors.subarray(vertex * 4, vertex * 4 + 4);
  }
  return [40000, 40000, 40000, 65535];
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

function cornersOf({ min, max }: Box3): number[] {
  return Array.from({ length: 8 }, (_, k) => [k & 1 ? max.x : min.x, k & 2 ? max.y : min.y, k & 4 ? max.z : min.z]).flat();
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
