// Materials of the parts.

import { Color, DoubleSide, LineBasicNodeMaterial, MeshStandardNodeMaterial, OrthographicCamera, type Plane } from "three/webgpu";
import { Fn, attribute, cameraProjectionMatrix, float, materialColor, positionView, screenCoordinate, select, vec3, vec4, vertexColor } from "three/tsl";

/** How a part is displayed. */
export interface Look {
  /** The part is not displayed at all if this is zero. */
  opacity: number;
  highlight: number;
  /** Instead of the colors of the part. */
  tint: number | null;
  /** What is left is on their positive sides. */
  cuts: Plane[];
  /** The outlines of what has been cut away: the planes that every piece of them is cut by. */
  outlines: Plane[][];
}

const HIGHLIGHT = new Color(0x2f7dff);
const EDGE = new Color(0x10161d);
/** The edges are moved towards the camera by this fraction of the distance, or of the height of the view. */
const DEPTH_BIAS = 3e-4;

export function partMaterial(transparent: boolean, surface: boolean, look: Look): MeshStandardNodeMaterial {
  const material = new MeshStandardNodeMaterial({ vertexColors: look.tint === null, roughness: 0.55, metalness: 0.05, opacity: look.opacity });
  if (look.tint !== null) material.color.set(look.tint);
  // What is transparent in the file remains so.
  if (look.tint !== null && transparent) material.colorNode = vec4(materialColor, vertexColor().a);
  if (surface) material.side = DoubleSide;
  if (transparent || look.opacity < 1) Object.assign(material, { transparent: true, depthWrite: false });
  setHighlight(material, look.highlight);
  return material;
}

/** The surfaces that appear where the parts are cut. Neighboring parts are told from each other by the hatching. */
export function sectionMaterial(look: Look, transparent: boolean): MeshStandardNodeMaterial {
  const material = partMaterial(transparent, true, look);
  const hatch = attribute<"vec4">("hatch", "vec4");
  const position = screenCoordinate.xy.dot(hatch.xy.mul(2).sub(1)).mul(hatch.z).fract();
  const color = look.tint === null ? vertexColor() : vec4(materialColor, vertexColor().a);
  material.vertexColors = false;
  material.colorNode = vec4(color.rgb.mul(select(position.lessThan(0.16), float(0.62), float(1))), color.a);
  return material;
}

export function setHighlight(material: MeshStandardNodeMaterial | LineBasicNodeMaterial, level: number): void {
  if ("emissive" in material) material.emissive.copy(HIGHLIGHT).multiplyScalar(level);
  else material.color.copy(level > 0 ? HIGHLIGHT : EDGE);
}

/** Lines along the edges of the parts, slightly in front of the surfaces. */
export function edgeMaterial({ opacity, highlight }: Look): LineBasicNodeMaterial {
  const material = new LineBasicNodeMaterial();
  setHighlight(material, highlight);
  if (opacity < 1) Object.assign(material, { transparent: true, opacity: Math.sqrt(opacity) * 0.6, depthWrite: false });
  const shifted = Fn(({ camera }) => {
    if (!(camera instanceof OrthographicCamera)) return positionView.mul(1 - DEPTH_BIAS);
    const height = float(2).div(cameraProjectionMatrix.mul(vec4(0, 1, 0, 0)).y);
    return positionView.add(vec3(0, 0, height.mul(DEPTH_BIAS)));
  });
  material.vertexNode = cameraProjectionMatrix.mul(vec4(shifted(), 1));
  return material;
}

/** They are as different as possible, the first ones more than the others. */
const TINTS = [
  0xf05656, 0x37ee94, 0x1a48bc, 0x33790f, 0x70a6f5, 0x980067, 0xf2bea3, 0xf985f0, 0x9ba516, 0xa556d0,
  0x8c4913, 0x448195, 0x44e1f9, 0xd6d22d, 0xb1819e, 0x5f4b74, 0x24bf9e, 0xfa8f19, 0x5673f0, 0xd3befd,
  0x9e793d, 0x1d6257, 0xbf427e, 0x7933b0, 0xc52d1f, 0x0fa44d, 0xf289a1, 0xa1cea9, 0xb688fe, 0xc09e74,
  0x915d6d, 0x6c63ab, 0x006495, 0x6bc945, 0x6a9573, 0xdc59b2, 0x22a2bd, 0x79baca, 0x5a590f, 0x9e122f,
  0xc1a0cb, 0xd77526, 0x7a84c0, 0x647649, 0x93408e, 0xd8b349, 0xc25d59, 0x5b4dcd,
];

/** Colors that things are told from each other by; they are repeated if there are many. */
export const tintOf = (number: number) => TINTS[number % TINTS.length]!;

/** Directions and periods of the hatching, see `sectionMaterial`. */
export function hatchOf(part: number): [number, number, number, number] {
  const angle = [0.25, 0.75, 0.125, 0.625, 0.375, 0.875][part % 6]! * Math.PI;
  const period = [8, 6, 11][Math.floor(part / 6) % 3]! * Math.min(devicePixelRatio, 2);
  return [Math.cos(angle) * 0.5 + 0.5, Math.sin(angle) * 0.5 + 0.5, 1 / period, 1].map((x) => Math.round(x * 255)) as [
    number, number, number, number,
  ];
}
