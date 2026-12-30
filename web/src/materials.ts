// Materials of the parts.

import { Color, DoubleSide, LineBasicNodeMaterial, MeshStandardNodeMaterial, OrthographicCamera, type Plane } from "three/webgpu";
import { Fn, attribute, cameraProjectionMatrix, float, positionView, screenCoordinate, select, vec3, vec4, vertexColor } from "three/tsl";

/** A plane that cuts the parts; what is left is on its positive side. */
export interface CutPlane {
  plane: Plane;
  /** Incremented when the plane is moved. */
  version: number;
}

/** How a part is displayed. */
export interface Look {
  /** The part is not displayed at all if this is zero. */
  opacity: number;
  highlight: number;
  cuts: CutPlane[];
  /** The outlines of what has been cut away: the planes that every piece of them is cut by. */
  outlines: CutPlane[][];
}

const HIGHLIGHT = new Color(0x2f7dff);
const EDGE = new Color(0x10161d);
/** The edges are moved towards the camera by this fraction of the distance, or of the height of the view. */
const DEPTH_BIAS = 3e-4;

export function partMaterial(transparent: boolean, surface: boolean, look: Look): MeshStandardNodeMaterial {
  const material = new MeshStandardNodeMaterial({ vertexColors: true, roughness: 0.55, metalness: 0.05, opacity: look.opacity });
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
  const color = vertexColor();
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

/** Directions and periods of the hatching, see `sectionMaterial`. */
export function hatchOf(part: number): [number, number, number, number] {
  const angle = [0.25, 0.75, 0.125, 0.625, 0.375, 0.875][part % 6]! * Math.PI;
  const period = [8, 6, 11][Math.floor(part / 6) % 3]! * Math.min(devicePixelRatio, 2);
  return [Math.cos(angle) * 0.5 + 0.5, Math.sin(angle) * 0.5 + 0.5, 1 / period, 1].map((x) => Math.round(x * 255)) as [
    number, number, number, number,
  ];
}
