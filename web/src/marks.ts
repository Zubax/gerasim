// Things that are drawn over the parts: points and lines whose size does not depend on the distance.

import { instancedBufferAttribute, shapeCircle } from "three/tsl";
import { Group, InstancedBufferAttribute, type InterleavedBufferAttribute, Line2NodeMaterial, type Object3D, PointsNodeMaterial, Sprite } from "three/webgpu";
import { LineSegments2 } from "three/addons/lines/webgpu/LineSegments2.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import type { Vec3 } from "./model.ts";

export interface Mark {
  object: Object3D;
  /** Replaces the lines, each of which is a sequence of points, and the dots. */
  set(lines: Vec3[][], dots: Vec3[]): void;
  dispose(): void;
}

export function makeMark(color: number, width = 3): Mark {
  const object = new Group();
  const lineMaterial = new Line2NodeMaterial({ color, linewidth: width, depthTest: false, transparent: true });
  let segments: LineSegments2 | null = null;
  let sprite: { object: Sprite; positions: InstancedBufferAttribute } | null = null;
  const clearLines = () => {
    segments?.removeFromParent();
    segments?.geometry.dispose();
    segments = null;
  };
  const clearDots = () => {
    sprite?.object.removeFromParent();
    sprite?.object.material.dispose();
    sprite = null;
  };
  /** Changes the content of the buffer, which is much cheaper than making another object. */
  const update = (buffer: { array: ArrayLike<number>; needsUpdate: boolean }, values: number[]) => {
    (buffer.array as Float32Array).set(values);
    buffer.needsUpdate = true;
  };
  return {
    object,
    set(lines, dots) {
      const points = lines.flatMap((line) => line.slice(1).flatMap((p, i) => [...line[i]!, ...p]));
      const buffer = (segments?.geometry.getAttribute("instanceStart") as InterleavedBufferAttribute | undefined)?.data;
      if (buffer?.array.length === points.length) update(buffer, points);
      else {
        clearLines();
        if (points.length) {
          const geometry = new LineSegmentsGeometry();
          geometry.setPositions(points);
          segments = new LineSegments2(geometry, lineMaterial);
          segments.renderOrder = 11;
          segments.frustumCulled = false;
          object.add(segments);
        }
      }
      if (sprite?.positions.count === dots.length) update(sprite.positions, dots.flat());
      else {
        clearDots();
        if (dots.length) {
          const positions = new InstancedBufferAttribute(new Float32Array(dots.flat()), 3);
          const material = new PointsNodeMaterial({ color, size: 9, sizeAttenuation: false, depthTest: false, transparent: true });
          material.positionNode = instancedBufferAttribute(positions);
          material.opacityNode = shapeCircle();
          sprite = { object: new Sprite(material), positions };
          sprite.object.count = dots.length;
          sprite.object.frustumCulled = false;
          sprite.object.renderOrder = 12;
          object.add(sprite.object);
        }
      }
    },
    dispose() {
      clearLines();
      clearDots();
      lineMaterial.dispose();
      object.removeFromParent();
    },
  };
}
